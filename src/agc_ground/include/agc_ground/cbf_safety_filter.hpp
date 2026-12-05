#ifndef AGC_GROUND__CBF_SAFETY_FILTER_HPP_
#define AGC_GROUND__CBF_SAFETY_FILTER_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <utility>

#include "agc_ground/safety_policy.hpp"

namespace agc_ground
{

// ---------------------------------------------------------------------------------
// Dual-Disk Shifted-Point Discrete-Time Unicycle CBF-QP Safety Filter (zero-ROS).
//
// Motivation & Formulation:
//   For a rectangular differential-drive chassis [-L, L] x [-W, W] with velocity
//   control u = [v, w]^T in [-v_cap, v_cap] x [-w_cap, w_cap], a single center-point
//   disk barrier h = ||p - o|| - R has zero angular-velocity Lie derivative
//   (dh/dw == 0), collapsing the filter to 1D speed scaling.
//
//   Instead, we cover the rectangular footprint tightly with two shifted disks
//   centered along the longitudinal axis:
//       p_+ = p + l * e_theta,    p_- = p - l * e_theta,    0 < l < L,
//   with exact covering radius
//       r_disk = sqrt(max(l, L - l)^2 + W^2)
//   (minimized at l = L / 2; for Husky A200 L=0.5037, W=0.28545 -> r_disk ~= 0.382 m).
//
//   Both shifted points have full affine velocity authority in (v, w):
//       p_dot_s = [cos(theta), -s * l * sin(theta);
//                  sin(theta),  s * l * cos(theta)] [v, w]^T,   s in {+1, -1}.
//   For each near-field obstacle point o_i (from occupancy grid blocked/unknown
//   cell boundaries and ray-cleared 3D LiDAR memory frames, compressed via 72-sector
//   nearest-point binning per disk), the linearized discrete-time CBF constraint is:
//       n_i^T p_dot_s(v, w) + gamma * h_i(p_s) >= u_obs,
//   where h_i = ||p_s - o_i|| - r_obs - (r_disk + m_cbf) - d_age,
//   and n_i = (p_s - o_i) / ||p_s - o_i||.
//
//   The resulting 2-variable strictly convex QP:
//       min_{v, w} 0.5 * (w_v * (v - v_nom)^2 + w_w * (w - w_nom)^2)
//       s.t.  u in box,  a_i^T u >= b_i
//   is solved to machine precision without external solver dependencies via exact
//   2D half-plane polygon clipping followed by exact weighted Euclidean projection
//   onto the feasible convex polygon boundary. Empty polygon -> exact fail-closed (0, 0).
// ---------------------------------------------------------------------------------

struct CbfSafetyConfig
{
  // Class-K decay rate gamma (1/s): h_dot + gamma * h >= obstacle_speed_mps.
  double gamma{1.0};
  // Static clearance margin (m) beyond the dual-disk body cover radius.
  double margin_m{0.20};
  // Longitudinal half-offset l (m) for front/rear control disks.
  // If 0.0, defaults to optimal L / 2 from SafetyParams::footprint_half_length.
  double lookahead_offset_m{0.25};
  // Local obstacle search horizon around vehicle center (m).
  double horizon_m{4.0};
  // Quadratic tracking weights on (v - v_nom)^2 and (w - w_nom)^2.
  double weight_v{1.0};
  double weight_w{0.25};
  // Optional worst-case obstacle speed u >= 0 (m/s) for ISSf / robust CBF.
  // 0.0 = canonical nominal CBF-QP baseline.
  double obstacle_speed_mps{0.0};
  // Optional sensor-age clearance deduction (|v_body| + u) * tau_source.
  // false = canonical latency-unaware CBF-QP baseline.
  bool use_sensor_age{false};
  // Treat occupancy grid unknown cells (-1) and out-of-map boundaries as obstacles.
  bool treat_unknown_as_obstacle{true};
  // Optional linear acceleration slew bound (m/s^2) over period_s. 0.0 disables.
  double accel_limit_mps2{0.0};
  // Discrete control period T_s (s) used for optional slew bound.
  double period_s{0.05};

  bool valid() const
  {
    return std::isfinite(gamma) && gamma > 0.0 &&
           std::isfinite(margin_m) && margin_m >= 0.0 &&
           std::isfinite(lookahead_offset_m) && lookahead_offset_m >= 0.0 &&
           std::isfinite(horizon_m) && horizon_m > 0.0 &&
           std::isfinite(weight_v) && weight_v > 0.0 &&
           std::isfinite(weight_w) && weight_w > 0.0 &&
           std::isfinite(obstacle_speed_mps) && obstacle_speed_mps >= 0.0 &&
           std::isfinite(accel_limit_mps2) && accel_limit_mps2 >= 0.0 &&
           std::isfinite(period_s) && period_s > 0.0;
  }

  bool validForFootprint(double half_length) const
  {
    if (!valid() || !(std::isfinite(half_length) && half_length > 0.0)) {return false;}
    if (lookahead_offset_m > 0.0 && lookahead_offset_m >= half_length) {return false;}
    return true;
  }
};

struct CbfLinearConstraint
{
  // Half-plane: av * v + aw * w >= rhs.
  double av{0.0};
  double aw{0.0};
  double rhs{0.0};
};

struct CbfQpSolution
{
  bool feasible{false};
  bool modified{false};
  double v{0.0};
  double w{0.0};
  size_t active_constraints{0};
};

struct CbfSafetyResult
{
  bool feasible{false};
  bool modified{false};
  double out_v{0.0};
  double out_w{0.0};
  double min_barrier_m{std::numeric_limits<double>::infinity()};
  double min_clearance_m{-1.0};
  size_t constraint_count{0};
  double disk_offset_m{0.0};
  double disk_radius_m{0.0};
};

namespace detail
{

static constexpr size_t kCbfSectors = 72;
static constexpr size_t kCbfMaxPolyVerts = 256;
static constexpr double kCbfPi = 3.14159265358979323846;
static constexpr double kCbfTwoPi = 2.0 * kCbfPi;

struct CbfPoly2D
{
  std::array<Point2, kCbfMaxPolyVerts> verts{};
  size_t count{0};

  void pushDedup(const Point2 & p)
  {
    if (count >= kCbfMaxPolyVerts) {return;}
    if (count > 0) {
      const Point2 & prev = verts[count - 1];
      if (std::hypot(p.x - prev.x, p.y - prev.y) < 1e-11) {return;}
    }
    verts[count++] = p;
  }

  void closeDedup()
  {
    while (count > 1 &&
      std::hypot(verts[count - 1].x - verts[0].x, verts[count - 1].y - verts[0].y) < 1e-11)
    {
      --count;
    }
  }
};

// Exact half-plane clip of a 2D convex polygon (0, 1, 2, or >=3 vertices)
// against {u : c.av * u.x + c.aw * u.y >= c.rhs - tol}.
inline CbfPoly2D clipCbfHalfPlane(const CbfPoly2D & in, const CbfLinearConstraint & c)
{
  CbfPoly2D out;
  if (in.count == 0) {return out;}

  constexpr double kTol = 1e-10;
  auto eval = [&](const Point2 & p) {
      return c.av * p.x + c.aw * p.y - c.rhs;
    };

  if (in.count == 1) {
    if (eval(in.verts[0]) >= -kTol) {out.verts[out.count++] = in.verts[0];}
    return out;
  }

  if (in.count == 2) {
    const Point2 & a = in.verts[0];
    const Point2 & b = in.verts[1];
    const double da = eval(a);
    const double db = eval(b);
    const bool a_in = da >= -kTol;
    const bool b_in = db >= -kTol;
    if (a_in && b_in) {
      out.pushDedup(a);
      out.pushDedup(b);
      out.closeDedup();
      return out;
    }
    if (!a_in && !b_in) {return out;}
    const double denom = da - db;
    const double t = (std::abs(denom) > 1e-15) ? std::clamp(da / denom, 0.0, 1.0) : 0.5;
    const Point2 hit{a.x + t * (b.x - a.x), a.y + t * (b.y - a.y)};
    if (a_in) {
      out.pushDedup(a);
      out.pushDedup(hit);
    } else {
      out.pushDedup(hit);
      out.pushDedup(b);
    }
    out.closeDedup();
    return out;
  }

  Point2 prev = in.verts[in.count - 1];
  double d_prev = eval(prev);
  bool prev_in = d_prev >= -kTol;
  for (size_t i = 0; i < in.count; ++i) {
    const Point2 & curr = in.verts[i];
    const double d_curr = eval(curr);
    const bool curr_in = d_curr >= -kTol;
    if (prev_in != curr_in) {
      const double denom = d_prev - d_curr;
      const double t = (std::abs(denom) > 1e-15) ? std::clamp(d_prev / denom, 0.0, 1.0) : 0.5;
      out.pushDedup({prev.x + t * (curr.x - prev.x), prev.y + t * (curr.y - prev.y)});
    }
    if (curr_in) {out.pushDedup(curr);}
    prev = curr;
    d_prev = d_curr;
    prev_in = curr_in;
  }
  out.closeDedup();
  return out;
}

inline Point2 closestPointOnSegmentWeighted(
  const Point2 & a, const Point2 & b, const Point2 & target, double w_x, double w_y)
{
  const double dx = b.x - a.x;
  const double dy = b.y - a.y;
  const double denom = w_x * dx * dx + w_y * dy * dy;
  if (!(denom > 1e-18)) {return a;}
  const double num = w_x * (target.x - a.x) * dx + w_y * (target.y - a.y) * dy;
  const double t = std::clamp(num / denom, 0.0, 1.0);
  return {a.x + t * dx, a.y + t * dy};
}

inline double weightedDistSq(const Point2 & a, const Point2 & b, double w_x, double w_y)
{
  const double dx = a.x - b.x;
  const double dy = a.y - b.y;
  return w_x * dx * dx + w_y * dy * dy;
}

struct SectorObstacleSlot
{
  bool valid{false};
  double eff_dist{std::numeric_limits<double>::infinity()};
  double raw_dist{std::numeric_limits<double>::infinity()};
  Point2 point{};
  double obstacle_radius_m{0.0};
  double age_s{0.0};
};

inline size_t cbfSectorIndex(double dx, double dy)
{
  double wrapped = std::fmod(std::atan2(dy, dx) + kCbfPi, kCbfTwoPi);
  if (wrapped < 0.0) {wrapped += kCbfTwoPi;}
  return static_cast<size_t>(wrapped * (static_cast<double>(kCbfSectors) / kCbfTwoPi)) %
         kCbfSectors;
}

inline void considerObstacleForDisk(
  const Point2 & disk_center,
  const Point2 & obs_point,
  double obstacle_radius_m,
  double age_s,
  double max_horizon_m,
  double age_rate_mps,
  std::array<SectorObstacleSlot, kCbfSectors> & sectors)
{
  const double dx = obs_point.x - disk_center.x;
  const double dy = obs_point.y - disk_center.y;
  const double raw_d = std::hypot(dx, dy);
  if (!std::isfinite(raw_d) || raw_d > max_horizon_m) {return;}
  const double eff_d = raw_d - obstacle_radius_m - age_rate_mps * age_s;
  const size_t idx = (raw_d > 1e-12) ? cbfSectorIndex(dx, dy) : 0;
  auto & slot = sectors[idx];
  if (!slot.valid || eff_d < slot.eff_dist) {
    slot.valid = true;
    slot.eff_dist = eff_d;
    slot.raw_dist = raw_d;
    slot.point = obs_point;
    slot.obstacle_radius_m = obstacle_radius_m;
    slot.age_s = age_s;
  }
}

inline Point2 closestPointOnBox(
  const Point2 & p, double x0, double y0, double x1, double y1)
{
  return {std::clamp(p.x, x0, x1), std::clamp(p.y, y0, y1)};
}

}  // namespace detail

// Compute the exact dual-disk cover parameters (offset l, covering radius r_disk)
// that strictly enclose [-half_length, half_length] x [-half_width, half_width].
inline std::pair<double, double> computeDualDiskCover(
  double half_length, double half_width, double requested_offset_m)
{
  const double l = (requested_offset_m > 0.0) ? requested_offset_m : (0.5 * half_length);
  const double reach_x = std::max(l, half_length - l);
  const double r_disk = std::hypot(reach_x, half_width);
  return {l, r_disk};
}

// Exact 2D CBF-QP solver on box [v_lo, v_hi] x [w_lo, w_hi] subject to linear
// inequalities constraints[0..n_constraints-1].
inline CbfQpSolution solveCbfQp2D(
  double v_nom,
  double w_nom,
  double v_lo,
  double v_hi,
  double w_lo,
  double w_hi,
  double weight_v,
  double weight_w,
  const CbfLinearConstraint * constraints,
  size_t n_constraints)
{
  CbfQpSolution sol;
  if (!(std::isfinite(v_nom) && std::isfinite(w_nom) &&
    std::isfinite(v_lo) && std::isfinite(v_hi) && v_lo <= v_hi &&
    std::isfinite(w_lo) && std::isfinite(w_hi) && w_lo <= w_hi &&
    weight_v > 0.0 && weight_w > 0.0))
  {
    return sol;
  }

  const double v_clamped = std::clamp(v_nom, v_lo, v_hi);
  const double w_clamped = std::clamp(w_nom, w_lo, w_hi);
  const bool nom_in_box =
    (std::abs(v_clamped - v_nom) <= 1e-12) && (std::abs(w_clamped - w_nom) <= 1e-12);

  // Fast path: check if clamped nominal already satisfies every constraint.
  bool nom_feasible = true;
  for (size_t i = 0; i < n_constraints; ++i) {
    const auto & c = constraints[i];
    if (c.av * v_clamped + c.aw * w_clamped < c.rhs - 1e-9) {
      nom_feasible = false;
      break;
    }
  }
  if (nom_feasible) {
    sol.feasible = true;
    sol.modified = !nom_in_box;
    sol.v = v_clamped;
    sol.w = w_clamped;
    sol.active_constraints = n_constraints;
    return sol;
  }

  // Construct exact feasible 2D convex polygon by clipping the control box.
  detail::CbfPoly2D poly;
  if (v_hi - v_lo < 1e-12 && w_hi - w_lo < 1e-12) {
    poly.pushDedup({v_lo, w_lo});
  } else if (v_hi - v_lo < 1e-12) {
    poly.pushDedup({v_lo, w_lo});
    poly.pushDedup({v_lo, w_hi});
  } else if (w_hi - w_lo < 1e-12) {
    poly.pushDedup({v_lo, w_lo});
    poly.pushDedup({v_hi, w_lo});
  } else {
    poly.pushDedup({v_lo, w_lo});
    poly.pushDedup({v_hi, w_lo});
    poly.pushDedup({v_hi, w_hi});
    poly.pushDedup({v_lo, w_hi});
  }
  poly.closeDedup();

  for (size_t i = 0; i < n_constraints; ++i) {
    poly = detail::clipCbfHalfPlane(poly, constraints[i]);
    if (poly.count == 0) {
      sol.feasible = false;
      sol.active_constraints = n_constraints;
      return sol;
    }
  }

  // Since nominal (clamped) failed at least one constraint, the unique global
  // minimizer of the strictly convex quadratic objective lies on boundary(poly).
  const Point2 target{v_nom, w_nom};
  Point2 best = poly.verts[0];
  double best_cost = detail::weightedDistSq(best, target, weight_v, weight_w);

  if (poly.count == 2) {
    best = detail::closestPointOnSegmentWeighted(
      poly.verts[0], poly.verts[1], target, weight_v, weight_w);
    best_cost = detail::weightedDistSq(best, target, weight_v, weight_w);
  } else if (poly.count >= 3) {
    for (size_t i = 0; i < poly.count; ++i) {
      const Point2 & a = poly.verts[i];
      const Point2 & b = poly.verts[(i + 1) % poly.count];
      const Point2 cand = detail::closestPointOnSegmentWeighted(a, b, target, weight_v, weight_w);
      const double cost = detail::weightedDistSq(cand, target, weight_v, weight_w);
      if (cost < best_cost) {
        best_cost = cost;
        best = cand;
      }
    }
  }

  best.x = std::clamp(best.x, v_lo, v_hi);
  best.y = std::clamp(best.y, w_lo, w_hi);
  sol.feasible = true;
  sol.v = best.x;
  sol.w = best.y;
  sol.modified =
    (std::abs(sol.v - v_nom) > 1e-6) || (std::abs(sol.w - w_nom) > 1e-6);
  sol.active_constraints = n_constraints;
  return sol;
}

// Evaluate dual-disk shifted-point discrete-time CBF-QP directly from the validated
// occupancy grid and ray-cleared 3D LiDAR memory frames.
template<typename LidarFrameContainer>
inline CbfSafetyResult evaluateCbfSafety(
  const SafetyInputs & in,
  const SafetyParams & p,
  const CbfSafetyConfig & cfg,
  const LidarFrameContainer & lidar_frames,
  double map_age_s,
  double lidar_age_s)
{
  CbfSafetyResult res;
  if (!cfg.validForFootprint(p.footprint_half_length)) {return res;}

  const auto [ell, r_disk] = computeDualDiskCover(
    p.footprint_half_length, p.footprint_half_width, cfg.lookahead_offset_m);
  res.disk_offset_m = ell;
  res.disk_radius_m = r_disk;

  const double d_safe = r_disk + cfg.margin_m;
  const double c_yaw = std::cos(in.body.yaw);
  const double s_yaw = std::sin(in.body.yaw);
  const Point2 p_plus{in.body.x + ell * c_yaw, in.body.y + ell * s_yaw};
  const Point2 p_minus{in.body.x - ell * c_yaw, in.body.y - ell * s_yaw};

  const double body_speed = std::isfinite(in.body.speed_mps) ? std::abs(in.body.speed_mps) : 0.0;
  const double age_rate = cfg.use_sensor_age ? (body_speed + cfg.obstacle_speed_mps) : 0.0;
  const double clamped_map_age = (cfg.use_sensor_age && std::isfinite(map_age_s) && map_age_s > 0.0) ?
    map_age_s : 0.0;
  const double clamped_lidar_age =
    (cfg.use_sensor_age && std::isfinite(lidar_age_s) && lidar_age_s > 0.0) ? lidar_age_s : 0.0;

  // Horizon measured from each shifted disk center.
  const double disk_horizon = cfg.horizon_m + ell;

  std::array<detail::SectorObstacleSlot, detail::kCbfSectors> sectors_plus{};
  std::array<detail::SectorObstacleSlot, detail::kCbfSectors> sectors_minus{};

  // 1. Occupancy grid obstacles (exact closest point on blocked / unknown cell squares).
  if (in.has_map && in.map.data && in.map.resolution > 0.0 &&
    in.map.width > 0 && in.map.height > 0)
  {
    const auto & m = in.map;
    const double r = m.resolution;
    const double map_x_min = m.origin_x;
    const double map_y_min = m.origin_y;
    const double map_x_max = m.origin_x + static_cast<double>(m.width) * r;
    const double map_y_max = m.origin_y + static_cast<double>(m.height) * r;

    // Out-of-map boundaries represent unmapped (unknown) space.
    if (cfg.treat_unknown_as_obstacle) {
      auto insideMap = [&](const Point2 & q) {
          return q.x > map_x_min && q.x < map_x_max && q.y > map_y_min && q.y < map_y_max;
        };
      if (!insideMap({in.body.x, in.body.y}) || !insideMap(p_plus) || !insideMap(p_minus)) {
        // Vehicle center or shifted control disk outside map bounds -> fail-closed.
        res.feasible = false;
        res.min_barrier_m = -d_safe;
        res.min_clearance_m = 0.0;
        return res;
      }
      const std::array<Point2, 4> edge_plus{
        Point2{map_x_min, std::clamp(p_plus.y, map_y_min, map_y_max)},
        Point2{map_x_max, std::clamp(p_plus.y, map_y_min, map_y_max)},
        Point2{std::clamp(p_plus.x, map_x_min, map_x_max), map_y_min},
        Point2{std::clamp(p_plus.x, map_x_min, map_x_max), map_y_max},
      };
      const std::array<Point2, 4> edge_minus{
        Point2{map_x_min, std::clamp(p_minus.y, map_y_min, map_y_max)},
        Point2{map_x_max, std::clamp(p_minus.y, map_y_min, map_y_max)},
        Point2{std::clamp(p_minus.x, map_x_min, map_x_max), map_y_min},
        Point2{std::clamp(p_minus.x, map_x_min, map_x_max), map_y_max},
      };
      for (const auto & q : edge_plus) {
        detail::considerObstacleForDisk(
          p_plus, q, 0.0, clamped_map_age, disk_horizon, age_rate, sectors_plus);
      }
      for (const auto & q : edge_minus) {
        detail::considerObstacleForDisk(
          p_minus, q, 0.0, clamped_map_age, disk_horizon, age_rate, sectors_minus);
      }
    }

    const double scan_r = cfg.horizon_m + 2.0 * ell;
    const int gx0 = std::max(0, static_cast<int>(std::floor((in.body.x - scan_r - map_x_min) / r)));
    const int gy0 = std::max(0, static_cast<int>(std::floor((in.body.y - scan_r - map_y_min) / r)));
    const int gx1 = std::min(
      m.width - 1, static_cast<int>(std::floor((in.body.x + scan_r - map_x_min) / r)));
    const int gy1 = std::min(
      m.height - 1, static_cast<int>(std::floor((in.body.y + scan_r - map_y_min) / r)));

    if (gx0 <= gx1 && gy0 <= gy1) {
      const int64_t cell_count =
        static_cast<int64_t>(gx1 - gx0 + 1) * static_cast<int64_t>(gy1 - gy0 + 1);
      if (cell_count > p.sweep_cell_limit) {
        res.feasible = false;
        return res;
      }
      for (int gy = gy0; gy <= gy1; ++gy) {
        const double cy0 = map_y_min + static_cast<double>(gy) * r;
        const double cy1 = cy0 + r;
        const auto row = static_cast<size_t>(gy) * static_cast<size_t>(m.width);
        for (int gx = gx0; gx <= gx1; ++gx) {
          const int val = static_cast<int>(m.data[row + static_cast<size_t>(gx)]);
          const bool blocks = (val >= 100) || (cfg.treat_unknown_as_obstacle && val < 0);
          if (!blocks) {continue;}
          const double cx0 = map_x_min + static_cast<double>(gx) * r;
          const double cx1 = cx0 + r;
          const Point2 q_plus = detail::closestPointOnBox(p_plus, cx0, cy0, cx1, cy1);
          const Point2 q_minus = detail::closestPointOnBox(p_minus, cx0, cy0, cx1, cy1);
          detail::considerObstacleForDisk(
            p_plus, q_plus, 0.0, clamped_map_age, disk_horizon, age_rate, sectors_plus);
          detail::considerObstacleForDisk(
            p_minus, q_minus, 0.0, clamped_map_age, disk_horizon, age_rate, sectors_minus);
        }
      }
    }
  }

  // 2. Ray-cleared 3D LiDAR memory frames (preserves obstacles inside the 1.8 m blind ring).
  for (const auto & frame : lidar_frames) {
    const double obs_r = std::max(0.0, frame.voxel_radius_m);
    for (const auto & pt : frame.points) {
      const Point2 q{pt[0], pt[1]};
      detail::considerObstacleForDisk(
        p_plus, q, obs_r, clamped_lidar_age, disk_horizon, age_rate, sectors_plus);
      detail::considerObstacleForDisk(
        p_minus, q, obs_r, clamped_lidar_age, disk_horizon, age_rate, sectors_minus);
    }
  }

  // 3. Build linear CBF half-space constraints for both disks.
  std::array<CbfLinearConstraint, 2 * detail::kCbfSectors> constraints{};
  size_t n_constraints = 0;
  const double max_rate = p.v_cap + ell * p.w_cap;
  bool direct_overlap = false;

  auto appendDiskConstraints = [&](
    const Point2 & disk_center,
    double sign_s,
    const std::array<detail::SectorObstacleSlot, detail::kCbfSectors> & sectors)
    {
      for (const auto & slot : sectors) {
        if (!slot.valid) {continue;}
        const double clearance = std::max(0.0, slot.raw_dist - slot.obstacle_radius_m - r_disk);
        if (res.min_clearance_m < 0.0 || clearance < res.min_clearance_m) {
          res.min_clearance_m = clearance;
        }
        const double h = slot.eff_dist - d_safe;
        if (h < res.min_barrier_m) {res.min_barrier_m = h;}
        if (slot.raw_dist < 1e-9) {
          direct_overlap = true;
          return;
        }
        // Provably inactive over the entire control box:
        // min_{u in box} (a_v v + a_w w) >= -(v_cap + l * w_cap).
        // If -gamma * h + u_obs < -(v_cap + l * w_cap), constraint can never be tight.
        const double rhs = -cfg.gamma * h + cfg.obstacle_speed_mps;
        if (rhs < -max_rate - 1e-6) {continue;}

        const double nx = (disk_center.x - slot.point.x) / slot.raw_dist;
        const double ny = (disk_center.y - slot.point.y) / slot.raw_dist;
        const double av = nx * c_yaw + ny * s_yaw;
        const double aw = sign_s * ell * (-nx * s_yaw + ny * c_yaw);
        constraints[n_constraints++] = {av, aw, rhs};
      }
    };

  appendDiskConstraints(p_plus, +1.0, sectors_plus);
  if (!direct_overlap) {appendDiskConstraints(p_minus, -1.0, sectors_minus);}
  res.constraint_count = n_constraints;

  if (direct_overlap) {
    res.feasible = false;
    res.out_v = 0.0;
    res.out_w = 0.0;
    return res;
  }

  // 4. Control box bounds (plus optional linear acceleration slew bound).
  double v_lo = -p.v_cap;
  double v_hi = p.v_cap;
  if (cfg.accel_limit_mps2 > 0.0 && std::isfinite(in.body.vx_mps)) {
    const double dv = cfg.accel_limit_mps2 * cfg.period_s;
    v_lo = std::max(v_lo, in.body.vx_mps - dv);
    v_hi = std::min(v_hi, in.body.vx_mps + dv);
    if (v_lo > v_hi) {
      const double clamped_vx = std::clamp(in.body.vx_mps, -p.v_cap, p.v_cap);
      v_lo = clamped_vx;
      v_hi = clamped_vx;
    }
  }

  // Passive-safety guard: when the nominal planner explicitly commands zero velocity,
  // never inject phantom uncommanded motion; remain stopped (and flag stop if barrier violated).
  if (std::abs(in.command.v) <= 1e-6 && std::abs(in.command.w) <= 1e-6) {
    bool zero_ok = true;
    for (size_t i = 0; i < n_constraints; ++i) {
      if (0.0 < constraints[i].rhs - 1e-9) {
        zero_ok = false;
        break;
      }
    }
    res.feasible = zero_ok;
    res.modified = false;
    res.out_v = 0.0;
    res.out_w = 0.0;
    return res;
  }

  // 5. Solve exact 2D QP.
  const auto qp = solveCbfQp2D(
    in.command.v, in.command.w,
    v_lo, v_hi, -p.w_cap, p.w_cap,
    cfg.weight_v, cfg.weight_w,
    constraints.data(), n_constraints);

  res.feasible = qp.feasible;
  res.modified = qp.modified;
  res.out_v = qp.feasible ? qp.v : 0.0;
  res.out_w = qp.feasible ? qp.w : 0.0;
  return res;
}

}  // namespace agc_ground

#endif  // AGC_GROUND__CBF_SAFETY_FILTER_HPP_
