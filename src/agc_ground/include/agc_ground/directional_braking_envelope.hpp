#ifndef AGC_GROUND__DIRECTIONAL_BRAKING_ENVELOPE_HPP_
#define AGC_GROUND__DIRECTIONAL_BRAKING_ENVELOPE_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>

#include "agc_ground/safety_policy.hpp"

namespace agc_ground
{

// ---------------------------------------------------------------------------------
// Directional Perception-Braking Envelope (zero-ROS pure geometry & kinematics).
//
// Core invariant:
//   Let V_map (centered at body) and V_lidar (centered at sensor_origin) be 72-sector
//   star-shaped verified free-space profiles in agc_world azimuths.
//   For candidate motion (v, w) under braking envelope parameters (tau, a, m, u),
//   let B_tube(s, w, tau) be the union of footprint poses swept until full stop
//   T_stop(s) = tau + s/a, inflated by r_buf = u * T_stop(s) + m_static (+ chord error).
//   Every sector k's forbidden outer wedge W_k = {rho >= R_k, phi in [phi_k^-, phi_k^+]}
//   is strictly enclosed by the 3-half-plane convex truncated wedge W_tilde_k >= W_k
//   (chord sagitta <= 0.001 * R_k). Checking dist(F(q_j), W_tilde_k) > r_buf for all
//   poses q_j and sectors k proves B_tube(s, w, tau) \subset V_map \cap V_lidar.
//   The map profile can conservatively reject a tube that fits the source grid.
//   Such tubes can also be proved against the original occupied and unknown cells.
// ---------------------------------------------------------------------------------

struct PolarFreeProfile
{
  static constexpr size_t kSectors = 72;
  static constexpr double kPi = 3.14159265358979323846;
  static constexpr double kTwoPi = 2.0 * kPi;
  static constexpr double kSectorWidth = kTwoPi / static_cast<double>(kSectors);

  Point2 origin{};
  std::array<double, kSectors> radii{};

  static size_t sectorForAngle(double world_angle_rad)
  {
    double wrapped = std::fmod(world_angle_rad + kPi, kTwoPi);
    if (wrapped < 0.0) {wrapped += kTwoPi;}
    return static_cast<size_t>(wrapped * (static_cast<double>(kSectors) / kTwoPi)) % kSectors;
  }

  static PolarFreeProfile uniform(const Point2 & origin_world, double radius_m)
  {
    PolarFreeProfile out;
    out.origin = origin_world;
    const double r = (std::isfinite(radius_m) && radius_m > 0.0) ? radius_m : 0.0;
    out.radii.fill(r);
    return out;
  }

  double minRadius() const
  {
    double result = std::numeric_limits<double>::infinity();
    for (double r : radii) {
      if (!std::isfinite(r) || r <= 0.0) {return 0.0;}
      result = std::min(result, r);
    }
    return std::isfinite(result) ? result : 0.0;
  }
};

namespace detail
{

struct PolarSectorTable
{
  std::array<double, PolarFreeProfile::kSectors> cos_lo{};
  std::array<double, PolarFreeProfile::kSectors> sin_lo{};
  std::array<double, PolarFreeProfile::kSectors> cos_hi{};
  std::array<double, PolarFreeProfile::kSectors> sin_hi{};
  std::array<double, PolarFreeProfile::kSectors> max_pos_cos{};
  std::array<double, PolarFreeProfile::kSectors> max_neg_cos{};
  std::array<double, PolarFreeProfile::kSectors> max_pos_sin{};
  std::array<double, PolarFreeProfile::kSectors> max_neg_sin{};

  PolarSectorTable()
  {
    constexpr double pi = PolarFreeProfile::kPi;
    constexpr double dw = PolarFreeProfile::kSectorWidth;
    for (size_t k = 0; k < PolarFreeProfile::kSectors; ++k) {
      const double lo = -pi + static_cast<double>(k) * dw;
      const double hi = lo + dw;
      cos_lo[k] = std::cos(lo);
      sin_lo[k] = std::sin(lo);
      cos_hi[k] = std::cos(hi);
      sin_hi[k] = std::sin(hi);

      const auto contains = [&](double target) {
          return lo <= target && target <= hi;
        };
      max_pos_cos[k] = std::max({0.0, cos_lo[k], cos_hi[k], contains(0.0) ? 1.0 : 0.0});
      max_neg_cos[k] = std::max({0.0, -cos_lo[k], -cos_hi[k],
          (contains(-pi) || contains(pi)) ? 1.0 : 0.0});
      max_pos_sin[k] = std::max({0.0, sin_lo[k], sin_hi[k], contains(0.5 * pi) ? 1.0 : 0.0});
      max_neg_sin[k] = std::max({0.0, -sin_lo[k], -sin_hi[k], contains(-0.5 * pi) ? 1.0 : 0.0});
    }
  }
};

inline const PolarSectorTable & sectorTable()
{
  static const PolarSectorTable table;
  return table;
}

inline double wrapAnglePi(double angle)
{
  constexpr double pi = PolarFreeProfile::kPi;
  constexpr double two_pi = PolarFreeProfile::kTwoPi;
  double a = std::fmod(angle + pi, two_pi);
  if (a < 0.0) {a += two_pi;}
  return a - pi;
}

struct SmallConvexPoly
{
  static constexpr size_t kMaxVerts = 6;
  std::array<Point2, kMaxVerts> v{};
  size_t count{0};
};

// Clip a CCW convex polygon against half-plane {p : (p - ref) . normal >= rhs}.
inline SmallConvexPoly clipHalfPlane(
  const SmallConvexPoly & in, const Point2 & normal, double rhs)
{
  SmallConvexPoly out;
  if (in.count < 3) {return out;}
  auto eval = [&](const Point2 & p) {
      return p.x * normal.x + p.y * normal.y - rhs;
    };
  Point2 prev = in.v[in.count - 1];
  double d_prev = eval(prev);
  for (size_t i = 0; i < in.count; ++i) {
    const Point2 curr = in.v[i];
    const double d_curr = eval(curr);
    const bool prev_in = d_prev >= 0.0;
    const bool curr_in = d_curr >= 0.0;
    if (prev_in != curr_in) {
      const double denom = d_prev - d_curr;
      const double t = (std::abs(denom) > 1e-15) ? std::clamp(d_prev / denom, 0.0, 1.0) : 0.5;
      if (out.count < SmallConvexPoly::kMaxVerts) {
        out.v[out.count++] = {prev.x + t * (curr.x - prev.x), prev.y + t * (curr.y - prev.y)};
      }
    }
    if (curr_in && out.count < SmallConvexPoly::kMaxVerts) {
      out.v[out.count++] = curr;
    }
    prev = curr;
    d_prev = d_curr;
  }
  return out;
}

inline double pointToSegmentDistSq(const Point2 & p, const Point2 & a, const Point2 & b)
{
  const double abx = b.x - a.x;
  const double aby = b.y - a.y;
  const double len_sq = abx * abx + aby * aby;
  if (len_sq <= 1e-24) {
    const double dx = p.x - a.x;
    const double dy = p.y - a.y;
    return dx * dx + dy * dy;
  }
  const double t = std::clamp(((p.x - a.x) * abx + (p.y - a.y) * aby) / len_sq, 0.0, 1.0);
  const double dx = p.x - (a.x + t * abx);
  const double dy = p.y - (a.y + t * aby);
  return dx * dx + dy * dy;
}

inline bool segmentIntersectsAabb(
  const Point2 & a, const Point2 & b, double hx, double hy)
{
  double t0 = 0.0;
  double t1 = 1.0;
  const double dx = b.x - a.x;
  const double dy = b.y - a.y;
  auto clip = [&](double p, double q) -> bool {
      if (std::abs(p) <= 1e-15) {return q >= 0.0;}
      const double r = q / p;
      if (p < 0.0) {
        if (r > t1) {return false;}
        if (r > t0) {t0 = r;}
      } else {
        if (r < t0) {return false;}
        if (r < t1) {t1 = r;}
      }
      return true;
    };
  return clip(-dx, a.x + hx) && clip(dx, hx - a.x) &&
         clip(-dy, a.y + hy) && clip(dy, hy - a.y) && t0 <= t1;
}

// Point-in-CCW-convex-polygon test (inclusive of boundary).
inline bool pointInCcwConvexPoly(const Point2 & p, const SmallConvexPoly & poly)
{
  if (poly.count < 3) {return false;}
  for (size_t i = 0; i < poly.count; ++i) {
    const Point2 & a = poly.v[i];
    const Point2 & b = poly.v[(i + 1) % poly.count];
    const double cross = (b.x - a.x) * (p.y - a.y) - (b.y - a.y) * (p.x - a.x);
    if (cross < -1e-12) {return false;}
  }
  return true;
}

// Exact squared Euclidean distance between an axis-aligned rectangle [-hx, hx] x [-hy, hy]
// and a CCW convex polygon `poly` expressed in the rectangle's local frame.
inline double aabbToCcwConvexPolyDistSq(double hx, double hy, const SmallConvexPoly & poly)
{
  if (poly.count < 3) {return std::numeric_limits<double>::infinity();}

  // 1. Check if any vertex of poly lies inside AABB or any edge intersects AABB.
  double best_sq = std::numeric_limits<double>::infinity();
  for (size_t i = 0; i < poly.count; ++i) {
    const Point2 & p = poly.v[i];
    const double dx = std::max(std::abs(p.x) - hx, 0.0);
    const double dy = std::max(std::abs(p.y) - hy, 0.0);
    const double d_sq = dx * dx + dy * dy;
    if (d_sq == 0.0) {return 0.0;}
    if (d_sq < best_sq) {best_sq = d_sq;}
  }
  for (size_t i = 0; i < poly.count; ++i) {
    const Point2 & a = poly.v[i];
    const Point2 & b = poly.v[(i + 1) % poly.count];
    if (segmentIntersectsAabb(a, b, hx, hy)) {return 0.0;}
  }

  // 2. Check AABB corners against poly (containment and edge distances).
  const std::array<Point2, 4> corners{{{hx, hy}, {-hx, hy}, {-hx, -hy}, {hx, -hy}}};
  for (const auto & c : corners) {
    if (pointInCcwConvexPoly(c, poly)) {return 0.0;}
    for (size_t i = 0; i < poly.count; ++i) {
      const double d_sq = pointToSegmentDistSq(c, poly.v[i], poly.v[(i + 1) % poly.count]);
      if (d_sq < best_sq) {best_sq = d_sq;}
    }
  }
  return best_sq;
}

// Exact Euclidean distance between a rotated rectangle and a CCW convex polygon in the same frame.
inline double rotatedBoxToCcwConvexPolyDist(
  const FootprintPose & pose, double hx, double hy, const SmallConvexPoly & world_poly)
{
  if (world_poly.count < 3) {return std::numeric_limits<double>::infinity();}
  SmallConvexPoly local;
  local.count = world_poly.count;
  for (size_t i = 0; i < world_poly.count; ++i) {
    const double dx = world_poly.v[i].x - pose.center.x;
    const double dy = world_poly.v[i].y - pose.center.y;
    local.v[i] = {dx * pose.cosine + dy * pose.sine, -dx * pose.sine + dy * pose.cosine};
  }
  return std::sqrt(aabbToCcwConvexPolyDistSq(hx, hy, local));
}

// Build CCW convex truncated outer wedge W_tilde_k >= W_k in profile-local coordinates,
// truncated at `r_far > r_k` strictly beyond the query tube's maximum reach.
inline SmallConvexPoly buildOuterWedgePoly(size_t sector, double r_k, double r_far)
{
  const auto & tbl = sectorTable();
  SmallConvexPoly poly;
  const double r_inner = std::max(0.0, r_k);
  const Point2 far_hi{r_far * tbl.cos_hi[sector], r_far * tbl.sin_hi[sector]};
  const Point2 far_lo{r_far * tbl.cos_lo[sector], r_far * tbl.sin_lo[sector]};
  if (r_inner <= 1e-12) {
    // Degenerate wedge starting at origin: CCW triangle (0,0) -> far_lo -> far_hi.
    poly.v[0] = {0.0, 0.0};
    poly.v[1] = far_lo;
    poly.v[2] = far_hi;
    poly.count = 3;
    return poly;
  }
  // CCW trapezoid: a(r_k, lo) -> far_lo -> far_hi -> b(r_k, hi).
  // Since the chord a->b lies strictly inside the circular arc r = r_k,
  // this trapezoid strictly contains the circular outer wedge {rho >= r_k, rho <= r_far}.
  poly.v[0] = {r_inner * tbl.cos_lo[sector], r_inner * tbl.sin_lo[sector]};
  poly.v[1] = far_lo;
  poly.v[2] = far_hi;
  poly.v[3] = {r_inner * tbl.cos_hi[sector], r_inner * tbl.sin_hi[sector]};
  poly.count = 4;
  return poly;
}

}  // namespace detail

// Compute the 72-sector verified free-space polar profile around `body` from `/agc/map`.
// Every physical obstacle (>=100) or unknown/unconfirmed (<0) cell's exact minimum distance
// updates every sector overlapped by the cell's 4-corner angular span. Inscribed inflation
// halo cells (99, verified free geometry within robot_radius) are not double-counted because
// the braking tube explicitly carries the full rectangular vehicle footprint. Fails closed
// (all zeros) on invalid geometry or when even `p.d_safety` exceeds `p.sweep_cell_limit`.
inline PolarFreeProfile verifiedMapPolarProfile(
  const MapView & map, const BodyState & body, const SafetyParams & p, double requested_radius_m)
{
  PolarFreeProfile profile;
  profile.origin = {body.x, body.y};
  profile.radii.fill(0.0);

  const double r = map.resolution;
  const double x = body.x - map.origin_x;
  const double y = body.y - map.origin_y;
  const double width = map.width * r;
  const double height = map.height * r;
  if (!map.data || !(std::isfinite(r) && r > 0.0) || map.width <= 0 || map.height <= 0 ||
    !(x >= 0.0 && x < width && y >= 0.0 && y < height) || p.sweep_cell_limit <= 0)
  {
    return profile;
  }

  // Cap search radius so an extended requested_radius_m never triggers a spurious cell-limit
  // fail-closed on fine maps while remaining strictly conservative (no sector exceeds search_r).
  const double base_r = std::max(0.0, std::isfinite(p.d_safety) ? p.d_safety : 0.0);
  double search_r = std::max(base_r, std::isfinite(requested_radius_m) ? requested_radius_m : 0.0);
  const double max_side_cells = std::floor(std::sqrt(static_cast<double>(p.sweep_cell_limit)));
  const double max_grid_r = std::max(0.0, (0.5 * max_side_cells - 1.0) * r);
  if (search_r > base_r && max_grid_r > 0.0) {
    search_r = std::min(search_r, std::max(base_r, max_grid_r));
  }

  const int x0 = static_cast<int>(std::max(0.0, std::floor((x - search_r) / r)));
  const int y0 = static_cast<int>(std::max(0.0, std::floor((y - search_r) / r)));
  const int x1 = static_cast<int>(std::min(map.width - 1.0, std::floor((x + search_r) / r)));
  const int y1 = static_cast<int>(std::min(map.height - 1.0, std::floor((y + search_r) / r)));
  if (static_cast<int64_t>(x1 - x0 + 1) * (y1 - y0 + 1) > p.sweep_cell_limit) {
    return profile;
  }

  const auto & tbl = detail::sectorTable();
  const double dist_right = width - x;
  const double dist_left = x;
  const double dist_top = height - y;
  const double dist_bottom = y;
  for (size_t k = 0; k < PolarFreeProfile::kSectors; ++k) {
    double bound = search_r;
    if (tbl.max_pos_cos[k] > 1e-12) {bound = std::min(bound, dist_right / tbl.max_pos_cos[k]);}
    if (tbl.max_neg_cos[k] > 1e-12) {bound = std::min(bound, dist_left / tbl.max_neg_cos[k]);}
    if (tbl.max_pos_sin[k] > 1e-12) {bound = std::min(bound, dist_top / tbl.max_pos_sin[k]);}
    if (tbl.max_neg_sin[k] > 1e-12) {bound = std::min(bound, dist_bottom / tbl.max_neg_sin[k]);}
    profile.radii[k] = std::max(0.0, bound);
  }

  constexpr double kInvSectorWidth =
    static_cast<double>(PolarFreeProfile::kSectors) / PolarFreeProfile::kTwoPi;
  for (int gy = y0; gy <= y1; ++gy) {
    const double ly0 = gy * r - y;
    const double ly1 = (gy + 1) * r - y;
    const double dy = std::max({ly0, -ly1, 0.0});
    const auto row = static_cast<size_t>(gy) * static_cast<size_t>(map.width);
    for (int gx = x0; gx <= x1; ++gx) {
      if (!isPhysicalMapObstacleOrUnknown(static_cast<int>(map.data[row + static_cast<size_t>(gx)]))) {
        continue;
      }
      const double lx0 = gx * r - x;
      const double lx1 = (gx + 1) * r - x;
      const double dx = std::max({lx0, -lx1, 0.0});
      const double d_cell = std::hypot(dx, dy);
      if (d_cell == 0.0) {
        profile.radii.fill(0.0);
        return profile;
      }
      if (d_cell >= search_r) {continue;}

      const double phi_c = std::atan2(0.5 * (ly0 + ly1), 0.5 * (lx0 + lx1));
      const std::array<double, 4> corner_deltas{
        detail::wrapAnglePi(std::atan2(ly0, lx0) - phi_c),
        detail::wrapAnglePi(std::atan2(ly0, lx1) - phi_c),
        detail::wrapAnglePi(std::atan2(ly1, lx1) - phi_c),
        detail::wrapAnglePi(std::atan2(ly1, lx0) - phi_c),
      };
      const auto [it_min, it_max] = std::minmax_element(corner_deltas.begin(), corner_deltas.end());
      const double a_min = phi_c + *it_min;
      const double a_max = phi_c + *it_max;
      const int s_min = static_cast<int>(std::floor((a_min + PolarFreeProfile::kPi) * kInvSectorWidth));
      const int s_max = static_cast<int>(std::floor((a_max + PolarFreeProfile::kPi) * kInvSectorWidth));
      constexpr int n_sec = static_cast<int>(PolarFreeProfile::kSectors);
      const int span = std::min(n_sec - 1, std::max(0, s_max - s_min));
      for (int off = 0; off <= span; ++off) {
        const size_t sec = static_cast<size_t>(((s_min + off) % n_sec + n_sec) % n_sec);
        if (d_cell < profile.radii[sec]) {profile.radii[sec] = d_cell;}
      }
    }
  }
  return profile;
}

// Scale free clearance beyond the current chassis footprint by `trust in [0, 1]`
// (used when LiDAR is stale and map evidence ages toward expiry).
inline PolarFreeProfile scaleProfileClearance(
  const PolarFreeProfile & profile, double body_yaw,
  double half_length, double half_width, double trust)
{
  PolarFreeProfile out = profile;
  const double clamped = std::clamp(std::isfinite(trust) ? trust : 0.0, 0.0, 1.0);
  if (clamped >= 1.0) {return out;}
  constexpr double pi = PolarFreeProfile::kPi;
  constexpr double dw = PolarFreeProfile::kSectorWidth;
  for (size_t k = 0; k < PolarFreeProfile::kSectors; ++k) {
    const double mid = -pi + (static_cast<double>(k) + 0.5) * dw;
    const double rel = mid - body_yaw;
    const double fp_support =
      half_length * std::abs(std::cos(rel)) + half_width * std::abs(std::sin(rel));
    const double r = out.radii[k];
    if (r <= fp_support) {
      out.radii[k] = r * clamped;
    } else {
      out.radii[k] = fp_support + (r - fp_support) * clamped;
    }
  }
  return out;
}

struct DirectionalEnvelopeQuery
{
  double body_x{0.0};
  double body_y{0.0};
  double body_yaw{0.0};
  double half_length{0.5037};
  double half_width{0.28545};
  double decel_mps2{3.2754};
  double obstacle_speed_mps{0.0};
  double margin_m{0.20};
  double pose_uncertainty_m{0.0};
  int pose_samples{10};
  bool rear_passive_clip{true};
};

struct DirectionalTubeSpec
{
  std::array<FootprintPose, 17> poses{};  // world-frame centers and orientations
  size_t pose_count{0};
  double box_half_length{0.0};
  double box_half_width{0.0};
  // Minimum 360-deg non-overlap clearance (pose_uncertainty + chord_margin; equals full
  // margin_m + pose_uncertainty + chord_margin when rear_passive_clip is false).
  double body_margin_m{0.0};
  // Full envelope clearance (margin_m + pose_uncertainty + chord_margin + u * T_stop),
  // applied in the passive-active half-plane {x . e_move >= -L - pose_uncertainty}.
  double active_margin_m{0.0};
  bool has_passive_clip{false};
  Point2 clip_normal_world{1.0, 0.0};
  double clip_rhs_world{0.0};    // {p_world : p_world . clip_normal >= clip_rhs_world}
};

// Build exact monotonic swept braking tube for candidate speed `speed_mps >= 0` along
// signed motion direction `sign_dir` (+1 forward, -1 reverse) and curvature `kappa = w / v`.
inline DirectionalTubeSpec buildTranslationBrakingTube(
  const DirectionalEnvelopeQuery & q, double tau_s, double speed_mps,
  double sign_dir, double kappa)
{
  DirectionalTubeSpec spec;
  const double s = std::max(0.0, speed_mps);
  const double t_stop = tau_s + (q.decel_mps2 > 0.0 ? s / q.decel_mps2 : 0.0);
  const double d_brake = s * tau_s + (q.decel_mps2 > 0.0 ? 0.5 * s * s / q.decel_mps2 : 0.0);
  const double u_reach = q.obstacle_speed_mps * t_stop;

  const double c0 = std::cos(q.body_yaw);
  const double s0 = std::sin(q.body_yaw);
  const double dir_sign = sign_dir < 0.0 ? -1.0 : 1.0;

  spec.has_passive_clip = q.rear_passive_clip;
  if (spec.has_passive_clip) {
    spec.clip_normal_world = {dir_sign * c0, dir_sign * s0};
    const double body_proj = q.body_x * spec.clip_normal_world.x +
      q.body_y * spec.clip_normal_world.y;
    spec.clip_rhs_world = body_proj - q.half_length - q.pose_uncertainty_m;
  }

  // Straight translation: exact single elongated rectangle (zero chord discretization error).
  if (std::abs(kappa) <= 1e-6 || d_brake <= 1e-9) {
    const double shift = 0.5 * dir_sign * d_brake;
    spec.poses[0] = {{q.body_x + shift * c0, q.body_y + shift * s0}, c0, s0};
    spec.pose_count = 1;
    spec.box_half_length = q.half_length + 0.5 * d_brake;
    spec.box_half_width = q.half_width;
    spec.body_margin_m = q.rear_passive_clip ?
      q.pose_uncertainty_m : (q.margin_m + q.pose_uncertainty_m);
    spec.active_margin_m = q.margin_m + q.pose_uncertainty_m + u_reach;
    return spec;
  }

  // Curved constant-curvature arc: exact set nesting in s (d(s1) <= d(s2) => S(s1) \subset S(s2)).
  const int n = std::clamp(q.pose_samples, 4, 16);
  const double fp_diag = std::hypot(q.half_length, q.half_width);
  const double step_arc = d_brake / static_cast<double>(n);
  // Half-step displacement bound covering both translation and corner rotation between samples.
  const double chord_margin = 0.5 * step_arc * (1.0 + std::abs(kappa) * fp_diag);

  spec.pose_count = static_cast<size_t>(n + 1);
  spec.box_half_length = q.half_length;
  spec.box_half_width = q.half_width;
  spec.body_margin_m = (q.rear_passive_clip ?
    q.pose_uncertainty_m : (q.margin_m + q.pose_uncertainty_m)) + chord_margin;
  spec.active_margin_m = q.margin_m + q.pose_uncertainty_m + chord_margin + u_reach;

  for (int i = 0; i <= n; ++i) {
    const double u_signed = dir_sign * d_brake * (static_cast<double>(i) / static_cast<double>(n));
    const double dpsi = kappa * u_signed;
    const double lx = std::sin(dpsi) / kappa;
    const double ly = (1.0 - std::cos(dpsi)) / kappa;
    const double wx = q.body_x + c0 * lx - s0 * ly;
    const double wy = q.body_y + s0 * lx + c0 * ly;
    const double psi = q.body_yaw + dpsi;
    spec.poses[static_cast<size_t>(i)] = {{wx, wy}, std::cos(psi), std::sin(psi)};
  }
  return spec;
}

// Build swept footprint tube for pure in-place rotation (v = 0, w != 0).
inline DirectionalTubeSpec buildRotationBrakingTube(
  const DirectionalEnvelopeQuery & q, double tau_s, double yaw_rate_radps)
{
  DirectionalTubeSpec spec;
  const double fp_diag = std::hypot(q.half_length, q.half_width);
  const double a_yaw = (fp_diag > 1e-6) ? (q.decel_mps2 / fp_diag) : q.decel_mps2;
  const double abs_w = std::abs(yaw_rate_radps);
  const double t_stop = tau_s + (a_yaw > 0.0 ? abs_w / a_yaw : 0.0);
  const double total_angle = std::copysign(
    abs_w * tau_s + (a_yaw > 0.0 ? 0.5 * abs_w * abs_w / a_yaw : 0.0), yaw_rate_radps);
  const double u_reach = q.obstacle_speed_mps * t_stop;

  const int n = std::clamp(q.pose_samples, 4, 16);
  const double chord_margin = 0.5 * (std::abs(total_angle) / static_cast<double>(n)) * fp_diag;

  spec.pose_count = static_cast<size_t>(n + 1);
  spec.box_half_length = q.half_length;
  spec.box_half_width = q.half_width;
  spec.body_margin_m = q.margin_m + q.pose_uncertainty_m + chord_margin;
  spec.active_margin_m = spec.body_margin_m + u_reach;
  // Pure rotation sweeps all sides equally, so never clip the u-envelope.
  spec.has_passive_clip = false;

  for (int i = 0; i <= n; ++i) {
    const double frac = static_cast<double>(i) / static_cast<double>(n);
    const double psi = q.body_yaw + total_angle * frac;
    spec.poses[static_cast<size_t>(i)] = {{q.body_x, q.body_y}, std::cos(psi), std::sin(psi)};
  }
  return spec;
}

// Verify whether `tube` is strictly contained inside `profile` (centered at `profile.origin`).
inline bool tubeContainedInProfile(
  const DirectionalTubeSpec & tube, const PolarFreeProfile & profile)
{
  if (tube.pose_count == 0) {return false;}
  const double box_diag = std::hypot(tube.box_half_length, tube.box_half_width);

  // Shift poses into profile-local coordinates once and find maximum radial reach.
  std::array<FootprintPose, 17> local_poses{};
  double max_reach = 0.0;
  for (size_t i = 0; i < tube.pose_count; ++i) {
    const double px = tube.poses[i].center.x - profile.origin.x;
    const double py = tube.poses[i].center.y - profile.origin.y;
    local_poses[i] = {{px, py}, tube.poses[i].cosine, tube.poses[i].sine};
    max_reach = std::max(max_reach, std::hypot(px, py) + box_diag);
  }
  const double r_prune = max_reach + tube.active_margin_m + 1e-6;
  const double r_far = r_prune + 2.0;

  // Shift passive half-plane RHS into profile-local coordinates:
  // (origin + p_local) . n >= rhs_world  <=>  p_local . n >= rhs_world - origin . n.
  const double clip_rhs_local = tube.has_passive_clip ?
    (tube.clip_rhs_world - (profile.origin.x * tube.clip_normal_world.x +
     profile.origin.y * tube.clip_normal_world.y)) : 0.0;

  for (size_t k = 0; k < PolarFreeProfile::kSectors; ++k) {
    const double r_k = profile.radii[k];
    if (!std::isfinite(r_k)) {return false;}
    if (r_k >= r_prune) {continue;}

    const auto wedge = detail::buildOuterWedgePoly(k, r_k, r_far);
    detail::SmallConvexPoly active_wedge = wedge;
    bool check_active = true;
    if (tube.has_passive_clip) {
      active_wedge = detail::clipHalfPlane(wedge, tube.clip_normal_world, clip_rhs_local);
      check_active = (active_wedge.count >= 3);
    }

    for (size_t i = 0; i < tube.pose_count; ++i) {
      const auto & pose = local_poses[i];
      const double pose_reach = std::hypot(pose.center.x, pose.center.y) + box_diag;
      if (r_k >= pose_reach + tube.active_margin_m + 1e-6) {continue;}

      if (r_k < pose_reach + tube.body_margin_m + 1e-6) {
        const double d_body = detail::rotatedBoxToCcwConvexPolyDist(
          pose, tube.box_half_length, tube.box_half_width, wedge);
        if (d_body <= 0.0 || d_body < tube.body_margin_m) {return false;}
      }

      if (check_active && tube.active_margin_m > tube.body_margin_m) {
        const double d_act = detail::rotatedBoxToCcwConvexPolyDist(
          pose, tube.box_half_length, tube.box_half_width, active_wedge);
        if (d_act <= 0.0 || d_act < tube.active_margin_m) {return false;}
      }
    }
  }
  return true;
}

// A sector uses the nearest radius of an entire cell for every angle it covers.
// Check the actual cells where that over-approximation cannot prove containment.
inline bool tubeContainedInGrid(
  const DirectionalTubeSpec & tube, const MapView & map, int cell_budget)
{
  const double r = map.resolution;
  if (!map.data || !(std::isfinite(r) && r > 0.0) || map.width <= 0 || map.height <= 0 ||
    tube.pose_count == 0 || cell_budget <= 0)
  {
    return false;
  }
  constexpr double guard_m = 1e-9;
  for (size_t i = 0; i < tube.pose_count; ++i) {
    const auto & pose = tube.poses[i];
    const double x = pose.center.x - map.origin_x;
    const double y = pose.center.y - map.origin_y;
    const double reach = tube.active_margin_m + guard_m;
    const double hx = std::abs(pose.cosine) * tube.box_half_length +
      std::abs(pose.sine) * tube.box_half_width + reach;
    const double hy = std::abs(pose.sine) * tube.box_half_length +
      std::abs(pose.cosine) * tube.box_half_width + reach;
    // The map exterior is unobserved. Bound the search before converting to indices.
    if (!(x - hx > 0.0 && y - hy > 0.0 && x + hx < map.width * r && y + hy < map.height * r)) {
      return false;
    }
    const int x_lo = static_cast<int>((x - hx) / r);
    const int x_hi = std::min(map.width - 1, static_cast<int>((x + hx) / r));
    const int y_lo = static_cast<int>((y - hy) / r);
    const int y_hi = std::min(map.height - 1, static_cast<int>((y + hy) / r));
    const int64_t cells = static_cast<int64_t>(x_hi - x_lo + 1) * (y_hi - y_lo + 1);
    if (cells > cell_budget) {return false;}
    cell_budget -= static_cast<int>(cells);
    for (int gy = y_lo; gy <= y_hi; ++gy) {
      const size_t row = static_cast<size_t>(gy) * static_cast<size_t>(map.width);
      for (int gx = x_lo; gx <= x_hi; ++gx) {
        if (!isPhysicalMapObstacleOrUnknown(map.data[row + static_cast<size_t>(gx)])) {continue;}
        const double left = map.origin_x + gx * r;
        const double bottom = map.origin_y + gy * r;
        detail::SmallConvexPoly cell;
        cell.v = {{{left, bottom}, {left + r, bottom}, {left + r, bottom + r}, {left, bottom + r}}};
        cell.count = 4;
        const double d_body = detail::rotatedBoxToCcwConvexPolyDist(
          pose, tube.box_half_length, tube.box_half_width, cell);
        if (d_body <= tube.body_margin_m + guard_m) {return false;}
        if (d_body > reach) {continue;}
        if (!tube.has_passive_clip) {return false;}

        const auto active = detail::clipHalfPlane(cell, tube.clip_normal_world, tube.clip_rhs_world);
        if (active.count == 0) {continue;}
        if (active.count < 3 ||
          detail::rotatedBoxToCcwConvexPolyDist(
            pose, tube.box_half_length, tube.box_half_width, active) <= reach)
        {
          return false;
        }
      }
    }
  }
  return true;
}

struct DirectionalFreeSpace
{
  const PolarFreeProfile & map_profile;
  const PolarFreeProfile * lidar_profile;
  const MapView * map;
  int cell_budget;

  bool contains(const DirectionalTubeSpec & tube) const
  {
    return (!lidar_profile || tubeContainedInProfile(tube, *lidar_profile)) &&
           (tubeContainedInProfile(tube, map_profile) ||
           (map && tubeContainedInGrid(tube, *map, cell_budget)));
  }
};

// Compute the minimum Euclidean clearance from the initial chassis footprint F(q_0) to the
// verified free boundary inside the motion-active region, minus `pose_uncertainty_m`
// (matches isotropic `effective_radius_m` semantics: clearance before subtracting `margin_m`).
inline double activeFootprintClearance(
  const DirectionalEnvelopeQuery & q, double sign_dir,
  const PolarFreeProfile & map_profile, const PolarFreeProfile * lidar_profile)
{
  const double c0 = std::cos(q.body_yaw);
  const double s0 = std::sin(q.body_yaw);
  const double dir_sign = sign_dir < 0.0 ? -1.0 : 1.0;
  const Point2 clip_n{dir_sign * c0, dir_sign * s0};
  const double clip_rhs_world = q.body_x * clip_n.x + q.body_y * clip_n.y -
    q.half_length - q.pose_uncertainty_m;

  auto profileClearance = [&](const PolarFreeProfile & prof) -> double {
      const FootprintPose local_pose{
        {q.body_x - prof.origin.x, q.body_y - prof.origin.y}, c0, s0};
      const double body_off = std::hypot(local_pose.center.x, local_pose.center.y);
      const double fp_diag = std::hypot(q.half_length, q.half_width);
      const double clip_rhs_local = clip_rhs_world -
        (prof.origin.x * clip_n.x + prof.origin.y * clip_n.y);
      double best = std::numeric_limits<double>::infinity();
      for (size_t k = 0; k < PolarFreeProfile::kSectors; ++k) {
        const double r_k = prof.radii[k];
        if (!std::isfinite(r_k)) {return 0.0;}
        if (r_k >= body_off + fp_diag + best) {continue;}
        const double r_far = std::max(r_k + 2.0, body_off + fp_diag + 4.0);
        auto wedge = detail::buildOuterWedgePoly(k, r_k, r_far);
        if (q.rear_passive_clip) {
          wedge = detail::clipHalfPlane(wedge, clip_n, clip_rhs_local);
          if (wedge.count < 3) {continue;}
        }
        const double d = detail::rotatedBoxToCcwConvexPolyDist(
          local_pose, q.half_length, q.half_width, wedge);
        if (d < best) {best = d;}
      }
      const double unc = std::max(0.0,
        std::isfinite(q.pose_uncertainty_m) ? q.pose_uncertainty_m : 0.0);
      return std::isfinite(best) ? std::max(0.0, best - unc) : 0.0;
    };

  double clearance = profileClearance(map_profile);
  if (lidar_profile) {
    clearance = std::min(clearance, profileClearance(*lidar_profile));
  }
  return std::max(0.0, clearance);
}

// Compute the maximum safe translational speed in [0, min(v_cap, w_cap / |kappa|)] via
// strictly monotonic bisection under exact constant curvature `kappa = w / v`.
// Restricting the upper bound to `w_cap / |kappa|` keeps `kappa` constant across the entire
// search interval, preserving strict arc nesting S(s1) \subset S(s2) for s1 <= s2.
inline double solveDirectionalSpeedLimit(
  const DirectionalEnvelopeQuery & q, double tau_s, double v_cap, double w_cap,
  double sign_dir, double kappa, const DirectionalFreeSpace & free_space,
  int bisection_iters = 14)
{
  if (!(std::isfinite(tau_s) && tau_s >= 0.0 && std::isfinite(v_cap) && v_cap > 0.0 &&
    std::isfinite(w_cap) && w_cap >= 0.0 &&
    std::isfinite(q.body_x) && std::isfinite(q.body_y) && std::isfinite(q.body_yaw) &&
    std::isfinite(q.decel_mps2) && q.decel_mps2 > 0.0 &&
    std::isfinite(q.margin_m) && q.margin_m >= 0.0 &&
    std::isfinite(q.pose_uncertainty_m) && q.pose_uncertainty_m >= 0.0 &&
    std::isfinite(q.obstacle_speed_mps) && q.obstacle_speed_mps >= 0.0 &&
    std::isfinite(kappa)))
  {
    return 0.0;
  }

  const double abs_kappa = std::abs(kappa);
  const double search_cap = (abs_kappa > 1e-6 && w_cap > 0.0) ?
    std::min(v_cap, w_cap / abs_kappa) : v_cap;
  if (!(search_cap > 0.0)) {return 0.0;}

  auto feasible = [&](double speed) -> bool {
      return free_space.contains(buildTranslationBrakingTube(q, tau_s, speed, sign_dir, kappa));
    };

  if (feasible(search_cap)) {return search_cap;}
  if (!feasible(0.0)) {return 0.0;}

  double lo = 0.0;
  double hi = search_cap;
  for (int i = 0; i < bisection_iters; ++i) {
    const double mid = 0.5 * (lo + hi);
    if (feasible(mid)) {lo = mid;}
    else {hi = mid;}
  }
  return lo;
}

// Compute the maximum safe in-place angular speed in [0, w_cap] via monotonic bisection.
inline double solveDirectionalYawLimit(
  const DirectionalEnvelopeQuery & q, double tau_s, double w_cap, double w_sign,
  const DirectionalFreeSpace & free_space,
  int bisection_iters = 12)
{
  if (!(std::isfinite(tau_s) && tau_s >= 0.0 && std::isfinite(w_cap) && w_cap > 0.0 &&
    std::isfinite(q.body_x) && std::isfinite(q.body_y) && std::isfinite(q.body_yaw) &&
    std::isfinite(q.decel_mps2) && q.decel_mps2 > 0.0 &&
    std::isfinite(q.margin_m) && q.margin_m >= 0.0 &&
    std::isfinite(q.pose_uncertainty_m) && q.pose_uncertainty_m >= 0.0 &&
    std::isfinite(q.obstacle_speed_mps) && q.obstacle_speed_mps >= 0.0))
  {
    return 0.0;
  }
  const double sign = w_sign < 0.0 ? -1.0 : 1.0;
  auto feasible = [&](double abs_w) -> bool {
      return free_space.contains(buildRotationBrakingTube(q, tau_s, sign * abs_w));
    };

  if (feasible(w_cap)) {return w_cap;}
  if (!feasible(0.0)) {return 0.0;}

  double lo = 0.0;
  double hi = w_cap;
  for (int i = 0; i < bisection_iters; ++i) {
    const double mid = 0.5 * (lo + hi);
    if (feasible(mid)) {lo = mid;}
    else {hi = mid;}
  }
  return lo;
}

}  // namespace agc_ground

#endif  // AGC_GROUND__DIRECTIONAL_BRAKING_ENVELOPE_HPP_
