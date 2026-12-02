// Deterministic 20 Hz SE(2) local obstacle-avoidance controller (ADR-0065).
// Zero ROS dependency: pure C++ header-only core for gtest, offline replay, and
// real-time execution inside local_controller_node.
//
// Perception & safety boundary (ADR-0064 / ADR-0045):
// - Map clearance uses /agc/map/navigation (with GroundMapSnapshot self-occlusion
//   exemption applied by the caller). kUnknown (-1), kInscribed (99), kLethal (100)
//   are ALWAYS hard collision constraints; LiDAR free space NEVER overrides map unknown.
// - Near-field LiDAR points (/agc/car_lidar/points, voxel-deduplicated to 0.05 m)
//   provide additional hard collision rejection and continuous clearance repulsion.
// - Footprint geometry (half_length, half_width, cell_epsilon) matches safety_policy.hpp.
#ifndef AGC_GROUND__LOCAL_DWA_SE2_HPP_
#define AGC_GROUND__LOCAL_DWA_SE2_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <tuple>
#include <vector>

#include "agc_ground/safety_policy.hpp"

namespace agc_ground
{

struct LocalDwaParams
{
  // Kinematic & dynamic limits (same source as ground.yaml / car.yaml).
  double v_max{1.5};
  double v_min{0.0};
  double w_max{2.0};
  double a_acc_max{1.8};
  double a_dec_max{3.0};
  double w_acc_max{3.0};
  double window_dt_s{0.35};

  // Slip-compensated forward rollout model (Husky A200 skid-steer, ADR-0004).
  double eta_omega{0.65};
  double horizon_s{1.5};
  double sim_dt_s{0.10};

  // Deterministic candidate grid.
  int v_samples{7};
  int w_samples{11};
  double rotate_in_place_v_thresh{0.35};
  double rotate_heading_thresh_rad{1.65};
  double min_rotate_rad{0.45};

  // Footprint & braking geometry (same source as safety_policy.hpp).
  double half_length{0.5037};
  double half_width{0.28545};
  double cell_epsilon{0.3536};
  double lidar_margin_m{0.12};
  double d_emergency_guard_m{1.05};
  double d_emergency{SafetyParams{}.d_emergency};
  double d_collision{SafetyParams{}.d_collision};
  double d_stop_margin{SafetyParams{}.d_stop_margin};
  bool dynamic_stop_distance{true};
  double a_brake{3.2754};
  double t_react{0.1841};
  int brake_sweep_samples{4};

  // Endogenous speed bump (distance + TTC velocity shaping).
  double a_comfort{1.0};
  double d_margin_m{0.35};
  double v_min_ref{0.15};
  double ttc_min_s{1.2};
  double clearance_influence_m{2.0};

  // Path tracking & goal arrival.
  double lookahead_min_m{1.2};
  double lookahead_max_m{3.2};
  double lookahead_time_s{1.2};
  double goal_tolerance_m{0.45};
  double goal_slowdown_dist_m{1.8};
  double path_search_back_m{1.5};
  double path_search_fwd_m{6.0};

  // Cost weights.
  double w_path{2.2};
  double w_heading{0.65};
  double w_clearance{1.2};
  double w_corridor{2.4};
  double w_vel{1.2};
  double w_smooth{0.30};
  double w_cost{0.8};
  double w_reverse{3.0};

  // Controlled short-range reverse escape (ADR-0054 / ADR-0065).
  bool reverse_enabled{true};
  double reverse_v_min{-0.40};
  double reverse_v_max{-0.15};
  double reverse_w_max{0.60};
  double reverse_max_distance_m{0.80};
  double reverse_target_distance_m{0.55};
  double reverse_timeout_s{3.0};
  double reverse_cooldown_s{2.0};
  double reverse_trigger_clearance_m{1.10};
  double reverse_release_gain_m{0.35};
  double reverse_horizon_s{0.80};
  double reverse_min_clearance_m{0.50};
};

inline std::string validateLocalDwaParams(const LocalDwaParams & p)
{
  auto fin = [](double x) {return std::isfinite(x);};
  if (!fin(p.v_max) || !(p.v_max > 0.0) || !fin(p.w_max) || !(p.w_max > 0.0)) {
    return "v_max and w_max must be finite and > 0";
  }
  if (!fin(p.v_min) || p.v_min < 0.0 || p.v_min > p.v_max) {
    return "v_min must be in [0, v_max]";
  }
  if (!fin(p.a_acc_max) || !(p.a_acc_max > 0.0) ||
    !fin(p.a_dec_max) || !(p.a_dec_max > 0.0) ||
    !fin(p.w_acc_max) || !(p.w_acc_max > 0.0) ||
    !fin(p.window_dt_s) || !(p.window_dt_s > 0.0))
  {
    return "acceleration limits and window_dt_s must be > 0";
  }
  if (!fin(p.eta_omega) || p.eta_omega < 0.2 || p.eta_omega > 1.2) {
    return "eta_omega must be in [0.2, 1.2]";
  }
  if (!fin(p.horizon_s) || !(p.horizon_s > 0.0) || !fin(p.sim_dt_s) || !(p.sim_dt_s > 0.0)) {
    return "horizon_s and sim_dt_s must be > 0";
  }
  if (p.v_samples < 2 || p.w_samples < 3) {
    return "v_samples must be >= 2 and w_samples >= 3";
  }
  if (!fin(p.half_length) || !(p.half_length > 0.0) ||
    !fin(p.half_width) || !(p.half_width > 0.0) ||
    !fin(p.cell_epsilon) || p.cell_epsilon < 0.0 ||
    !fin(p.lidar_margin_m) || p.lidar_margin_m < 0.0)
  {
    return "footprint parameters must be valid";
  }
  if (!fin(p.a_brake) || !(p.a_brake > 0.0) || !fin(p.t_react) || p.t_react < 0.0) {
    return "braking parameters must be valid";
  }
  if (!fin(p.d_emergency_guard_m) || p.d_emergency_guard_m < 0.0 ||
    !fin(p.d_emergency) || p.d_emergency <= 0.0 ||
    !fin(p.d_collision) || p.d_collision <= p.d_emergency ||
    !fin(p.d_stop_margin) || p.d_stop_margin < 0.0)
  {
    return "collision guard distances must be valid";
  }
  if (!fin(p.a_comfort) || !(p.a_comfort > 0.0) ||
    !fin(p.d_margin_m) || p.d_margin_m < 0.0 ||
    !fin(p.ttc_min_s) || !(p.ttc_min_s > 0.0) ||
    !fin(p.clearance_influence_m) || !(p.clearance_influence_m > 0.0))
  {
    return "speed shaping parameters must be valid";
  }
  if (!fin(p.reverse_v_min) || !fin(p.reverse_v_max) ||
    !(p.reverse_v_min <= p.reverse_v_max) || !(p.reverse_v_max < 0.0) ||
    !fin(p.reverse_max_distance_m) || !(p.reverse_max_distance_m > 0.0) ||
    !fin(p.reverse_timeout_s) || !(p.reverse_timeout_s > 0.0))
  {
    return "reverse escape parameters must be valid";
  }
  return "";
}

struct LocalPathPoint
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
  double s{0.0};
};

struct LocalDwaInput
{
  double now_s{0.0};
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
  double cur_v{0.0};
  double cur_w{0.0};
  double prev_cmd_v{0.0};
  double prev_cmd_w{0.0};

  MapView map{};
  bool map_valid{false};

  const std::vector<std::array<double, 2>> * lidar_points{nullptr};
  double lidar_voxel_radius_m{0.0};

  const std::vector<LocalPathPoint> * path{nullptr};
  double progress_s_hint{0.0};

  // Set when ADR-0054 recovery enters SUSPECTED so reverse escape can engage
  // if forward clearance is insufficient.
  bool recovery_suspected{false};
  bool allow_reverse{true};
};

struct LocalDwaOutput
{
  bool valid{false};
  bool finished{false};
  double v{0.0};
  double w{0.0};
  double progress_s{0.0};
  double heading_err_rad{0.0};
  double min_clearance_m{0.0};
  double forward_clearance_m{0.0};
  double v_ref_mps{0.0};
  bool reverse_active{false};
  bool request_replan{false};
  int evaluated_candidates{0};
  int feasible_candidates{0};
  std::string mode{"invalid_input"};
};

namespace detail
{

constexpr double kDwaPi = 3.14159265358979323846;

inline double wrapAngle(double a)
{
  while (a > kDwaPi) {a -= 2.0 * kDwaPi;}
  while (a < -kDwaPi) {a += 2.0 * kDwaPi;}
  return a;
}

// 1D exact squared Euclidean distance transform (Felzenszwalb & Huttenlocher, O(n)).
inline void distanceTransform1D(
  const double * f, int n, double * d,
  std::vector<int> & v, std::vector<double> & z)
{
  if (n <= 0) {return;}
  if (static_cast<int>(v.size()) < n) {v.resize(static_cast<size_t>(n));}
  if (static_cast<int>(z.size()) < n + 1) {z.resize(static_cast<size_t>(n + 1));}
  constexpr double kInf = 1e20;
  int k = 0;
  v[0] = 0;
  z[0] = -kInf;
  z[1] = kInf;
  for (int q = 1; q < n; ++q) {
    if (f[q] >= kInf * 0.5) {continue;}
    double s = 0.0;
    while (true) {
      const int vk = v[static_cast<size_t>(k)];
      if (f[vk] >= kInf * 0.5) {
        s = -kInf;
        break;
      }
      s = ((f[q] + static_cast<double>(q * q)) -
        (f[vk] + static_cast<double>(vk * vk))) /
        static_cast<double>(2 * (q - vk));
      if (s <= z[static_cast<size_t>(k)]) {
        if (k == 0) {break;}
        --k;
      } else {
        break;
      }
    }
    if (f[v[static_cast<size_t>(k)]] >= kInf * 0.5) {
      v[static_cast<size_t>(k)] = q;
      z[static_cast<size_t>(k)] = -kInf;
      z[static_cast<size_t>(k + 1)] = kInf;
    } else {
      ++k;
      v[static_cast<size_t>(k)] = q;
      z[static_cast<size_t>(k)] = s;
      z[static_cast<size_t>(k + 1)] = kInf;
    }
  }
  k = 0;
  for (int q = 0; q < n; ++q) {
    while (z[static_cast<size_t>(k + 1)] < static_cast<double>(q)) {++k;}
    const int vk = v[static_cast<size_t>(k)];
    if (f[vk] >= kInf * 0.5) {
      d[q] = kInf;
    } else {
      const double diff = static_cast<double>(q - vk);
      d[q] = diff * diff + f[vk];
    }
  }
}

// Reusable per-tick workspace: local map distance field + local LiDAR spatial grid.
// Zero heap allocations on steady-state ticks.
struct LocalObstacleWorkspace
{
  // Local map window in map grid coordinates [gx0..gx1] x [gy0..gy1].
  int gx0{0}, gy0{0}, lw{0}, lh{0};
  double map_res{0.5};
  double map_ox{0.0}, map_oy{0.0};
  std::vector<double> dt_tmp;
  std::vector<double> dt_dist_m;  // exact Euclidean center-to-obstacle distance in meters
  std::vector<double> dt_in;
  std::vector<double> dt_out;
  std::vector<int> dt_v;
  std::vector<double> dt_z;

  // Local LiDAR spatial grid centered on robot (world-axis-aligned).
  double lidar_origin_x{0.0};
  double lidar_origin_y{0.0};
  double lidar_cell_m{0.25};
  double lidar_inv_cell{4.0};
  int lidar_dim{0};
  uint32_t lidar_gen{0};
  std::vector<uint32_t> cell_gen;
  std::vector<int> cell_head;
  std::vector<int> pt_next;
  std::vector<std::array<double, 2>> local_pts;

  void buildMapDistanceField(
    const MapView & m, double cx, double cy, double radius_m)
  {
    map_res = m.resolution;
    map_ox = m.origin_x;
    map_oy = m.origin_y;
    const int gcx = static_cast<int>(std::floor((cx - m.origin_x) / m.resolution));
    const int gcy = static_cast<int>(std::floor((cy - m.origin_y) / m.resolution));
    const int rad_cells = static_cast<int>(std::ceil(radius_m / m.resolution)) + 2;
    gx0 = gcx - rad_cells;
    gy0 = gcy - rad_cells;
    lw = 2 * rad_cells + 1;
    lh = 2 * rad_cells + 1;
    const size_t total = static_cast<size_t>(lw) * static_cast<size_t>(lh);
    dt_tmp.resize(total);
    dt_dist_m.resize(total);
    constexpr double kInf = 1e20;

    // Pass 1: column-wise 1D DT. Out-of-map cells are treated as kUnknown (hard obstacle).
    dt_in.resize(static_cast<size_t>(std::max(lw, lh)));
    dt_out.resize(static_cast<size_t>(std::max(lw, lh)));
    for (int lx = 0; lx < lw; ++lx) {
      const int gx = gx0 + lx;
      for (int ly = 0; ly < lh; ++ly) {
        const int gy = gy0 + ly;
        bool hard = true;
        if (gx >= 0 && gx < m.width && gy >= 0 && gy < m.height) {
          const int8_t val = m.data[static_cast<size_t>(gy) * static_cast<size_t>(m.width) +
            static_cast<size_t>(gx)];
          const CellRisk risk = classifyCellRisk(static_cast<int>(val));
          hard = (risk == CellRisk::kBlocked || risk == CellRisk::kUnknown);
        }
        dt_in[static_cast<size_t>(ly)] = hard ? 0.0 : kInf;
      }
      distanceTransform1D(dt_in.data(), lh, dt_out.data(), dt_v, dt_z);
      for (int ly = 0; ly < lh; ++ly) {
        dt_tmp[static_cast<size_t>(ly) * static_cast<size_t>(lw) + static_cast<size_t>(lx)] =
          dt_out[static_cast<size_t>(ly)];
      }
    }
    // Pass 2: row-wise 1D DT.
    for (int ly = 0; ly < lh; ++ly) {
      const double * row = dt_tmp.data() + static_cast<size_t>(ly) * static_cast<size_t>(lw);
      distanceTransform1D(row, lw, dt_out.data(), dt_v, dt_z);
      double * dst = dt_dist_m.data() + static_cast<size_t>(ly) * static_cast<size_t>(lw);
      for (int lx = 0; lx < lw; ++lx) {
        const double d2 = dt_out[static_cast<size_t>(lx)];
        dst[lx] = (d2 >= kInf * 0.5) ? radius_m : (std::sqrt(d2) * map_res);
      }
    }
  }

  double queryMapCenterDistance(double wx, double wy, double fallback_m) const
  {
    const int gx = static_cast<int>(std::floor((wx - map_ox) / map_res));
    const int gy = static_cast<int>(std::floor((wy - map_oy) / map_res));
    const int lx = gx - gx0;
    const int ly = gy - gy0;
    if (lx < 0 || lx >= lw || ly < 0 || ly >= lh) {return 0.0;}
    return std::min(fallback_m,
      dt_dist_m[static_cast<size_t>(ly) * static_cast<size_t>(lw) + static_cast<size_t>(lx)]);
  }

  void buildLidarGrid(
    const std::vector<std::array<double, 2>> * pts, double cx, double cy, double radius_m)
  {
    lidar_cell_m = 0.25;
    lidar_inv_cell = 1.0 / lidar_cell_m;
    const double half = std::max(radius_m + 0.5, 1.0);
    const int dim = static_cast<int>(std::ceil((2.0 * half) * lidar_inv_cell)) + 2;
    const size_t total = static_cast<size_t>(dim) * static_cast<size_t>(dim);
    if (lidar_dim != dim || cell_gen.size() != total) {
      lidar_dim = dim;
      cell_gen.assign(total, 0);
      cell_head.assign(total, -1);
      lidar_gen = 1;
    } else if (++lidar_gen == 0) {
      std::fill(cell_gen.begin(), cell_gen.end(), 0);
      lidar_gen = 1;
    }
    lidar_origin_x = cx - half;
    lidar_origin_y = cy - half;
    local_pts.clear();
    pt_next.clear();
    if (!pts || pts->empty()) {return;}
    const double r_sq = half * half;
    for (const auto & q : *pts) {
      const double dx = q[0] - cx;
      const double dy = q[1] - cy;
      if (!std::isfinite(dx) || !std::isfinite(dy)) {continue;}
      if (dx * dx + dy * dy > r_sq) {continue;}
      const int gx = static_cast<int>(std::floor((q[0] - lidar_origin_x) * lidar_inv_cell));
      const int gy = static_cast<int>(std::floor((q[1] - lidar_origin_y) * lidar_inv_cell));
      if (gx < 0 || gx >= lidar_dim || gy < 0 || gy >= lidar_dim) {continue;}
      const int idx = gy * lidar_dim + gx;
      const int pid = static_cast<int>(local_pts.size());
      local_pts.push_back(q);
      if (cell_gen[static_cast<size_t>(idx)] != lidar_gen) {
        cell_gen[static_cast<size_t>(idx)] = lidar_gen;
        cell_head[static_cast<size_t>(idx)] = pid;
        pt_next.push_back(-1);
      } else {
        pt_next.push_back(cell_head[static_cast<size_t>(idx)]);
        cell_head[static_cast<size_t>(idx)] = pid;
      }
    }
  }
};

}  // namespace detail

class LocalDwaController
{
public:
  explicit LocalDwaController(const LocalDwaParams & p = LocalDwaParams())
  {
    setParams(p);
  }

  void setParams(const LocalDwaParams & p)
  {
    params_ = p;
    params_error_ = validateLocalDwaParams(p);
  }

  const LocalDwaParams & params() const {return params_;}
  const std::string & paramsError() const {return params_error_;}

  void reset()
  {
    reverse_active_ = false;
    reverse_start_s_ = 0.0;
    reverse_start_x_ = 0.0;
    reverse_start_y_ = 0.0;
    reverse_start_fwd_clr_ = 0.0;
    reverse_cooldown_until_s_ = -1e9;
  }

  bool reverseActive() const {return reverse_active_;}

  // Compute deterministic velocity command (v, w) for the current tick.
  LocalDwaOutput compute(const LocalDwaInput & in)
  {
    LocalDwaOutput out;
    if (!params_error_.empty() || !in.map_valid || !in.map.data ||
      in.map.width <= 0 || in.map.height <= 0 || !(in.map.resolution > 0.0) ||
      !std::isfinite(in.now_s) || !std::isfinite(in.x) || !std::isfinite(in.y) ||
      !std::isfinite(in.yaw) || !std::isfinite(in.cur_v) || !std::isfinite(in.cur_w) ||
      !in.path || in.path->size() < 2)
    {
      out.mode = "invalid_input";
      return out;
    }

    const LocalDwaParams & p = params_;
    const auto & path = *in.path;

    // 1. Build fast local obstacle workspace (map DT + LiDAR spatial grid) first so
    // lookahead selection can skip past any newly blocked obstacle on the global path.
    const double r_fp = std::hypot(p.half_length, p.half_width);
    const double max_travel = p.v_max * p.horizon_s + brakingDistance(p.v_max);
    const double ws_radius = max_travel + r_fp + p.clearance_influence_m + p.cell_epsilon;
    ws_.buildMapDistanceField(in.map, in.x, in.y, ws_radius);
    ws_.buildLidarGrid(in.lidar_points, in.x, in.y, ws_radius);

    // 2. Project current pose onto global path (bounded around progress_s_hint) and check goal.
    const PathTrackTarget target = computePathTarget(path, in.x, in.y, in.yaw, in.cur_v,
      in.progress_s_hint, in.map);
    out.progress_s = target.progress_s;
    out.heading_err_rad = target.heading_err_rad;
    if (target.dist_to_goal <= p.goal_tolerance_m) {
      reverse_active_ = false;
      out.valid = true;
      out.finished = true;
      out.v = 0.0;
      out.w = 0.0;
      out.mode = "at_goal";
      return out;
    }

    // Measure current forward corridor clearance (map + LiDAR).
    out.forward_clearance_m = computeForwardClearance(
      in.map, in.x, in.y, in.yaw, in.lidar_voxel_radius_m);

    // 3. Handle ongoing controlled short-range reverse escape episode (Phase 3).
    if (reverse_active_) {
      const double rev_dist = std::hypot(in.x - reverse_start_x_, in.y - reverse_start_y_);
      const double rev_elapsed = in.now_s - reverse_start_s_;
      const bool cleared_ahead =
        out.forward_clearance_m >= reverse_start_fwd_clr_ + p.reverse_release_gain_m &&
        out.forward_clearance_m >= p.reverse_trigger_clearance_m;
      const bool reached_dist = rev_dist >= p.reverse_target_distance_m;
      const bool hit_cap = rev_dist >= p.reverse_max_distance_m ||
        rev_elapsed >= p.reverse_timeout_s || rev_elapsed < 0.0;
      if (cleared_ahead || reached_dist || hit_cap || !p.reverse_enabled || !in.allow_reverse) {
        reverse_active_ = false;
        reverse_cooldown_until_s_ = in.now_s + p.reverse_cooldown_s;
        out.valid = true;
        out.v = 0.0;
        out.w = 0.0;
        out.reverse_active = false;
        out.request_replan = true;
        out.mode = "reverse_complete";
        return out;
      }
      // Continue reversing using best feasible reverse primitive.
      const CandidateResult rev = evaluateReverseCandidates(in, target);
      out.evaluated_candidates += rev.evaluated;
      out.feasible_candidates += rev.feasible;
      if (rev.found) {
        out.valid = true;
        out.v = rev.v;
        out.w = rev.w;
        out.min_clearance_m = rev.min_clearance;
        out.v_ref_mps = rev.v_ref;
        out.reverse_active = true;
        out.mode = "reverse_escape";
        return out;
      }
      // Rear became blocked mid-escape: stop immediately and request unanchored replan.
      reverse_active_ = false;
      reverse_cooldown_until_s_ = in.now_s + p.reverse_cooldown_s;
      out.valid = true;
      out.v = 0.0;
      out.w = 0.0;
      out.reverse_active = false;
      out.request_replan = true;
      out.mode = "blocked";
      return out;
    }

    // 4. Evaluate deterministic forward + in-place rotation candidates.
    const CandidateResult fwd = evaluateForwardCandidates(in, target, out.forward_clearance_m);
    out.evaluated_candidates += fwd.evaluated;
    out.feasible_candidates += fwd.feasible;

    // Trigger reverse escape when:
    // (a) all forward/rotate candidates are infeasible, OR
    // (b) recovery FSM is SUSPECTED and forward clearance is insufficient.
    const bool cooldown_ok = in.now_s >= reverse_cooldown_until_s_;
    const bool want_reverse = p.reverse_enabled && in.allow_reverse && cooldown_ok && (
      !fwd.found ||
      (in.recovery_suspected && out.forward_clearance_m < p.reverse_trigger_clearance_m));

    if (want_reverse) {
      const CandidateResult rev = evaluateReverseCandidates(in, target);
      out.evaluated_candidates += rev.evaluated;
      out.feasible_candidates += rev.feasible;
      if (rev.found) {
        reverse_active_ = true;
        reverse_start_s_ = in.now_s;
        reverse_start_x_ = in.x;
        reverse_start_y_ = in.y;
        reverse_start_fwd_clr_ = out.forward_clearance_m;
        out.valid = true;
        out.v = rev.v;
        out.w = rev.w;
        out.min_clearance_m = rev.min_clearance;
        out.v_ref_mps = rev.v_ref;
        out.reverse_active = true;
        out.mode = "reverse_escape";
        return out;
      }
    }

    if (!fwd.found) {
      out.valid = true;
      out.v = 0.0;
      out.w = 0.0;
      out.min_clearance_m = out.forward_clearance_m;
      out.mode = "blocked";
      return out;
    }

    out.valid = true;
    out.v = fwd.v;
    out.w = fwd.w;
    out.min_clearance_m = fwd.min_clearance;
    out.v_ref_mps = fwd.v_ref;
    out.mode = (std::fabs(fwd.v) <= 1e-6 && std::fabs(fwd.w) > 1e-6) ? "rotate" : "track";
    return out;
  }

  // Endogenous distance + TTC speed limit (exposed for unit testing & diagnostics).
  double referenceSpeed(double d_obs_m, double dist_to_goal_m) const
  {
    const LocalDwaParams & p = params_;
    const double d_eff = std::max(0.0, d_obs_m - p.d_margin_m);
    double v_dist = std::sqrt(2.0 * p.a_comfort * d_eff);
    const double v_ttc = std::max(0.0, d_obs_m) / p.ttc_min_s;
    double v_ref = std::min(v_dist, v_ttc);
    if (dist_to_goal_m < p.goal_slowdown_dist_m) {
      const double v_goal = std::sqrt(2.0 * p.a_comfort * std::max(0.0, dist_to_goal_m));
      v_ref = std::min(v_ref, v_goal);
    }
    return std::clamp(v_ref, p.v_min_ref, p.v_max);
  }

  double brakingDistance(double v) const
  {
    const double av = std::fabs(v);
    return av * params_.t_react + av * av / (2.0 * params_.a_brake);
  }

private:
  struct PathTrackTarget
  {
    double progress_s{0.0};
    double lookahead_x{0.0};
    double lookahead_y{0.0};
    double lookahead_yaw{0.0};
    double heading_err_rad{0.0};
    double dist_to_goal{0.0};
    bool need_in_place_turn{false};
  };

  struct CandidateResult
  {
    bool found{false};
    double v{0.0};
    double w{0.0};
    double cost{std::numeric_limits<double>::infinity()};
    double min_clearance{0.0};
    double v_ref{0.0};
    int evaluated{0};
    int feasible{0};
  };

  PathTrackTarget computePathTarget(
    const std::vector<LocalPathPoint> & path,
    double x, double y, double yaw, double cur_v, double progress_s_hint,
    const MapView & m) const
  {
    const LocalDwaParams & p = params_;
    PathTrackTarget t;
    const double total_s = path.back().s;

    // Bounded closest-point search around progress_s_hint (fall back to full scan if needed).
    const double s_lo = std::max(0.0, progress_s_hint - p.path_search_back_m);
    const double s_hi = (progress_s_hint > 0.0) ?
      std::min(total_s, progress_s_hint + p.path_search_fwd_m) : total_s;

    size_t best_i = 0;
    double best_d2 = std::numeric_limits<double>::infinity();
    for (size_t i = 0; i < path.size(); ++i) {
      if (progress_s_hint > 0.0 && (path[i].s < s_lo || path[i].s > s_hi)) {continue;}
      const double dx = path[i].x - x;
      const double dy = path[i].y - y;
      const double d2 = dx * dx + dy * dy;
      if (d2 < best_d2) {
        best_d2 = d2;
        best_i = i;
      }
    }
    if (!std::isfinite(best_d2) || best_d2 > 9.0) {
      best_d2 = std::numeric_limits<double>::infinity();
      for (size_t i = 0; i < path.size(); ++i) {
        const double dx = path[i].x - x;
        const double dy = path[i].y - y;
        const double d2 = dx * dx + dy * dy;
        if (d2 < best_d2) {
          best_d2 = d2;
          best_i = i;
        }
      }
    }
    t.progress_s = path[best_i].s;
    t.dist_to_goal = std::hypot(path.back().x - x, path.back().y - y);

    const double la = std::clamp(
      std::max(p.lookahead_min_m, std::fabs(cur_v) * p.lookahead_time_s + 0.8),
      p.lookahead_min_m, p.lookahead_max_m);
    const double target_s = std::min(total_s, t.progress_s + la);
    size_t la_i = best_i;
    while (la_i + 1 < path.size() && path[la_i].s < target_s) {++la_i;}

    // If the nominal lookahead point sits inside a newly perceived obstacle on the path,
    // slide it forward to the first clear waypoint beyond the obstacle (up to +3.5 m).
    const double half_diag = std::hypot(0.5 * m.resolution, 0.5 * m.resolution);
    const double la_clear_min = p.half_width + p.cell_epsilon + half_diag;
    const double max_slide_s = std::min(total_s, target_s + 3.5);
    while (la_i + 1 < path.size() && path[la_i].s < max_slide_s) {
      const double d_obs = ws_.queryMapCenterDistance(
        path[la_i].x, path[la_i].y, la_clear_min + 0.5);
      if (d_obs >= la_clear_min) {break;}
      ++la_i;
    }

    t.lookahead_x = path[la_i].x;
    t.lookahead_y = path[la_i].y;
    const double bearing = std::atan2(t.lookahead_y - y, t.lookahead_x - x);
    t.lookahead_yaw = (la_i + 1 < path.size()) ? path[la_i].yaw : bearing;
    t.heading_err_rad = detail::wrapAngle(bearing - yaw);
    t.need_in_place_turn = std::fabs(t.heading_err_rad) > p.rotate_heading_thresh_rad;
    return t;
  }

  // Exact footprint collision + clearance + cost query at pose (x, y, psi).
  // Returns false if pose collides with map kBlocked/kUnknown or LiDAR obstacle.
  bool evaluatePose(
    const MapView & m, double x, double y, double psi,
    double lidar_voxel_radius_m,
    double * out_clearance_m, double * out_cell_cost) const
  {
    const LocalDwaParams & p = params_;
    const double c = std::cos(psi);
    const double s = std::sin(psi);
    const FootprintPose fp{{x, y}, c, s};
    const double r_fp = std::hypot(p.half_length, p.half_width);
    const double pad = p.cell_epsilon;

    // 1. Map hard collision check over exact footprint AABB.
    const double aabb_r = r_fp + pad + m.resolution;
    const int gx0 = static_cast<int>(std::floor((x - aabb_r - m.origin_x) / m.resolution));
    const int gx1 = static_cast<int>(std::floor((x + aabb_r - m.origin_x) / m.resolution));
    const int gy0 = static_cast<int>(std::floor((y - aabb_r - m.origin_y) / m.resolution));
    const int gy1 = static_cast<int>(std::floor((y + aabb_r - m.origin_y) / m.resolution));

    double max_cost_norm = 0.0;
    for (int gy = gy0; gy <= gy1; ++gy) {
      for (int gx = gx0; gx <= gx1; ++gx) {
        const Point2 pc{
          m.origin_x + (static_cast<double>(gx) + 0.5) * m.resolution,
          m.origin_y + (static_cast<double>(gy) + 0.5) * m.resolution};
        if (!insideFootprint(pc, fp, p.half_length, p.half_width, pad)) {continue;}
        if (gx < 0 || gx >= m.width || gy < 0 || gy >= m.height) {
          return false;  // Out-of-map is kUnknown -> hard collision.
        }
        const int val = static_cast<int>(
          m.data[static_cast<size_t>(gy) * static_cast<size_t>(m.width) +
          static_cast<size_t>(gx)]);
        const CellRisk risk = classifyCellRisk(val);
        if (risk == CellRisk::kBlocked || risk == CellRisk::kUnknown) {
          return false;
        }
        if (risk == CellRisk::kCost) {
          max_cost_norm = std::max(max_cost_norm, static_cast<double>(val) / 98.0);
        }
      }
    }

    // 2. Map clearance via O(1) precomputed local Euclidean distance transform.
    const double half_diag = std::hypot(0.5 * m.resolution, 0.5 * m.resolution);
    const double d_center = ws_.queryMapCenterDistance(x, y, p.clearance_influence_m + r_fp + half_diag);
    double clr = std::max(0.0, d_center - r_fp - half_diag);

    // 3. Near-field LiDAR collision + clearance via local spatial grid.
    if (!ws_.local_pts.empty()) {
      const double lpad = p.lidar_margin_m + std::max(0.0, lidar_voxel_radius_m);
      const double search_r = r_fp + std::min(p.clearance_influence_m, 2.0) + lpad;
      const int lgx0 = std::max(0, static_cast<int>(
          std::floor((x - search_r - ws_.lidar_origin_x) * ws_.lidar_inv_cell)));
      const int lgx1 = std::min(ws_.lidar_dim - 1, static_cast<int>(
          std::floor((x + search_r - ws_.lidar_origin_x) * ws_.lidar_inv_cell)));
      const int lgy0 = std::max(0, static_cast<int>(
          std::floor((y - search_r - ws_.lidar_origin_y) * ws_.lidar_inv_cell)));
      const int lgy1 = std::min(ws_.lidar_dim - 1, static_cast<int>(
          std::floor((y + search_r - ws_.lidar_origin_y) * ws_.lidar_inv_cell)));

      for (int gy = lgy0; gy <= lgy1; ++gy) {
        const int row = gy * ws_.lidar_dim;
        for (int gx = lgx0; gx <= lgx1; ++gx) {
          const int idx = row + gx;
          if (ws_.cell_gen[static_cast<size_t>(idx)] != ws_.lidar_gen) {continue;}
          for (int pid = ws_.cell_head[static_cast<size_t>(idx)]; pid >= 0;
            pid = ws_.pt_next[static_cast<size_t>(pid)])
          {
            const auto & q = ws_.local_pts[static_cast<size_t>(pid)];
            const Point2 pt{q[0], q[1]};
            if (insideFootprint(pt, fp, p.half_length, p.half_width, lpad)) {
              return false;
            }
            const double d_lidar = std::max(
              0.0, distanceToFootprint(pt, fp, p.half_length, p.half_width) - lpad);
            if (d_lidar < clr) {clr = d_lidar;}
          }
        }
      }
    }

    if (out_clearance_m) {*out_clearance_m = clr;}
    if (out_cell_cost) {*out_cell_cost = max_cost_norm;}
    return true;
  }

  // Verify initial braking sweep (mirrors safety_policy.hpp::evaluateSweep so chosen
  // commands won't immediately trigger safety swept_blocked).
  bool brakingSweepClear(
    const MapView & m, double x, double y, double yaw,
    double v, double w, double lidar_voxel_radius_m) const
  {
    const LocalDwaParams & p = params_;
    const double s_brake = brakingDistance(v);
    const double t_stop = p.t_react + std::fabs(v) / p.a_brake;
    const int n = std::max(1, p.brake_sweep_samples);
    const double dir = (v >= 0.0) ? 1.0 : -1.0;
    for (int k = 1; k <= n; ++k) {
      const double frac = static_cast<double>(k) / static_cast<double>(n);
      const double travelled = s_brake * frac;
      const double psi = yaw + w * t_stop * frac;
      const double px = x + dir * travelled * std::cos(psi);
      const double py = y + dir * travelled * std::sin(psi);
      if (!evaluatePose(m, px, py, psi, lidar_voxel_radius_m, nullptr, nullptr)) {
        return false;
      }
    }
    return true;
  }

  // Compute current forward corridor clearance (map + LiDAR) within 4.5 m.
  double computeForwardClearance(
    const MapView & m, double x, double y, double yaw, double lidar_voxel_radius_m) const
  {
    const LocalDwaParams & p = params_;
    const double c = std::cos(yaw);
    const double s = std::sin(yaw);
    const double half_w = p.half_width + p.cell_epsilon;
    const double half_diag = std::hypot(0.5 * m.resolution, 0.5 * m.resolution);
    double best = 4.5;

    const double scan_r = 4.5 + p.half_length + half_diag;
    const int gx0 = static_cast<int>(std::floor((x - scan_r - m.origin_x) / m.resolution));
    const int gx1 = static_cast<int>(std::floor((x + scan_r - m.origin_x) / m.resolution));
    const int gy0 = static_cast<int>(std::floor((y - scan_r - m.origin_y) / m.resolution));
    const int gy1 = static_cast<int>(std::floor((y + scan_r - m.origin_y) / m.resolution));

    for (int gy = gy0; gy <= gy1; ++gy) {
      for (int gx = gx0; gx <= gx1; ++gx) {
        const double pcx = m.origin_x + (static_cast<double>(gx) + 0.5) * m.resolution;
        const double pcy = m.origin_y + (static_cast<double>(gy) + 0.5) * m.resolution;
        const double dx = pcx - x;
        const double dy = pcy - y;
        const double lon = dx * c + dy * s;
        const double lat = -dx * s + dy * c;
        if (lon <= 0.0 || std::fabs(lat) > half_w) {continue;}
        bool hard = true;
        if (gx >= 0 && gx < m.width && gy >= 0 && gy < m.height) {
          const CellRisk r = classifyCellRisk(
            static_cast<int>(m.data[static_cast<size_t>(gy) * static_cast<size_t>(m.width) +
            static_cast<size_t>(gx)]));
          hard = (r == CellRisk::kBlocked || r == CellRisk::kUnknown);
        }
        if (!hard) {continue;}
        const double gap = std::max(0.0, lon - p.half_length - half_diag);
        if (gap < best) {best = gap;}
      }
    }

    const double lpad = p.lidar_margin_m + std::max(0.0, lidar_voxel_radius_m);
    for (const auto & q : ws_.local_pts) {
      const double dx = q[0] - x;
      const double dy = q[1] - y;
      const double lon = dx * c + dy * s;
      const double lat = -dx * s + dy * c;
      if (lon <= 0.0 || std::fabs(lat) > p.half_width + lpad) {continue;}
      const double gap = std::max(0.0, lon - p.half_length - lpad);
      if (gap < best) {best = gap;}
    }
    return best;
  }

  // Fast O(1) forward corridor probe along pose (x, y, psi) up to max_d using precomputed
  // map DT + local LiDAR spatial grid. Rewards trajectories whose endpoint opens into clear space.
  double probeForwardClearanceFast(
    double x, double y, double psi, double max_d, double lidar_voxel_radius_m) const
  {
    const LocalDwaParams & p = params_;
    const double c = std::cos(psi);
    const double s = std::sin(psi);
    const double half_w = p.half_width + p.cell_epsilon;
    const double half_diag = std::hypot(0.5 * ws_.map_res, 0.5 * ws_.map_res);
    const double lpad = p.lidar_margin_m + std::max(0.0, lidar_voxel_radius_m);
    const double l_half_w = p.half_width + lpad;
    constexpr int kProbes = 5;
    const double step = max_d / static_cast<double>(kProbes);
    double clear_d = max_d;

    for (int k = 1; k <= kProbes; ++k) {
      const double d_ahead = step * static_cast<double>(k);
      const double px = x + (p.half_length + d_ahead) * c;
      const double py = y + (p.half_length + d_ahead) * s;
      const double d_map = ws_.queryMapCenterDistance(px, py, max_d + half_w) - half_diag;
      if (d_map < half_w) {
        clear_d = std::min(clear_d, std::max(0.0, d_ahead - step * 0.5));
        break;
      }
      if (!ws_.local_pts.empty()) {
        const double search_r = l_half_w + step * 0.5;
        const int gx0 = std::max(0, static_cast<int>(
            std::floor((px - search_r - ws_.lidar_origin_x) * ws_.lidar_inv_cell)));
        const int gx1 = std::min(ws_.lidar_dim - 1, static_cast<int>(
            std::floor((px + search_r - ws_.lidar_origin_x) * ws_.lidar_inv_cell)));
        const int gy0 = std::max(0, static_cast<int>(
            std::floor((py - search_r - ws_.lidar_origin_y) * ws_.lidar_inv_cell)));
        const int gy1 = std::min(ws_.lidar_dim - 1, static_cast<int>(
            std::floor((py + search_r - ws_.lidar_origin_y) * ws_.lidar_inv_cell)));
        bool hit = false;
        for (int gy = gy0; gy <= gy1 && !hit; ++gy) {
          const int row = gy * ws_.lidar_dim;
          for (int gx = gx0; gx <= gx1 && !hit; ++gx) {
            const int idx = row + gx;
            if (ws_.cell_gen[static_cast<size_t>(idx)] != ws_.lidar_gen) {continue;}
            for (int pid = ws_.cell_head[static_cast<size_t>(idx)]; pid >= 0;
              pid = ws_.pt_next[static_cast<size_t>(pid)])
            {
              const auto & q = ws_.local_pts[static_cast<size_t>(pid)];
              const double dx = q[0] - x;
              const double dy = q[1] - y;
              const double lon = dx * c + dy * s;
              const double lat = -dx * s + dy * c;
              if (lon > 0.0 && std::fabs(lat) <= l_half_w) {
                const double gap = std::max(0.0, lon - p.half_length - lpad);
                if (gap < clear_d) {clear_d = gap;}
                if (gap <= d_ahead) {hit = true; break;}
              }
            }
          }
        }
        if (hit) {break;}
      }
    }
    return clear_d;
  }

  // Evaluate a single (v, w) candidate over [0, horizon_s] with slip-compensated kinematics.
  bool scoreCandidate(
    const LocalDwaInput & in, const PathTrackTarget & target,
    double v, double w, double horizon_s, bool is_reverse,
    double * out_cost, double * out_min_clr, double * out_v_ref) const
  {
    const LocalDwaParams & p = params_;
    // Immediate safety-layer parity check: braking sweep from current pose must be clean.
    if (!brakingSweepClear(in.map, in.x, in.y, in.yaw, v, w, in.lidar_voxel_radius_m)) {
      return false;
    }

    const bool pure_rot = (!is_reverse && std::fabs(v) <= 1e-6 && std::fabs(w) > 1e-6);
    if (pure_rot) {
      // Ensure a pure in-place rotation can turn meaningfully (at least min_rotate_rad)
      // without clipping walls; prevents trapped wiggles from masking dead-end reverse escape.
      const int rot_steps = 4;
      const double dir = (w >= 0.0) ? 1.0 : -1.0;
      for (int k = 1; k <= rot_steps; ++k) {
        const double ang = in.yaw + dir * p.min_rotate_rad *
          (static_cast<double>(k) / static_cast<double>(rot_steps));
        if (!evaluatePose(in.map, in.x, in.y, ang, in.lidar_voxel_radius_m, nullptr, nullptr)) {
          return false;
        }
      }
    }

    const double eval_horizon = is_reverse ?
      std::min(3.5, std::max(horizon_s, p.reverse_min_clearance_m / std::max(0.05, std::fabs(v)))) :
      horizon_s;
    const int steps = std::max(1, static_cast<int>(std::round(eval_horizon / p.sim_dt_s)));
    const double dt = eval_horizon / static_cast<double>(steps);
    double x = in.x;
    double y = in.y;
    double psi = in.yaw;
    double min_clr = p.clearance_influence_m;
    double cost_sum = 0.0;
    double mid_x = x, mid_y = y;
    const int mid_step = steps / 2;

    for (int k = 1; k <= steps; ++k) {
      const double dpsi = p.eta_omega * w * dt;
      const double psi_mid = psi + 0.5 * dpsi;
      x += v * std::cos(psi_mid) * dt;
      y += v * std::sin(psi_mid) * dt;
      psi = detail::wrapAngle(psi + dpsi);

      double pose_clr = 0.0;
      double pose_cost = 0.0;
      if (!evaluatePose(in.map, x, y, psi, in.lidar_voxel_radius_m, &pose_clr, &pose_cost)) {
        return false;
      }
      if (pose_clr < min_clr) {min_clr = pose_clr;}
      cost_sum += pose_cost;
      if (k == mid_step) {
        mid_x = x;
        mid_y = y;
      }
    }

    const double mean_cost = cost_sum / static_cast<double>(steps);
    const double end_fwd_clr = is_reverse ? p.clearance_influence_m :
      probeForwardClearanceFast(x, y, psi, 2.5, in.lidar_voxel_radius_m);
    const double v_side_cap = std::clamp(0.45 + 0.8 * min_clr, 0.45, p.v_max);
    const double v_ref = is_reverse ? p.reverse_v_max :
      std::min(referenceSpeed(end_fwd_clr, target.dist_to_goal), v_side_cap);

    double J = 0.0;
    if (is_reverse) {
      // Reverse escape prioritizes maximizing clearance and backing away cleanly.
      const double clr_pen = std::max(0.0, p.clearance_influence_m - min_clr);
      const double du_v = (v - in.prev_cmd_v) / std::max(0.1, p.v_max);
      const double du_w = (w - in.prev_cmd_w) / std::max(0.1, p.w_max);
      const double speed_err = v - p.reverse_v_max;
      J = p.w_clearance * 2.0 * clr_pen +
          p.w_cost * mean_cost +
          p.w_vel * speed_err * speed_err +
          p.w_smooth * (du_v * du_v + du_w * du_w) +
          p.w_reverse;
    } else {
      const double end_dist = std::hypot(target.lookahead_x - x, target.lookahead_y - y);
      const double mid_dist = std::hypot(target.lookahead_x - mid_x, target.lookahead_y - mid_y);
      const double j_path = 0.7 * end_dist + 0.3 * mid_dist;

      const double goal_bearing = std::atan2(target.lookahead_y - y, target.lookahead_x - x);
      const double desired_yaw = (end_dist > 0.35) ? goal_bearing : target.lookahead_yaw;
      const double j_head = std::fabs(detail::wrapAngle(desired_yaw - psi));

      const double clr_gap = std::max(0.0, p.clearance_influence_m - min_clr);
      const double j_clr = clr_gap * clr_gap;

      const double cor_gap = std::max(0.0, 2.5 - end_fwd_clr);
      const double j_cor = cor_gap * cor_gap;

      // Penalize excessive forward speed relative to endogenous v_ref; strongly penalize overspeed.
      const double dv_ref = v - v_ref;
      const double j_vel = (dv_ref > 0.0) ? (3.0 * dv_ref * dv_ref) : (dv_ref * dv_ref);

      const double du_v = (v - in.prev_cmd_v) / std::max(0.1, p.v_max);
      const double du_w = (w - in.prev_cmd_w) / std::max(0.1, p.w_max);
      const double j_smooth = du_v * du_v + du_w * du_w;

      // Encourage pure in-place rotation when heading error is large (ADR-0056);
      // conversely, discourage unnecessary zero-velocity pivoting when forward motion is feasible.
      double rot_bonus = 0.0;
      if (target.need_in_place_turn && std::fabs(v) > 1e-3) {
        rot_bonus = 2.0 * std::fabs(v);
      } else if (!target.need_in_place_turn && pure_rot) {
        rot_bonus = 1.8;
      }

      J = p.w_path * j_path +
          p.w_heading * j_head +
          p.w_clearance * j_clr +
          p.w_corridor * j_cor +
          p.w_vel * j_vel +
          p.w_smooth * j_smooth +
          p.w_cost * mean_cost +
          rot_bonus;
    }

    *out_cost = J;
    *out_min_clr = min_clr;
    *out_v_ref = v_ref;
    return true;
  }

  CandidateResult evaluateForwardCandidates(
    const LocalDwaInput & in, const PathTrackTarget & target,
    double current_fwd_clr_m) const
  {
    const LocalDwaParams & p = params_;
    CandidateResult best;

    const double v_lo_raw = std::clamp(in.cur_v - p.a_dec_max * p.window_dt_s, p.v_min, p.v_max);
    const double v_lo = std::max(v_lo_raw, 0.12);
    const double v_hi = std::max(
      v_lo, std::clamp(in.cur_v + p.a_acc_max * p.window_dt_s, p.v_min, p.v_max));
    const double w_lo = std::clamp(in.cur_w - p.w_acc_max * p.window_dt_s, -p.w_max, p.w_max);
    const double w_hi = std::clamp(in.cur_w + p.w_acc_max * p.window_dt_s, -p.w_max, p.w_max);
    const double guard = collisionStopDistance(p.d_emergency, p.d_collision,
        p.dynamic_stop_distance ? p.d_stop_margin : 0.0, brakingDistance(v_hi)) +
      std::max(0.0, p.d_emergency_guard_m - p.d_emergency);
    const bool clear_forward = current_fwd_clr_m >= guard;
    const auto rotate_rank = [&](double w, double cost) {
        return std::make_tuple(in.prev_cmd_v == 0.0 && in.prev_cmd_w * w > 0.0,
          std::fabs(w), -cost);
      };

    auto tryPair = [&](double v, double w) {
        if (std::fabs(v) <= 1e-6 && std::fabs(w) <= 1e-6) {return;}
        ++best.evaluated;
        double cost = 0.0, clr = 0.0, vref = 0.0;
        if (scoreCandidate(in, target, v, w, p.horizon_s, false, &cost, &clr, &vref)) {
          ++best.feasible;
          const bool preferred = clear_forward ? cost < best.cost :
            rotate_rank(w, cost) > rotate_rank(best.w, best.cost);
          if (!best.found || preferred) {
            best.found = true;
            best.v = v;
            best.w = w;
            best.cost = cost;
            best.min_clearance = clr;
            best.v_ref = vref;
          }
        }
      };

    // Turn before entering the collision tier. A stable turn direction lets the
    // corridor clear even when the path heading still points into the obstacle.
    if (clear_forward) {
      for (int iv = 0; iv < p.v_samples; ++iv) {
        const double fv = (p.v_samples > 1) ?
          static_cast<double>(iv) / static_cast<double>(p.v_samples - 1) : 0.0;
        const double v = v_lo + fv * (v_hi - v_lo);
        for (int iw = 0; iw < p.w_samples; ++iw) {
          const double fw = (p.w_samples > 1) ?
            static_cast<double>(iw) / static_cast<double>(p.w_samples - 1) : 0.5;
          const double w = w_lo + fw * (w_hi - w_lo);
          tryPair(v, w);
        }
        if (w_lo < 0.0 && w_hi > 0.0) {
          tryPair(v, 0.0);
        }
      }
    }

    // Pure in-place rotation primitives also provide an exit from the collision guard.
    if (std::fabs(in.cur_v) <= p.rotate_in_place_v_thresh ||
      target.need_in_place_turn ||
      !clear_forward)
    {
      constexpr std::array<double, 6> kRotFracs{-1.0, -0.6, -0.35, 0.35, 0.6, 1.0};
      for (double frac : kRotFracs) {
        const double w = std::clamp(frac * p.w_max, w_lo, w_hi);
        if (std::fabs(w) >= 0.30) {
          tryPair(0.0, w);
        }
      }
    }
    return best;
  }

  CandidateResult evaluateReverseCandidates(
    const LocalDwaInput & in, const PathTrackTarget & target) const
  {
    const LocalDwaParams & p = params_;
    CandidateResult best;
    const double v_mid = 0.5 * (p.reverse_v_min + p.reverse_v_max);
    const std::array<double, 3> rev_vs{p.reverse_v_min, v_mid, p.reverse_v_max};
    const std::array<double, 3> rev_ws{-p.reverse_w_max, 0.0, p.reverse_w_max};

    for (double v : rev_vs) {
      for (double w : rev_ws) {
        ++best.evaluated;
        double cost = 0.0, clr = 0.0, vref = 0.0;
        if (scoreCandidate(in, target, v, w, p.reverse_horizon_s, true, &cost, &clr, &vref)) {
          ++best.feasible;
          if (!best.found || cost < best.cost) {
            best.found = true;
            best.v = v;
            best.w = w;
            best.cost = cost;
            best.min_clearance = clr;
            best.v_ref = vref;
          }
        }
      }
    }
    return best;
  }

  LocalDwaParams params_;
  std::string params_error_;
  detail::LocalObstacleWorkspace ws_;

  // Reverse escape state (simulation-clock based).
  bool reverse_active_{false};
  double reverse_start_s_{0.0};
  double reverse_start_x_{0.0};
  double reverse_start_y_{0.0};
  double reverse_start_fwd_clr_{0.0};
  double reverse_cooldown_until_s_{-1e9};
};

}  // namespace agc_ground

#endif  // AGC_GROUND__LOCAL_DWA_SE2_HPP_
