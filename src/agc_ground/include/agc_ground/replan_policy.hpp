// replan_policy —— 地面规划器的重规划触发、预算分配、锚点提前量与失败分类纯核（零 ROS 依赖）。
// 见 ADR-0013、ADR-0048、ADR-0054、ADR-0057。

#ifndef AGC_GROUND__REPLAN_POLICY_HPP_
#define AGC_GROUND__REPLAN_POLICY_HPP_

#include <algorithm>
#include <cmath>
#include <string>

#include "agc_ground/footprint_checker.hpp"
#include "agc_ground/occupancy_grid_view.hpp"
#include "agc_ground/planner_types.hpp"

namespace agc_ground
{
namespace planner
{

struct ReplanPolicyConfig
{
  double replan_guard_s{0.2};
  double replan_period_s{4.0};
  double replan_retry_period_s{0.4};
  double replan_displacement_m{1.0};
  double max_path_age_s{9.0};
  int signature_free_delta_cells{200};
  int signature_blocked_delta_cells{0};

  double plan_budget_optimization_s{0.35};
  double plan_budget_commit_s{0.25};
  int map_growth_free_delta_cells{200};
  double map_growth_search_budget_s{1.0};

  bool replan_anchor_adaptive{true};
  double replan_anchor_commit_window_s{0.50};
  double replan_anchor_ahead_m{2.0};
  double replan_anchor_react_s{0.2341};
  double replan_anchor_brake_accel{1.0};
  double replan_anchor_margin_m{0.20};
  double replan_anchor_min_m{1.0};
  double replan_anchor_max_m{8.0};

  double rate_hz{5.0};
  double footprint_margin{0.10};
};

struct ReplanTriggerInput
{
  double now_s{0.0};
  bool force_replan{false};
  bool replan_requested{false};
  bool last_attempt_ok{false};
  bool last_attempt_retryable{false};
  bool have_plan{false};
  double last_attempt_s{0.0};
  double last_commit_s{0.0};
  double goal_x{0.0};
  double goal_y{0.0};
  double planned_goal_x{0.0};
  double planned_goal_y{0.0};
  MapSignature planned_signature{};
};

struct ReplanDecision
{
  bool should_replan{false};
  std::string reason;
  bool consume_force_replan{false};
  bool consume_replan_request{false};
};

// 重规划触发判据，严格保持固定优先级：
// 首次强制 → 限流 → 恢复请求 → 失败重试（等待类快拍 / 真失败慢拍） → 目标位移 → 地图变化 → 超龄 → 周期。
template<typename ComputeSigFn>
inline ReplanDecision evaluateReplanTrigger(
  const ReplanTriggerInput & in,
  const ReplanPolicyConfig & cfg,
  ComputeSigFn && compute_signature)
{
  ReplanDecision d;
  if (in.force_replan) {
    d.should_replan = true;
    d.reason = "first_goal";
    d.consume_force_replan = true;
    return d;
  }
  if (in.now_s - in.last_attempt_s < cfg.replan_guard_s) {
    return d;
  }
  if (in.replan_requested) {
    d.should_replan = true;
    d.reason = "recovery_requested";
    d.consume_replan_request = true;
    return d;
  }
  if (!in.last_attempt_ok || !in.have_plan) {
    const double period = in.last_attempt_retryable ?
      cfg.replan_retry_period_s : cfg.replan_period_s;
    d.reason = "retry";
    d.should_replan = (in.now_s - in.last_attempt_s >= period);
    return d;
  }
  const double age = in.now_s - in.last_commit_s;
  const double goal_delta = std::hypot(
    in.goal_x - in.planned_goal_x, in.goal_y - in.planned_goal_y);
  if (goal_delta > cfg.replan_displacement_m) {
    d.should_replan = true;
    d.reason = "goal_moved";
    return d;
  }
  const MapSignature sig = compute_signature();
  if (signatureChanged(
      in.planned_signature, sig, cfg.signature_free_delta_cells,
      cfg.signature_blocked_delta_cells))
  {
    d.should_replan = true;
    d.reason = (sig.blocked_hash != in.planned_signature.blocked_hash) ?
      "map_blocked_changed" : "map_explored";
    return d;
  }
  if (age > cfg.max_path_age_s) {
    d.should_replan = true;
    d.reason = "path_age";
    return d;
  }
  if (age >= cfg.replan_period_s) {
    d.should_replan = true;
    d.reason = "periodic";
    return d;
  }
  return d;
}

// 延后提交允许的位姿漂移：车按本拍车速正常前进的位移 + 车体外扩裕量（ADR-0057）。
inline double commitPoseTolerance(
  double car_speed, double elapsed_s, double rate_hz, double footprint_margin)
{
  const double tick = 1.0 / std::max(rate_hz, 1e-3);
  return footprint_margin +
         std::max(0.0, car_speed) * std::max(0.0, elapsed_s + tick);
}

// 自适应锚点提前量：等待提交期间车体不得越过未提交的锚点。
inline double adaptiveAnchorAhead(double car_speed, const ReplanPolicyConfig & cfg)
{
  if (!cfg.replan_anchor_adaptive) {return cfg.replan_anchor_ahead_m;}
  const double v = std::max(0.0, car_speed);
  const double a = std::max(cfg.replan_anchor_brake_accel, 1e-3);
  const double l = v * (cfg.replan_anchor_react_s + cfg.replan_anchor_commit_window_s) +
    v * v / (2.0 * a) + cfg.replan_anchor_margin_m;
  return std::clamp(l, cfg.replan_anchor_min_m, cfg.replan_anchor_max_m);
}

inline bool anchorCommitExpired(
  double ros_elapsed_s, double wall_elapsed_s, bool wall_budget, const ReplanPolicyConfig & cfg)
{
  const double window = cfg.replan_anchor_commit_window_s;
  return ros_elapsed_s < 0.0 || ros_elapsed_s >= window ||
         (wall_budget && wall_elapsed_s >= window);
}

// 锚点失败后的迟滞：只在几何前提变化时才解除挂起。
inline bool shouldReleaseAnchorSuspend(const std::string & replan_reason)
{
  return replan_reason == "first_goal" ||
         replan_reason == "goal_moved" ||
         replan_reason == "map_blocked_changed" ||
         replan_reason == "path_age" ||
         replan_reason == "recovery_requested";
}

struct BudgetAllocation
{
  double search_budget_s{0.0};
  double optimization_budget_s{0.0};
  bool map_growing{false};
};

// 端到端硬预算拆分：地图快速铺开时压缩搜索预算，并确保不挤占优化与提交复核余量。
inline BudgetAllocation allocatePlanBudget(
  double remaining_s,
  double base_search_budget_s,
  double base_optimization_budget_s,
  int map_growth_free_delta,
  const ReplanPolicyConfig & cfg)
{
  BudgetAllocation out;
  out.map_growing = map_growth_free_delta >= cfg.map_growth_free_delta_cells;
  const double search_cap = out.map_growing ?
    std::min(base_search_budget_s, cfg.map_growth_search_budget_s) :
    base_search_budget_s;
  out.search_budget_s = std::max(
    0.0,
    std::min(search_cap, remaining_s - cfg.plan_budget_optimization_s - cfg.plan_budget_commit_s));
  out.optimization_budget_s = std::max(
    0.0, std::min(base_optimization_budget_s, cfg.plan_budget_optimization_s));
  return out;
}

// A configuration-derived proxy, not a throughput benchmark. With the defaults, the
// map-growth share is 1/3 of 60000 expansions (20000); an explicit cap may only reduce it
// below the overall limit. The caller validates positive limits and finite positive seconds.
inline int mapGrowthExpansionLimit(
  int max_expanded_nodes, int configured_limit, double growth_budget_s, double search_budget_s)
{
  if (configured_limit > 0) {return std::min(configured_limit, max_expanded_nodes);}
  const double share = std::min(1.0, growth_budget_s / search_budget_s);
  return std::max(1, static_cast<int>(std::floor(max_expanded_nodes * share)));
}

inline bool startPosePassable(
  const GridView & grid, const Pose2D & pose,
  double half_length, double half_width, double footprint_margin)
{
  const auto center = classifyPlanningCell(cellValueAtWorld(grid, pose.x, pose.y));
  return center == CellBand::kFree &&
         !footprintCollides(grid, pose, half_length, half_width, footprint_margin);
}

inline bool startPoseBlockedByKnownRisk(
  const GridView & grid, const Pose2D & pose,
  double half_length, double half_width, double footprint_margin)
{
  const auto center = classifyPlanningCell(cellValueAtWorld(grid, pose.x, pose.y));
  return (center != CellBand::kFree && center != CellBand::kUnknown) ||
         footprintHits(
    grid, pose, half_length, half_width, footprint_margin, [](CellBand band) {
      return band == CellBand::kInscribed || band == CellBand::kLethal;
    });
}

// 等待类失败分类（ADR-0057(b)）：仅输入缺口可快速重试，真阻挡 / 搜索穷尽走慢拍并计连续失败。
inline bool isRetryablePlanFailure(
  const PathResult & result,
  const GridView & raw_grid,
  const Pose2D & car_pose,
  double half_length,
  double half_width,
  double footprint_margin,
  double goal_x,
  double goal_y)
{
  if (result.success) {return false;}
  if (result.failure == PlanFailure::kStartEvidenceMissing) {
    return true;
  }
  if (result.failure == PlanFailure::kStartNotFree ||
    result.failure == PlanFailure::kStartCollision)
  {
    return gridGeometryOk(raw_grid) &&
           !startPoseBlockedByKnownRisk(
      raw_grid, car_pose, half_length, half_width, footprint_margin);
  }
  if (result.detail.rfind("pose moved off the planned path", 0) == 0) {
    return true;
  }
  if (result.failure == PlanFailure::kGoalNotFree) {
    return gridGeometryOk(raw_grid) &&
           classifyPlanningCell(cellValueAtWorld(raw_grid, goal_x, goal_y)) == CellBand::kUnknown;
  }
  return false;
}

}  // namespace planner
}  // namespace agc_ground

#endif  // AGC_GROUND__REPLAN_POLICY_HPP_
