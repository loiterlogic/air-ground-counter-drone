// 地面规划器重规划策略、预算拆分、锚点提前量与失败分类纯核单测（零 ROS 依赖）。

#include <gtest/gtest.h>

#include <cstdint>
#include <vector>

#include "agc_ground/replan_policy.hpp"

namespace
{

using agc_ground::planner::GridView;
using agc_ground::planner::MapSignature;
using agc_ground::planner::PathResult;
using agc_ground::planner::PlanFailure;
using agc_ground::planner::Pose2D;
using agc_ground::planner::ReplanPolicyConfig;
using agc_ground::planner::ReplanTriggerInput;

GridView makeGrid(int w, int h, double res, const std::vector<int8_t> & cells)
{
  GridView g;
  g.width = w;
  g.height = h;
  g.resolution = res;
  g.origin_x = 0.0;
  g.origin_y = 0.0;
  g.cells = cells.data();
  g.frame = "agc_world";
  return g;
}

}  // namespace

TEST(ReplanPolicy, PriorityOrderMatchesContract)
{
  ReplanPolicyConfig cfg;
  std::vector<int8_t> cells(25 * 25, 0);
  const MapSignature base_sig = agc_ground::planner::computeMapSignature(makeGrid(25, 25, 0.5, cells));
  bool sig_called = false;
  auto unchanged_sig = [&]() {
      sig_called = true;
      return base_sig;
    };

  // 1. force_replan 优先级最高，不受 guard 限制
  ReplanTriggerInput in;
  in.now_s = 10.05;
  in.last_attempt_s = 10.0;
  in.force_replan = true;
  auto d = agc_ground::planner::evaluateReplanTrigger(in, cfg, unchanged_sig);
  EXPECT_TRUE(d.should_replan);
  EXPECT_EQ(d.reason, "first_goal");
  EXPECT_TRUE(d.consume_force_replan);
  EXPECT_FALSE(sig_called);

  // 2. guard 限流期间不触发（含 recovery_requested）
  in.force_replan = false;
  in.replan_requested = true;
  d = agc_ground::planner::evaluateReplanTrigger(in, cfg, unchanged_sig);
  EXPECT_FALSE(d.should_replan);
  EXPECT_FALSE(d.consume_replan_request);

  // 3. 过 guard 后 recovery_requested 立刻触发
  in.now_s = 10.3;
  d = agc_ground::planner::evaluateReplanTrigger(in, cfg, unchanged_sig);
  EXPECT_TRUE(d.should_replan);
  EXPECT_EQ(d.reason, "recovery_requested");
  EXPECT_TRUE(d.consume_replan_request);

  // 4. 失败重试分快慢拍（等待类 0.4 s vs 真失败 4.0 s）
  in.replan_requested = false;
  in.last_attempt_ok = false;
  in.last_attempt_retryable = true;
  in.now_s = 10.35;
  d = agc_ground::planner::evaluateReplanTrigger(in, cfg, unchanged_sig);
  EXPECT_FALSE(d.should_replan);
  in.now_s = 10.45;
  d = agc_ground::planner::evaluateReplanTrigger(in, cfg, unchanged_sig);
  EXPECT_TRUE(d.should_replan);
  EXPECT_EQ(d.reason, "retry");

  in.last_attempt_retryable = false;
  in.now_s = 12.0;
  d = agc_ground::planner::evaluateReplanTrigger(in, cfg, unchanged_sig);
  EXPECT_FALSE(d.should_replan);
  in.now_s = 14.0;
  d = agc_ground::planner::evaluateReplanTrigger(in, cfg, unchanged_sig);
  EXPECT_TRUE(d.should_replan);
  EXPECT_EQ(d.reason, "retry");
}

TEST(ReplanPolicy, GoalMapAgeAndPeriodicTriggers)
{
  ReplanPolicyConfig cfg;
  std::vector<int8_t> cells(25 * 25, -1);
  for (int i = 0; i < 100; ++i) {cells[static_cast<size_t>(i)] = 0;}
  const MapSignature base_sig = agc_ground::planner::computeMapSignature(makeGrid(25, 25, 0.5, cells));

  std::vector<int8_t> blocked_cells = cells;
  blocked_cells[10] = 100;  // 原已知自由格新增阻挡
  const MapSignature blocked_sig =
    agc_ground::planner::computeMapSignature(makeGrid(25, 25, 0.5, blocked_cells));

  std::vector<int8_t> explored_cells = cells;
  for (int i = 100; i < 350; ++i) {explored_cells[static_cast<size_t>(i)] = 0;}
  const MapSignature explored_sig =
    agc_ground::planner::computeMapSignature(makeGrid(25, 25, 0.5, explored_cells));

  ReplanTriggerInput in;
  in.last_attempt_ok = true;
  in.have_plan = true;
  in.last_attempt_s = 10.0;
  in.last_commit_s = 10.0;
  in.now_s = 11.0;
  in.planned_signature = base_sig;

  // 目标位移超阈值优先于地图签名计算
  in.goal_x = 1.5;
  bool sig_called = false;
  auto d = agc_ground::planner::evaluateReplanTrigger(
    in, cfg, [&]() {sig_called = true; return in.planned_signature;});
  EXPECT_TRUE(d.should_replan);
  EXPECT_EQ(d.reason, "goal_moved");
  EXPECT_FALSE(sig_called);

  // 地图阻挡集变化 → map_blocked_changed
  in.goal_x = 0.0;
  d = agc_ground::planner::evaluateReplanTrigger(
    in, cfg, [&]() {return blocked_sig;});
  EXPECT_TRUE(d.should_replan);
  EXPECT_EQ(d.reason, "map_blocked_changed");

  // 阻挡集不变但自由格增加 ≥200 → map_explored
  d = agc_ground::planner::evaluateReplanTrigger(
    in, cfg, [&]() {return explored_sig;});
  EXPECT_TRUE(d.should_replan);
  EXPECT_EQ(d.reason, "map_explored");

  // 路径超龄（> max_path_age_s）优先于周期
  in.now_s = 20.0;
  d = agc_ground::planner::evaluateReplanTrigger(
    in, cfg, [&]() {return in.planned_signature;});
  EXPECT_TRUE(d.should_replan);
  EXPECT_EQ(d.reason, "path_age");

  // 普通周期触发（>= replan_period_s）
  in.now_s = 14.0;
  d = agc_ground::planner::evaluateReplanTrigger(
    in, cfg, [&]() {return in.planned_signature;});
  EXPECT_TRUE(d.should_replan);
  EXPECT_EQ(d.reason, "periodic");
}

TEST(ReplanPolicy, BudgetAllocationAndAnchorHelpers)
{
  ReplanPolicyConfig cfg;
  const auto normal = agc_ground::planner::allocatePlanBudget(3.6, 3.0, 0.35, 50, cfg);
  EXPECT_FALSE(normal.map_growing);
  EXPECT_NEAR(normal.search_budget_s, 3.0, 1e-9);
  EXPECT_NEAR(normal.optimization_budget_s, 0.35, 1e-9);

  // 地图快速铺开时搜索压缩至 map_growth_search_budget_s
  const auto growing = agc_ground::planner::allocatePlanBudget(3.6, 3.0, 0.35, 250, cfg);
  EXPECT_TRUE(growing.map_growing);
  EXPECT_NEAR(growing.search_budget_s, 1.0, 1e-9);

  // 剩余时间不足时不产生负预算，并保留优化+提交余量
  const auto tight = agc_ground::planner::allocatePlanBudget(0.4, 3.0, 0.35, 0, cfg);
  EXPECT_DOUBLE_EQ(tight.search_budget_s, 0.0);

  // 锚点提前量随速度夹紧在 [min, max]
  EXPECT_DOUBLE_EQ(agc_ground::planner::adaptiveAnchorAhead(0.0, cfg), cfg.replan_anchor_min_m);
  EXPECT_DOUBLE_EQ(agc_ground::planner::adaptiveAnchorAhead(10.0, cfg), cfg.replan_anchor_max_m);
  EXPECT_NEAR(agc_ground::planner::adaptiveAnchorAhead(1.5, cfg), 2.42615, 1e-9);
  EXPECT_FALSE(agc_ground::planner::anchorCommitExpired(0.45, 0.49, true, cfg));
  EXPECT_TRUE(agc_ground::planner::anchorCommitExpired(0.45, 0.5, true, cfg));
  EXPECT_FALSE(agc_ground::planner::anchorCommitExpired(0.45, 2.0, false, cfg));
  EXPECT_TRUE(agc_ground::planner::anchorCommitExpired(0.5, 0.05, true, cfg));
  EXPECT_TRUE(agc_ground::planner::anchorCommitExpired(0.5, 0.05, false, cfg));
  EXPECT_TRUE(agc_ground::planner::anchorCommitExpired(-0.01, 0.05, false, cfg));
  const double mid = agc_ground::planner::adaptiveAnchorAhead(1.0, cfg);
  EXPECT_GT(mid, cfg.replan_anchor_min_m);
  EXPECT_LT(mid, cfg.replan_anchor_max_m);

  // 延后提交位姿漂移容差按速度与耗时放宽
  EXPECT_NEAR(agc_ground::planner::commitPoseTolerance(1.5, 0.3, 5.0, 0.1), 0.1 + 1.5 * 0.5, 1e-9);

  // 锚点挂起解除判据
  EXPECT_TRUE(agc_ground::planner::shouldReleaseAnchorSuspend("goal_moved"));
  EXPECT_TRUE(agc_ground::planner::shouldReleaseAnchorSuspend("map_blocked_changed"));
  EXPECT_FALSE(agc_ground::planner::shouldReleaseAnchorSuspend("periodic"));
  EXPECT_FALSE(agc_ground::planner::shouldReleaseAnchorSuspend("retry"));
}

TEST(ReplanPolicy, MapGrowthExpansionLimitIsConfigDerivedAndBounded)
{
  using agc_ground::planner::mapGrowthExpansionLimit;
  EXPECT_EQ(mapGrowthExpansionLimit(60000, 0, 1.0, 3.0), 20000);
  EXPECT_EQ(mapGrowthExpansionLimit(40001, 0, 1.0, 3.0), 13333);
  EXPECT_EQ(mapGrowthExpansionLimit(8, 0, 0.01, 3.0), 1);
  EXPECT_EQ(mapGrowthExpansionLimit(8, 0, 4.0, 3.0), 8);
  EXPECT_EQ(mapGrowthExpansionLimit(8, 2, 1.0, 3.0), 2);
  EXPECT_EQ(mapGrowthExpansionLimit(8, 10, 1.0, 3.0), 8);
}

TEST(ReplanPolicy, ClassifiesRetryableVsTrueFailures)
{
  std::vector<int8_t> cells(20 * 20, 0);
  const GridView g = makeGrid(20, 20, 0.5, cells);
  const Pose2D car{2.5, 2.5, 0.0};

  // kStartEvidenceMissing 恒为等待类
  PathResult r;
  r.success = false;
  r.failure = PlanFailure::kStartEvidenceMissing;
  EXPECT_TRUE(agc_ground::planner::isRetryablePlanFailure(r, g, car, 0.4, 0.3, 0.1, 7.0, 7.0));

  // kStartNotFree 且原图起点为 unknown → 可重试
  cells[5 * 20 + 5] = -1;
  r.failure = PlanFailure::kStartNotFree;
  EXPECT_TRUE(agc_ground::planner::isRetryablePlanFailure(r, g, car, 0.4, 0.3, 0.1, 7.0, 7.0));

  // 原图起点为 lethal(100) → 真阻挡，不可快拍重试
  cells[5 * 20 + 5] = 100;
  EXPECT_FALSE(agc_ground::planner::isRetryablePlanFailure(r, g, car, 0.4, 0.3, 0.1, 7.0, 7.0));

  // 延后提交位姿偏移导致验证失败 → 起点已过期，应立刻重试
  cells[5 * 20 + 5] = 0;
  r.failure = PlanFailure::kValidationFailed;
  r.detail = "pose moved off the planned path (lateral)";
  EXPECT_TRUE(agc_ground::planner::isRetryablePlanFailure(r, g, car, 0.4, 0.3, 0.1, 7.0, 7.0));

  // kGoalNotFree 且目标格为 unknown → 可重试；目标格为 lethal → 不可快拍重试
  r.detail.clear();
  r.failure = PlanFailure::kGoalNotFree;
  cells[14 * 20 + 14] = -1;
  EXPECT_TRUE(agc_ground::planner::isRetryablePlanFailure(r, g, car, 0.4, 0.3, 0.1, 7.25, 7.25));
  cells[14 * 20 + 14] = 100;
  EXPECT_FALSE(agc_ground::planner::isRetryablePlanFailure(r, g, car, 0.4, 0.3, 0.1, 7.25, 7.25));
}

TEST(ReplanPolicy, RecoveryRequestedReleasesAnchorSuspend)
{
  EXPECT_TRUE(agc_ground::planner::shouldReleaseAnchorSuspend("recovery_requested"));
}
