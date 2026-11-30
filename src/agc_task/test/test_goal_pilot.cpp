// goal_pilot 纯 C++ 单元测试（领航点短期预测、换代门槛与有期限保持策略）。

#include <gtest/gtest.h>

#include "agc_task/goal_pilot.hpp"

using agc_task::GoalPilot;
using agc_task::GoalPilotConfig;
using agc_task::GoalReason;
using agc_task::GoalTargetObservation;

TEST(GoalPilot, FixedGoalAlwaysValid)
{
  GoalPilotConfig cfg;
  cfg.goal_follow_target = false;
  cfg.goal_x = 7.5;
  cfg.goal_y = -2.0;
  GoalPilot pilot(cfg);

  GoalTargetObservation obs;
  obs.now_s = 12.0;
  const auto d = pilot.evaluate(obs);
  EXPECT_TRUE(d.valid);
  EXPECT_DOUBLE_EQ(d.x, 7.5);
  EXPECT_DOUBLE_EQ(d.y, -2.0);
  EXPECT_EQ(d.reason, GoalReason::FixedGoal);
}

TEST(GoalPilot, FollowPredictsAndStepsRevOnlyPastThreshold)
{
  GoalPilotConfig cfg;
  cfg.goal_follow_target = true;
  cfg.goal_predict_horizon_s = 1.5;
  cfg.goal_predict_max_speed_mps = 2.0;
  cfg.goal_pilot_step_m = 1.0;
  cfg.goal_hold_valid_s = 1.0;
  GoalPilot pilot(cfg);

  GoalTargetObservation obs;
  obs.now_s = 10.0;
  obs.target_fresh = true;
  obs.target_age_s = 0.05;
  obs.target_id = "target_uav";
  obs.target_x = 10.0;
  obs.target_y = 2.0;
  obs.target_vx = 1.0;
  obs.target_vy = 0.0;
  obs.target_stamp_s = 9.95;

  // 即使未提前调 update_pilot，evaluate 也会初始化领航点而非发布 (0, 0)
  auto d = pilot.evaluate(obs);
  EXPECT_TRUE(d.valid);
  EXPECT_EQ(d.reason, GoalReason::TargetFresh);
  EXPECT_EQ(d.rev, 1);
  EXPECT_NEAR(d.x, 11.5, 1e-6);
  EXPECT_NEAR(d.y, 2.0, 1e-6);

  // 小幅位移 (< 1.0 m) 不递增 rev
  obs.target_x = 10.4;
  pilot.update_pilot(obs);
  EXPECT_EQ(pilot.rev(), 1);

  // 超过步长门槛 (>= 1.0 m) 递增 rev
  obs.target_x = 11.2;
  pilot.update_pilot(obs);
  EXPECT_EQ(pilot.rev(), 2);
  EXPECT_NEAR(pilot.pilot_x(), 12.7, 1e-6);

  // 速度突变超上限 → 不外推，退回当前位置
  obs.target_x = 20.0;
  obs.target_vx = 5.0;
  pilot.update_pilot(obs);
  EXPECT_EQ(pilot.rev(), 3);
  EXPECT_NEAR(pilot.pilot_x(), 20.0, 1e-6);
}

TEST(GoalPilot, BoundedHoldLastValidThenExpire)
{
  GoalPilotConfig cfg;
  cfg.goal_follow_target = true;
  cfg.goal_hold_valid_s = 1.0;
  GoalPilot pilot(cfg);

  // 从未有效 → TARGET_LOST
  GoalTargetObservation obs;
  obs.now_s = 5.0;
  obs.target_fresh = false;
  auto d0 = pilot.evaluate(obs);
  EXPECT_FALSE(d0.valid);
  EXPECT_EQ(d0.reason, GoalReason::TargetLost);

  // 收到有效目标
  obs.now_s = 10.0;
  obs.target_fresh = true;
  obs.target_age_s = 0.1;
  obs.target_id = "target_uav";
  obs.target_x = 5.0;
  obs.target_y = 3.0;
  obs.target_stamp_s = 9.9;
  auto d1 = pilot.evaluate(obs);
  EXPECT_TRUE(d1.valid);
  EXPECT_EQ(d1.reason, GoalReason::TargetFresh);

  // 窗内失联 → HOLD_LAST_VALID（保持原源时刻与领航点）
  obs.now_s = 10.6;
  obs.target_fresh = false;
  auto d2 = pilot.evaluate(obs);
  EXPECT_TRUE(d2.valid);
  EXPECT_EQ(d2.reason, GoalReason::HoldLastValid);
  EXPECT_DOUBLE_EQ(d2.src_stamp_s, 9.9);
  EXPECT_NEAR(d2.age_s, 0.7, 1e-6);

  // 超窗 → EXPIRED
  obs.now_s = 11.2;
  auto d3 = pilot.evaluate(obs);
  EXPECT_FALSE(d3.valid);
  EXPECT_EQ(d3.reason, GoalReason::Expired);

  // 新 episode 清空状态 → 回到 TARGET_LOST
  pilot.reset_episode();
  auto d4 = pilot.evaluate(obs);
  EXPECT_FALSE(d4.valid);
  EXPECT_EQ(d4.reason, GoalReason::TargetLost);
  EXPECT_EQ(d4.rev, 0);
}
