// 卡死判据单测（共享口径，ADR-0054）：纯逻辑，不启 ROS、不启仿真。
// 覆盖：进展/低速/静止噪声、状态转换与事件计数、暂停不推进、换向失配、安全层归因。

#include <gtest/gtest.h>

#include <cmath>
#include <string>

#include "agc_ground/progress_monitor.hpp"

namespace progress = agc_ground::progress;

namespace
{
progress::Sample sample(
  double t, double x = 0.0, double y = 0.0, double yaw = 0.0,
  double v = 0.5, double w = 0.0, bool safety_off = false)
{
  progress::Sample s;
  s.now_s = t;
  s.x = x;
  s.y = y;
  s.yaw = yaw;
  s.cmd_v = v;
  s.cmd_w = w;
  s.safety_non_driving = safety_off;
  return s;
}

void feed(progress::Monitor & m, int n, double dt, double vx = 0.0, double dyaw = 0.0)
{
  double x = 0.0, yaw = 0.0;
  for (int i = 0; i < n; ++i) {
    double t = i * dt;
    m.step(sample(t, x, 0.0, yaw));
    x += vx * dt;
    yaw += dyaw;
  }
}
}  // namespace

TEST(ProgressMonitor, ProgressingKeepsNormal)
{
  progress::Monitor m;
  double x = 0.0;
  for (int i = 0; i < 40; ++i) {
    m.step(sample(i * 0.2, x));
    x += 0.2;
  }
  EXPECT_EQ(m.decision().state, "NORMAL");
  EXPECT_EQ(m.decision().classification, progress::kIdle);
  EXPECT_EQ(m.decision().events, 0);
}

TEST(ProgressMonitor, LowSpeedStillCountsAsProgress)
{
  // 0.03 m/s、窗口 4 s ⇒ 0.12 m > 0.10 m：慢但在动，不得判卡死。
  progress::Monitor m;
  feed(m, 60, 0.2, 0.03);
  EXPECT_EQ(m.decision().state, "NORMAL");
  EXPECT_EQ(m.decision().events, 0);
}

TEST(ProgressMonitor, StationaryNoiseIsNotProgress)
{
  progress::Params p;
  p.window_s = 1.0;
  progress::Monitor m(p);
  for (int i = 0; i < 30; ++i) {
    m.step(sample(i * 0.2, (i % 2 == 0) ? 0.01 : -0.01));
  }
  EXPECT_EQ(m.decision().state, "SUSPECTED");
  EXPECT_EQ(m.decision().classification, progress::kNoProgress);
  EXPECT_EQ(m.decision().events, 1);          // 同一次停留只记一个事件
}

TEST(ProgressMonitor, StallEventIsCountedOnceAndStalledGrows)
{
  progress::Params p;
  p.window_s = 1.0;
  progress::Monitor m(p);
  for (int i = 0; i < 10; ++i) {
    m.step(sample(i * 0.2));
  }
  EXPECT_EQ(m.decision().events, 1);
  const double stalled = m.decision().stalled_s;
  for (int i = 10; i < 20; ++i) {
    m.step(sample(i * 0.2));
  }
  EXPECT_EQ(m.decision().events, 1);
  EXPECT_GT(m.decision().stalled_s, stalled);
}

TEST(ProgressMonitor, PauseDoesNotAdvanceWindow)
{
  progress::Monitor m;
  for (int i = 0; i < 10; ++i) {
    m.step(sample(0.0));                     // 时钟冻结（仿真暂停）
  }
  EXPECT_EQ(m.decision().state, "NORMAL");
  EXPECT_EQ(m.decision().events, 0);
}

TEST(ProgressMonitor, ClockJumpBackResetsWindow)
{
  progress::Params p;
  p.window_s = 1.0;
  progress::Monitor m(p);
  for (int i = 0; i < 8; ++i) {
    m.step(sample(i * 0.2));
  }
  ASSERT_EQ(m.decision().state, "SUSPECTED");
  m.step(sample(0.1));                       // 回拨 → 旧窗口作废
  EXPECT_EQ(m.decision().events, 0);
}

TEST(ProgressMonitor, YawOscillationIsTrackingMismatch)
{
  progress::Params p;
  p.window_s = 1.0;
  progress::Monitor m(p);
  bool mismatch_seen = false;
  for (int i = 0; i < 40; ++i) {
    const double yaw = (i % 2 == 0) ? 0.6 : -0.6;
    m.step(sample(i * 0.2, 0.0, 0.0, yaw, 0.5, 0.3));
    mismatch_seen = mismatch_seen || m.decision().classification == progress::kTrackingMismatch;
  }
  EXPECT_TRUE(mismatch_seen);
  EXPECT_EQ(m.decision().state, "SUSPECTED");
}

TEST(ProgressMonitor, SafetyNonDrivingIsClassifiedSeparately)
{
  progress::Params p;
  p.window_s = 1.0;
  progress::Monitor m(p);
  for (int i = 0; i < 10; ++i) {
    m.step(sample(i * 0.2, 0.0, 0.0, 0.0, 0.8, 0.0, true));
  }
  EXPECT_EQ(m.decision().classification, progress::kSafetyStop);
}

TEST(ProgressMonitor, ZeroCommandIsNotStuck)
{
  progress::Monitor m;
  for (int i = 0; i < 30; ++i) {
    m.step(sample(i * 0.2, 0.0, 0.0, 0.0, 0.0, 0.0));
  }
  EXPECT_EQ(m.decision().state, "NORMAL");
  EXPECT_EQ(m.decision().events, 0);
}

TEST(ProgressMonitor, ResetClearsEvents)
{
  progress::Params p;
  p.window_s = 0.5;
  progress::Monitor m(p);
  for (int i = 0; i < 10; ++i) {
    m.step(sample(i * 0.2));
  }
  ASSERT_EQ(m.decision().events, 1);
  m.reset();
  EXPECT_EQ(m.decision().events, 0);
  EXPECT_EQ(m.decision().state, "NORMAL");
}

TEST(ProgressMonitor, SafetyStateParsing)
{
  const std::string json =
    "{\"state\":\"STOP_COLLISION\",\"driving\":false,\"reason\":\"d<d_collision\"}";
  EXPECT_EQ(progress::safetyStateOf(json), "STOP_COLLISION");
  EXPECT_TRUE(progress::isNonDrivingSafetyState(progress::safetyStateOf(json)));
  EXPECT_TRUE(progress::isNonDrivingSafetyState("PASS") == false);
  EXPECT_EQ(progress::safetyStateOf("{}"), "");
}