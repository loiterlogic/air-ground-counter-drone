// Unit tests for local_dwa_se2 deterministic local controller & C++ recovery FSM (ADR-0065).
// Zero ROS dependency; verifies determinism, obstacle/unknown/LiDAR avoidance, safety-layer
// braking-sweep parity, controlled short-range reverse escape, recovery FSM, and p99 < 10 ms.

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <random>
#include <vector>

#include "agc_ground/local_dwa_se2.hpp"
#include "agc_ground/local_recovery_fsm.hpp"
#include "agc_ground/safety_policy.hpp"

namespace
{

using agc_ground::LocalDwaController;
using agc_ground::LocalDwaInput;
using agc_ground::LocalDwaOutput;
using agc_ground::LocalDwaParams;
using agc_ground::LocalPathPoint;
using agc_ground::LocalRecoveryFsm;
using agc_ground::LocalRecoveryInput;
using agc_ground::LocalRecoveryParams;
using agc_ground::MapView;
using agc_ground::SafetyInputs;
using agc_ground::SafetyParams;
using agc_ground::SafetyPolicy;
using agc_ground::SafetyState;

struct SyntheticMap
{
  int width{48};
  int height{48};
  double res{0.5};
  double ox{-12.0};
  double oy{-12.0};
  std::vector<int8_t> data;

  explicit SyntheticMap(int8_t fill = 0)
  : data(static_cast<size_t>(width) * static_cast<size_t>(height), fill)
  {}

  void setWorld(double wx, double wy, int8_t val)
  {
    const int gx = static_cast<int>(std::floor((wx - ox) / res));
    const int gy = static_cast<int>(std::floor((wy - oy) / res));
    if (gx >= 0 && gx < width && gy >= 0 && gy < height) {
      data[static_cast<size_t>(gy) * static_cast<size_t>(width) + static_cast<size_t>(gx)] = val;
    }
  }

  void fillRect(double x0, double y0, double x1, double y1, int8_t val)
  {
    for (double y = y0; y <= y1 + 1e-6; y += res * 0.5) {
      for (double x = x0; x <= x1 + 1e-6; x += res * 0.5) {
        setWorld(x, y, val);
      }
    }
  }

  MapView view(double stamp_s = 10.0) const
  {
    MapView m;
    m.data = data.data();
    m.width = width;
    m.height = height;
    m.resolution = res;
    m.origin_x = ox;
    m.origin_y = oy;
    m.frame_ok = true;
    m.stamp_s = stamp_s;
    return m;
  }
};

std::vector<LocalPathPoint> makeStraightPath(double x0, double y0, double x1, double y1, int n = 40)
{
  std::vector<LocalPathPoint> pts;
  pts.reserve(static_cast<size_t>(n + 1));
  const double yaw = std::atan2(y1 - y0, x1 - x0);
  double s = 0.0;
  for (int i = 0; i <= n; ++i) {
    const double f = static_cast<double>(i) / static_cast<double>(n);
    const double x = x0 + f * (x1 - x0);
    const double y = y0 + f * (y1 - y0);
    if (i > 0) {s += std::hypot(x - pts.back().x, y - pts.back().y);}
    pts.push_back({x, y, yaw, s});
  }
  return pts;
}

SafetyPolicy makeDecoupledSafetyPolicy()
{
  SafetyParams sp;
  sp.enforce_lateral_escape_floor = false;
  sp.slow_min_ratio = 0.30;
  sp.dynamic_stop_distance = true;
  sp.d_stop_margin = 0.4;
  sp.permit_require = false;
  SafetyPolicy pol;
  pol.setParams(sp);
  return pol;
}

}  // namespace

TEST(LocalDwaSe2, ParameterValidation)
{
  LocalDwaParams p;
  EXPECT_EQ(agc_ground::validateLocalDwaParams(p), "");

  LocalDwaParams bad = p;
  bad.v_max = 0.0;
  EXPECT_FALSE(agc_ground::validateLocalDwaParams(bad).empty());

  bad = p;
  bad.eta_omega = 0.05;
  EXPECT_FALSE(agc_ground::validateLocalDwaParams(bad).empty());

  bad = p;
  bad.reverse_v_max = 0.1;
  EXPECT_FALSE(agc_ground::validateLocalDwaParams(bad).empty());
}

TEST(LocalDwaSe2, BitDeterministicAcrossRuns)
{
  SyntheticMap sm(0);
  sm.fillRect(1.5, -0.4, 2.2, 0.4, 100);
  const auto path = makeStraightPath(-4.0, 0.0, 6.0, 0.0);
  const std::vector<std::array<double, 2>> lidar{{2.8, 0.7}, {2.9, -0.9}};

  LocalDwaInput in;
  in.now_s = 10.0;
  in.x = -1.0;
  in.y = 0.0;
  in.yaw = 0.05;
  in.cur_v = 0.8;
  in.cur_w = 0.1;
  in.prev_cmd_v = 0.8;
  in.prev_cmd_w = 0.1;
  in.map = sm.view(10.0);
  in.map_valid = true;
  in.lidar_points = &lidar;
  in.lidar_voxel_radius_m = 0.035;
  in.path = &path;

  LocalDwaController c1, c2;
  const auto o1 = c1.compute(in);
  const auto o2 = c2.compute(in);
  ASSERT_TRUE(o1.valid);
  EXPECT_DOUBLE_EQ(o1.v, o2.v);
  EXPECT_DOUBLE_EQ(o1.w, o2.w);
  EXPECT_EQ(o1.mode, o2.mode);
  EXPECT_EQ(o1.feasible_candidates, o2.feasible_candidates);
  EXPECT_DOUBLE_EQ(o1.min_clearance_m, o2.min_clearance_m);
}

TEST(LocalDwaSe2, EndogenousSpeedBumpAndClosedLoopAvoidanceWithSafetyParity)
{
  SyntheticMap sm(0);
  // Place a central pillar right on the global straight path so the local controller
  // must slow down via v_ref(d_obs), steer smoothly around it, and reach the goal.
  sm.fillRect(1.0, -0.25, 1.5, 0.25, 100);
  const auto path = makeStraightPath(-5.0, 0.0, 6.0, 0.0);

  LocalDwaController ctrl;
  // Verify endogenous speed bump decreases monotonically as clearance shrinks.
  EXPECT_GT(ctrl.referenceSpeed(3.0, 5.0), ctrl.referenceSpeed(1.2, 5.0));
  EXPECT_GT(ctrl.referenceSpeed(1.2, 5.0), ctrl.referenceSpeed(0.5, 5.0));

  SafetyPolicy safety = makeDecoupledSafetyPolicy();
  ASSERT_EQ(safety.paramsError(), "");

  double x = -5.0, y = 0.0, yaw = 0.0, v = 0.0, w = 0.0;
  double prev_v = 0.0, prev_w = 0.0, progress_s = 0.0;
  const double dt = 0.05;
  const double eta_w = ctrl.params().eta_omega;
  int safety_stops = 0;
  bool reached = false;
  std::string last_diag;

  for (int step = 0; step < 500; ++step) {
    const double t = 10.0 + step * dt;
    LocalDwaInput in;
    in.now_s = t;
    in.x = x;
    in.y = y;
    in.yaw = yaw;
    in.cur_v = v;
    in.cur_w = w;
    in.prev_cmd_v = prev_v;
    in.prev_cmd_w = prev_w;
    in.map = sm.view(t);
    in.map_valid = true;
    in.path = &path;
    in.progress_s_hint = progress_s;

    const auto out = ctrl.compute(in);
    ASSERT_TRUE(out.valid);
    progress_s = std::max(progress_s, out.progress_s);
    if (out.finished) {
      reached = true;
      break;
    }

    // Feed command through production SafetyPolicy to verify zero swept_blocked / STOP_COLLISION!
    SafetyInputs sin;
    sin.now_s = t;
    sin.has_map = true;
    sin.map_valid_flag = true;
    sin.map = sm.view(t);
    sin.has_body = true;
    sin.body = {x, y, yaw, true, true, t};
    sin.has_command = true;
    sin.command = {out.v, out.w, true, true, true, t};
    const auto sdec = safety.step(sin);
    if (sdec.state == SafetyState::kStopCollision || sdec.state == SafetyState::kStopEmergency) {
      ++safety_stops;
    }
    if (step >= 495) {
      char buf[256];
      std::snprintf(
        buf, sizeof(buf),
        "\n  step=%d pos=(%.2f,%.2f,yaw=%.2f) mode=%s cmd=(%.2f,%.2f) out=(%.2f,%.2f) fwd=%.2f safe=%s",
        step, x, y, yaw, out.mode.c_str(), out.v, out.w, sdec.out_v, sdec.out_w,
        out.forward_clearance_m, agc_ground::toString(sdec.state));
      last_diag += buf;
    }

    prev_v = out.v;
    prev_w = out.w;
    v = sdec.out_v;
    w = sdec.out_w;
    const double dpsi = eta_w * w * dt;
    x += v * std::cos(yaw + 0.5 * dpsi) * dt;
    y += v * std::sin(yaw + 0.5 * dpsi) * dt;
    yaw = agc_ground::detail::wrapAngle(yaw + dpsi);
  }

  EXPECT_TRUE(reached) << "final pos=(" << x << ", " << y << ")" << last_diag;
  EXPECT_EQ(safety_stops, 0) << "local_dwa_se2 should avoid obstacle without safety hard stops";
}

TEST(LocalDwaSe2, UnknownMapCellIsNeverOverriddenByEmptyLidar)
{
  SyntheticMap sm(0);
  // Wall of kUnknown (-1) directly ahead across x in [1.0, 2.0].
  sm.fillRect(1.0, -4.0, 2.0, 4.0, -1);
  const auto path = makeStraightPath(-1.0, 0.0, 5.0, 0.0);
  const std::vector<std::array<double, 2>> empty_lidar;  // LiDAR sees nothing!

  LocalDwaController ctrl;
  LocalDwaInput in;
  in.now_s = 10.0;
  in.x = -0.2;
  in.y = 0.0;
  in.yaw = 0.0;
  in.cur_v = 0.6;
  in.cur_w = 0.0;
  in.map = sm.view(10.0);
  in.map_valid = true;
  in.lidar_points = &empty_lidar;
  in.path = &path;

  const auto out = ctrl.compute(in);
  ASSERT_TRUE(out.valid);
  // Must NOT drive straight into unknown space at speed!
  if (out.mode == "track") {
    EXPECT_GT(std::fabs(out.w), 0.15) << "must turn away from unknown wall rather than go straight";
  } else {
    EXPECT_LE(out.v, 0.0);
  }
}

TEST(LocalDwaSe2, LidarObstacleNotInMapTriggersAvoidance)
{
  SyntheticMap sm(0);  // Map is completely free!
  const auto path = makeStraightPath(-3.0, 0.0, 5.0, 0.0);
  // Unmapped dynamic obstacle directly ahead via LiDAR at x=1.4, y in [-0.3, 0.3].
  std::vector<std::array<double, 2>> lidar;
  for (double ly = -0.35; ly <= 0.35; ly += 0.07) {
    lidar.push_back({1.4, ly});
  }

  LocalDwaController ctrl;
  LocalDwaInput in;
  in.now_s = 10.0;
  in.x = 0.0;
  in.y = 0.0;
  in.yaw = 0.0;
  in.cur_v = 0.6;
  in.cur_w = 0.0;
  in.map = sm.view(10.0);
  in.map_valid = true;
  in.lidar_points = &lidar;
  in.lidar_voxel_radius_m = 0.035;
  in.path = &path;

  const auto out = ctrl.compute(in);
  ASSERT_TRUE(out.valid);
  EXPECT_GT(std::fabs(out.w), 0.25) << "must steer around unmapped LiDAR obstacle";
}

TEST(LocalDwaSe2, DeadEndControlledReverseEscapeAndReplanTrigger)
{
  SyntheticMap sm(0);
  // Narrow dead-end box around robot at (0, 0) facing +x:
  // Front wall at x in [1.05, 1.6] (cell center 1.25 m -> 0.39 m clearance ahead, < d_emergency),
  // side walls at y in [0.95, 1.5] and [-1.5, -0.95] (cell centers +-0.75 m, blocks in-place turn),
  // open known-free corridor behind (x < -0.5).
  sm.fillRect(1.05, -1.5, 1.6, 1.5, 100);
  sm.fillRect(-0.3, 0.95, 1.6, 1.5, 100);
  sm.fillRect(-0.3, -1.5, 1.6, -0.95, 100);
  const auto path = makeStraightPath(0.0, 0.0, 5.0, 0.0);

  LocalDwaController ctrl;
  double x = 0.0, y = 0.0, yaw = 0.0, v = 0.0, w = 0.0;
  const double dt = 0.05;
  bool saw_reverse = false;
  bool triggered_replan = false;
  double start_x = x;

  for (int step = 0; step < 120; ++step) {
    const double t = 10.0 + step * dt;
    LocalDwaInput in;
    in.now_s = t;
    in.x = x;
    in.y = y;
    in.yaw = yaw;
    in.cur_v = v;
    in.cur_w = w;
    in.prev_cmd_v = v;
    in.prev_cmd_w = w;
    in.map = sm.view(t);
    in.map_valid = true;
    in.path = &path;

    const auto out = ctrl.compute(in);
    ASSERT_TRUE(out.valid);
    if (out.reverse_active) {
      saw_reverse = true;
      EXPECT_GE(out.v, ctrl.params().reverse_v_min - 1e-9);
      EXPECT_LE(out.v, ctrl.params().reverse_v_max + 1e-9);
    }
    if (out.request_replan) {
      triggered_replan = true;
      break;
    }
    v = out.v;
    w = out.w;
    const double dpsi = ctrl.params().eta_omega * w * dt;
    x += v * std::cos(yaw + 0.5 * dpsi) * dt;
    y += v * std::sin(yaw + 0.5 * dpsi) * dt;
    yaw = agc_ground::detail::wrapAngle(yaw + dpsi);
  }

  EXPECT_TRUE(saw_reverse);
  EXPECT_TRUE(triggered_replan);
  const double backed_dist = start_x - x;
  EXPECT_GE(backed_dist, 0.45);
  EXPECT_LE(backed_dist, ctrl.params().reverse_max_distance_m + 0.10);
}

TEST(LocalDwaSe2, ReverseEscapeRefusesUnknownOrLidarBlockedRear)
{
  // Case A: Dead-end with kUnknown (-1) directly behind robot -> MUST NOT reverse into unknown!
  {
    SyntheticMap sm(0);
    sm.fillRect(1.05, -1.5, 1.6, 1.5, 100);
    sm.fillRect(-0.3, 0.95, 1.6, 1.5, 100);
    sm.fillRect(-0.3, -1.5, 1.6, -0.95, 100);
    sm.fillRect(-2.0, -1.5, -1.05, 1.5, -1);  // Unknown behind!
    const auto path = makeStraightPath(0.0, 0.0, 5.0, 0.0);

    LocalDwaController ctrl;
    LocalDwaInput in;
    in.now_s = 10.0;
    in.x = 0.0;
    in.y = 0.0;
    in.yaw = 0.0;
    in.map = sm.view(10.0);
    in.map_valid = true;
    in.path = &path;

    const auto out = ctrl.compute(in);
    ASSERT_TRUE(out.valid);
    EXPECT_FALSE(out.reverse_active);
    EXPECT_DOUBLE_EQ(out.v, 0.0);
    EXPECT_DOUBLE_EQ(out.w, 0.0);
    EXPECT_EQ(out.mode, "blocked");
  }

  // Case B: Map behind is free, but LiDAR sees obstacle behind -> MUST NOT reverse!
  {
    SyntheticMap sm(0);
    sm.fillRect(1.05, -1.5, 1.6, 1.5, 100);
    sm.fillRect(-0.3, 0.95, 1.6, 1.5, 100);
    sm.fillRect(-0.3, -1.5, 1.6, -0.95, 100);
    const auto path = makeStraightPath(0.0, 0.0, 5.0, 0.0);
    const std::vector<std::array<double, 2>> rear_lidar{{-0.80, 0.0}, {-0.80, 0.15}, {-0.80, -0.15}};

    LocalDwaController ctrl;
    LocalDwaInput in;
    in.now_s = 10.0;
    in.x = 0.0;
    in.y = 0.0;
    in.yaw = 0.0;
    in.map = sm.view(10.0);
    in.map_valid = true;
    in.lidar_points = &rear_lidar;
    in.lidar_voxel_radius_m = 0.035;
    in.path = &path;

    const auto out = ctrl.compute(in);
    ASSERT_TRUE(out.valid);
    EXPECT_FALSE(out.reverse_active);
    EXPECT_DOUBLE_EQ(out.v, 0.0);
    EXPECT_EQ(out.mode, "blocked");
  }
}

TEST(LocalDwaSe2, ReverseEscapeRespectsTimeoutBound)
{
  SyntheticMap sm(0);
  sm.fillRect(1.05, -1.5, 1.6, 1.5, 100);
  sm.fillRect(-0.3, 0.95, 1.6, 1.5, 100);
  sm.fillRect(-0.3, -1.5, 1.6, -0.95, 100);
  const auto path = makeStraightPath(0.0, 0.0, 5.0, 0.0);

  LocalDwaController ctrl;
  LocalDwaInput in;
  in.x = 0.0;
  in.y = 0.0;
  in.yaw = 0.0;
  in.map = sm.view(10.0);
  in.map_valid = true;
  in.path = &path;

  in.now_s = 10.0;
  auto o0 = ctrl.compute(in);
  ASSERT_TRUE(o0.reverse_active);

  // Wheels stuck at (0, 0): after 3.05 s timeout, reverse must terminate and request replan.
  in.now_s = 13.05;
  auto o1 = ctrl.compute(in);
  EXPECT_FALSE(o1.reverse_active);
  EXPECT_TRUE(o1.request_replan);
  EXPECT_DOUBLE_EQ(o1.v, 0.0);
}

TEST(LocalRecoveryFsmTest, BoundedAttemptsAndDegradedPerceptionRelease)
{
  LocalRecoveryParams rp;
  LocalRecoveryFsm fsm(rp);

  LocalRecoveryInput in;
  in.authorized = true;
  in.inputs_trusted = true;
  in.cmd_v = 0.5;
  in.x = 0.0;
  in.y = 0.0;
  in.yaw = 0.0;
  in.path_id = "p1";
  in.degraded_perception = true;

  // Stall for > 4.0 s -> triggers attempt 1 RECOVER_REPLAN.
  bool saw_replan_1 = false;
  for (int i = 0; i <= 45; ++i) {
    in.now_s = 10.0 + i * 0.1;
    auto d = fsm.step(in);
    if (d.replan_request && d.attempts == 1) {saw_replan_1 = true;}
  }
  EXPECT_TRUE(saw_replan_1);
  EXPECT_EQ(fsm.state(), "RECOVER_REPLAN");

  // Wait out replan_wait_s (2.0 s) + verify_s (2.0 s) without moving -> attempt 2 -> FAILED_STOP.
  bool saw_failed = false;
  for (int i = 46; i <= 150; ++i) {
    in.now_s = 10.0 + i * 0.1;
    auto d = fsm.step(in);
    if (d.state == "FAILED_STOP" && d.latched) {
      saw_failed = true;
      break;
    }
  }
  EXPECT_TRUE(saw_failed);

  // ADR-0064: degraded_perception true -> false releases FAILED_STOP once!
  in.degraded_perception = false;
  in.now_s += 0.1;
  auto d_rel = fsm.step(in);
  EXPECT_EQ(d_rel.state, "NORMAL");
  EXPECT_FALSE(d_rel.latched);
}

TEST(LocalDwaSe2, ComputeLatencyP99Under10Ms)
{
  SyntheticMap sm(0);
  std::mt19937 rng(20261201u);
  std::uniform_real_distribution<double> coord(-6.0, 6.0);
  for (int i = 0; i < 40; ++i) {
    const double ox = coord(rng);
    const double oy = coord(rng);
    if (std::hypot(ox, oy) > 1.8) {sm.setWorld(ox, oy, 100);}
  }
  std::vector<std::array<double, 2>> lidar;
  lidar.reserve(500);
  for (int i = 0; i < 500; ++i) {
    const double a = static_cast<double>(i) * (6.283185307179586 / 500.0);
    const double r = 2.2 + 0.8 * std::sin(3.0 * a);
    lidar.push_back({r * std::cos(a), r * std::sin(a)});
  }
  const auto path = makeStraightPath(-4.0, 0.0, 8.0, 0.0);

  LocalDwaController ctrl;
  LocalDwaInput in;
  in.now_s = 10.0;
  in.x = 0.0;
  in.y = 0.0;
  in.yaw = 0.0;
  in.cur_v = 0.8;
  in.cur_w = 0.0;
  in.map = sm.view(10.0);
  in.map_valid = true;
  in.lidar_points = &lidar;
  in.lidar_voxel_radius_m = 0.035;
  in.path = &path;

  // Warmup workspace allocations.
  ASSERT_TRUE(ctrl.compute(in).valid);

  constexpr int kTrials = 200;
  std::vector<double> times_ms;
  times_ms.reserve(kTrials);
  for (int i = 0; i < kTrials; ++i) {
    in.now_s = 10.0 + i * 0.05;
    in.yaw = 0.1 * std::sin(0.1 * i);
    const auto t0 = std::chrono::steady_clock::now();
    const auto out = ctrl.compute(in);
    const auto t1 = std::chrono::steady_clock::now();
    ASSERT_TRUE(out.valid);
    times_ms.push_back(std::chrono::duration<double, std::milli>(t1 - t0).count());
  }
  std::sort(times_ms.begin(), times_ms.end());
  const double p50 = times_ms[kTrials / 2];
  const double p99 = times_ms[static_cast<size_t>(kTrials * 0.99)];
  EXPECT_LT(p99, 10.0) << "p50=" << p50 << " ms, p99=" << p99 << " ms";
}
