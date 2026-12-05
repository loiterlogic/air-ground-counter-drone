#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <deque>
#include <filesystem>
#include <optional>
#include <string>
#include <vector>

#include "agc_ground/cbf_safety_filter.hpp"
#include "agc_ground/lidar_safety_filter.hpp"
#include "agc_ground/safety_trace.hpp"
#include "safety_replay_lib.hpp"

namespace
{

using namespace agc_ground;

struct TestFixture
{
  SafetyParams params;
  DualSourceSafetyConfig cfg;
  std::vector<int8_t> map_data;
  SafetyInputs in;
  DualSourceSafetyInputs ds_in;
  std::optional<MapSourceStatusRecord> source;
  std::deque<LidarWorldFrame> frames;
  LidarSweepWorkspace ws;

  TestFixture()
  {
    params.v_cap = 1.5;
    params.w_cap = 2.0;
    params.footprint_half_length = 0.5037;
    params.footprint_half_width = 0.28545;
    params.a_brake = 3.2754;
    params.t_react = 0.1841;
    params.enforce = true;
    params.permit_require = true;
    params.permit_states = {3, 4};

    cfg.safety_mode = SafetyMode::kCbfQp;
    cfg.cbf.gamma = 1.0;
    cfg.cbf.margin_m = 0.20;
    cfg.cbf.lookahead_offset_m = 0.25;
    cfg.cbf.horizon_m = 4.0;
    cfg.cbf.weight_v = 1.0;
    cfg.cbf.weight_w = 0.25;
    cfg.cbf.obstacle_speed_mps = 0.0;
    cfg.cbf.use_sensor_age = false;
    cfg.cbf.treat_unknown_as_obstacle = true;
    cfg.cbf.accel_limit_mps2 = 0.0;
    cfg.cbf.period_s = 0.05;

    // 40 x 40 m free map at 0.25 m resolution centered at (0, 0).
    map_data.assign(160 * 160, 0);
    in.now_s = 10.0;
    in.has_map = true;
    in.map.data = map_data.data();
    in.map.width = 160;
    in.map.height = 160;
    in.map.resolution = 0.25;
    in.map.origin_x = -20.0;
    in.map.origin_y = -20.0;
    in.map.frame_ok = true;
    in.map.stamp_s = 9.95;
    in.map_valid_flag = true;

    in.has_body = true;
    in.body.x = 0.0;
    in.body.y = 0.0;
    in.body.yaw = 0.0;
    in.body.vx_mps = 0.8;
    in.body.vy_mps = 0.0;
    in.body.wz_radps = 0.0;
    in.body.speed_mps = 0.8;
    in.body.valid = true;
    in.body.finite = true;
    in.body.stamp_s = 9.98;

    in.has_command = true;
    in.command.v = 1.0;
    in.command.w = 0.0;
    in.command.frame_ok = true;
    in.command.finite = true;
    in.command.holonomic_ok = true;
    in.command.stamp_s = 9.98;

    in.has_permit = true;
    in.permit.state = 3;
    in.permit.stamp_s = 9.8;

    ds_in.map_stamp_ns = 9950000000LL;
    ds_in.last_lidar_stamp_s = 9.97;
    ds_in.lidar_rx_age_s = 0.03;
    ds_in.goal_valid = true;
    ds_in.goal_update_s = 9.5;

    MapSourceStatusRecord rec;
    rec.stamp_ns = ds_in.map_stamp_ns;
    rec.frame_ok = true;
    rec.cam_valid = true;
    rec.lidar_valid = true;
    rec.cam_age_s = 0.05;
    rec.lidar_age_s = 0.03;
    rec.mode = static_cast<uint8_t>(MapSourceMode::kFull);
    rec.cam_max_age_s = 1.0;
    rec.lidar_max_age_s = 0.5;
    source = rec;

    LidarWorldFrame fresh;
    fresh.stamp = 9.97;
    fresh.sensor_origin = {0.0, 0.0};
    fresh.voxel_radius_m = 0.025;
    frames.push_back(fresh);
  }

  void setMapCellWorld(double wx, double wy, int8_t val)
  {
    const int gx = static_cast<int>(std::floor((wx - in.map.origin_x) / in.map.resolution));
    const int gy = static_cast<int>(std::floor((wy - in.map.origin_y) / in.map.resolution));
    ASSERT_GE(gx, 0);
    ASSERT_LT(gx, in.map.width);
    ASSERT_GE(gy, 0);
    ASSERT_LT(gy, in.map.height);
    map_data[static_cast<size_t>(gy) * static_cast<size_t>(in.map.width) +
      static_cast<size_t>(gx)] = val;
  }

  SafetyDecision step(DualSourceSafetyResult * out_ds = nullptr)
  {
    SafetyPolicy policy;
    policy.setParams(params);
    DualSourceSafetyResult ds_res;
    auto decision = stepSafety(policy, in, cfg, ds_in, source, frames, ws, ds_res);
    if (out_ds) {*out_ds = ds_res;}
    return decision;
  }
};

TEST(CbfSafetyFilterTest, DualDiskCoverStrictlyEnclosesRectangularFootprint)
{
  const double L = 0.5037;
  const double W = 0.28545;
  for (double req_offset : {0.0, 0.15, 0.25, 0.35}) {
    const auto [ell, r_disk] = computeDualDiskCover(L, W, req_offset);
    EXPECT_GT(ell, 0.0);
    EXPECT_LT(ell, L);
    // Check dense boundary points of [-L, L] x [-W, W].
    for (int i = 0; i <= 20; ++i) {
      const double x = -L + (2.0 * L * i) / 20.0;
      for (int j = 0; j <= 10; ++j) {
        const double y = -W + (2.0 * W * j) / 10.0;
        const double d_plus = std::hypot(x - ell, y);
        const double d_minus = std::hypot(x + ell, y);
        EXPECT_LE(std::min(d_plus, d_minus), r_disk + 1e-12);
      }
    }
  }
}

TEST(CbfSafetyFilterTest, Exact2DQpSolverAnalyticalKktAndInfeasibility)
{
  // 1. Feasible nominal passes through untouched.
  {
    CbfLinearConstraint c{-1.0, 0.0, -1.5};  // v <= 1.5
    const auto sol = solveCbfQp2D(1.0, 0.3, -1.5, 1.5, -2.0, 2.0, 1.0, 0.25, &c, 1);
    EXPECT_TRUE(sol.feasible);
    EXPECT_FALSE(sol.modified);
    EXPECT_NEAR(sol.v, 1.0, 1e-12);
    EXPECT_NEAR(sol.w, 0.3, 1e-12);
  }
  // 2. Single active linear constraint: analytical weighted projection.
  // Minimize 1.0*(v-1)^2 + 0.25*(w-0)^2 s.t. -v - 0.5*w >= -0.5 (i.e., v + 0.5*w <= 0.5).
  // KKT: 2*(v-1) = -lambda, 0.5*w = -0.5*lambda => v = 1 - 0.5*lambda, w = -lambda.
  // Constraint: (1 - 0.5*lambda) + 0.5*(-lambda) = 0.5 => 1 - lambda = 0.5 => lambda = 0.5.
  // => v* = 0.75, w* = -0.5.
  {
    CbfLinearConstraint c{-1.0, -0.5, -0.5};
    const auto sol = solveCbfQp2D(1.0, 0.0, -1.5, 1.5, -2.0, 2.0, 1.0, 0.25, &c, 1);
    EXPECT_TRUE(sol.feasible);
    EXPECT_TRUE(sol.modified);
    EXPECT_NEAR(sol.v, 0.75, 1e-9);
    EXPECT_NEAR(sol.w, -0.5, 1e-9);
  }
  // 3. Degenerate 1D line segment feasible set (v == 0.4).
  {
    CbfLinearConstraint cs[2] = {
      {1.0, 0.0, 0.4},
      {-1.0, 0.0, -0.4},
    };
    const auto sol = solveCbfQp2D(1.2, 0.6, -1.5, 1.5, -2.0, 2.0, 1.0, 0.25, cs, 2);
    EXPECT_TRUE(sol.feasible);
    EXPECT_TRUE(sol.modified);
    EXPECT_NEAR(sol.v, 0.4, 1e-9);
    EXPECT_NEAR(sol.w, 0.6, 1e-9);
  }
  // 4. Opposing infeasible constraints -> exact fail-closed.
  {
    CbfLinearConstraint cs[2] = {
      {0.0, 1.0, 0.5},    // w >= 0.5
      {0.0, -1.0, 0.5},   // w <= -0.5
    };
    const auto sol = solveCbfQp2D(1.0, 0.0, -1.5, 1.5, -2.0, 2.0, 1.0, 0.25, cs, 2);
    EXPECT_FALSE(sol.feasible);
  }
}

TEST(CbfSafetyFilterTest, FreeSpacePassThrough)
{
  TestFixture f;
  f.in.command.v = 1.2;
  f.in.command.w = -0.4;
  const auto d = f.step();
  EXPECT_EQ(d.state, SafetyState::kPass);
  EXPECT_EQ(d.reason, "cbf_qp_pass");
  EXPECT_TRUE(d.enforced);
  EXPECT_NEAR(d.out_v, 1.2, 1e-9);
  EXPECT_NEAR(d.out_w, -0.4, 1e-9);
}

TEST(CbfSafetyFilterTest, StaticHeadOnObstacleSmoothDeceleration)
{
  TestFixture f;
  f.in.command.v = 1.4;
  f.in.command.w = 0.0;
  // Place a blocked LiDAR point directly ahead at x = 1.25 m (front disk at x = 0.25 m -> d = 1.0 m).
  // r_disk ~= 0.3819, margin = 0.20, voxel_r = 0.025 -> h ~= 1.0 - 0.025 - 0.5819 = 0.3931 m.
  // With gamma = 1.0, v <= 0.3931 m/s.
  f.frames.back().points.push_back({1.25, 0.0});
  const auto d = f.step();
  EXPECT_EQ(d.state, SafetyState::kSlow);
  EXPECT_EQ(d.reason, "cbf_qp_filter");
  EXPECT_GT(d.out_v, 0.30);
  EXPECT_LT(d.out_v, 0.45);
  EXPECT_NEAR(d.out_w, 0.0, 1e-6);
}

TEST(CbfSafetyFilterTest, OffCenterObstacleInducesActiveAngularDeflection)
{
  TestFixture f;
  f.in.command.v = 1.2;
  f.in.command.w = 0.0;
  // Place obstacle ahead-left of front disk p_+ = (0.25, 0.0): at (0.85, 0.50).
  f.frames.back().points.push_back({0.85, 0.50});
  const auto d = f.step();
  EXPECT_EQ(d.state, SafetyState::kSlow);
  EXPECT_EQ(d.reason, "cbf_qp_filter");
  // Unlike pure 1D speed scaling, shifted-point CBF-QP steers right (w < 0) away from the obstacle.
  EXPECT_LT(d.out_w, -0.15);
  EXPECT_GT(d.out_v, 0.0);
}

TEST(CbfSafetyFilterTest, ReverseAndTailSwingProtectedByRearDisk)
{
  // 1. Tail-swing protection: obstacle closely behind-left of rear disk p_- = (-0.25, 0.0).
  {
    TestFixture f;
    f.in.command.v = 0.0;
    f.in.command.w = -1.8;  // Turning right swings the tail left toward +y!
    f.frames.back().points.push_back({-0.25, 0.65});
    const auto d = f.step();
    EXPECT_EQ(d.state, SafetyState::kSlow);
    EXPECT_EQ(d.reason, "cbf_qp_filter");
    // Magnitude of right turn is bounded to avoid tail collision.
    EXPECT_GT(d.out_w, -1.0);
    EXPECT_LE(d.out_w, 0.0);
  }
  // 2. Direct reverse toward rear obstacle decelerates smoothly.
  {
    TestFixture f;
    f.in.command.v = -1.2;
    f.in.command.w = 0.0;
    f.frames.back().points.push_back({-1.25, 0.0});
    const auto d = f.step();
    EXPECT_EQ(d.state, SafetyState::kSlow);
    EXPECT_EQ(d.reason, "cbf_qp_filter");
    EXPECT_GT(d.out_v, -0.50);
    EXPECT_LT(d.out_v, -0.25);
  }
}

TEST(CbfSafetyFilterTest, BlindRingLidarMemoryInterceptsDynamicObstacleAndFailsClosed)
{
  // Obstacle inside 1.8 m blind ring is only present in an older ray-cleared memory frame,
  // while the newest frame is empty (blind ring dropout).
  TestFixture f;
  f.frames.clear();
  LidarWorldFrame mem;
  mem.stamp = 9.40;  // 0.6 s old (< lidar_memory_s = 2.0 s)
  mem.sensor_origin = {-0.5, 0.0};
  mem.voxel_radius_m = 0.025;
  mem.points.push_back({1.05, 0.25});  // Oblique obstacle ~0.84 m from front disk
  f.frames.push_back(mem);

  LidarWorldFrame newest;
  newest.stamp = 9.97;
  newest.sensor_origin = {0.0, 0.0};
  newest.voxel_radius_m = 0.025;
  f.frames.push_back(newest);

  f.in.command.v = 1.4;
  f.in.command.w = 0.0;
  const auto d1 = f.step();
  EXPECT_EQ(d1.state, SafetyState::kSlow);
  EXPECT_EQ(d1.reason, "cbf_qp_filter");
  EXPECT_LT(d1.out_v, 1.0);
  EXPECT_LT(d1.out_w, 0.0);  // Deflects away from oblique +y intruder

  // Now surround both sides inside the safety margin so QP has no feasible escape -> fail-closed.
  f.frames.front().points.push_back({0.45, 0.30});
  f.frames.front().points.push_back({0.45, -0.30});
  f.frames.front().points.push_back({-0.45, 0.30});
  f.frames.front().points.push_back({-0.45, -0.30});
  const auto d2 = f.step();
  EXPECT_EQ(d2.state, SafetyState::kStopCollision);
  EXPECT_EQ(d2.reason, "cbf_qp_infeasible");
  EXPECT_DOUBLE_EQ(d2.out_v, 0.0);
  EXPECT_DOUBLE_EQ(d2.out_w, 0.0);
}

TEST(CbfSafetyFilterTest, UnknownCellsAndOutOfMapFailClosed)
{
  TestFixture f;
  // Place unknown (-1) cells right ahead at x in [1.0, 1.25], y in [-0.25, 0.25].
  f.setMapCellWorld(1.1, -0.1, -1);
  f.setMapCellWorld(1.1, 0.1, -1);
  f.in.command.v = 1.4;
  f.in.command.w = 0.0;

  f.cfg.cbf.treat_unknown_as_obstacle = true;
  const auto d_closed = f.step();
  EXPECT_EQ(d_closed.state, SafetyState::kSlow);
  EXPECT_LT(d_closed.out_v, 0.5);

  f.cfg.cbf.treat_unknown_as_obstacle = false;
  const auto d_open = f.step();
  EXPECT_EQ(d_open.state, SafetyState::kPass);
  EXPECT_DOUBLE_EQ(d_open.out_v, 1.4);

  // Out-of-map body position fails closed when unknown is treated as obstacle.
  f.cfg.cbf.treat_unknown_as_obstacle = true;
  f.in.body.x = 19.9;  // p_+ = 20.15 > map_x_max = 20.0
  const auto d_oob = f.step();
  EXPECT_EQ(d_oob.state, SafetyState::kStopCollision);
  EXPECT_EQ(d_oob.reason, "cbf_qp_infeasible");
  EXPECT_DOUBLE_EQ(d_oob.out_v, 0.0);
  EXPECT_DOUBLE_EQ(d_oob.out_w, 0.0);
}

TEST(CbfSafetyFilterTest, NarrowCorridorNominalPassesWhileUniformRobustBecomesInfeasible)
{
  // Mechanistic comparison in sparse_map-width 2.30 m symmetric corridor (walls at y = +-1.15 m).
  TestFixture f;
  f.in.body.x = 0.0;
  f.in.body.y = 0.08;  // Slightly off-center by 8 cm
  f.in.command.v = 1.5;
  f.in.command.w = 0.0;
  for (double x = -1.5; x <= 2.5; x += 0.25) {
    f.frames.back().points.push_back({x, 1.15});
    f.frames.back().points.push_back({x, -1.15});
  }

  // Canonical CBF-QP (u = 0): remains smoothly feasible (> 1.0 m/s) while dual-disk
  // constraints keep heading aligned (no tail-swing scrape into the closer left wall).
  f.cfg.cbf.obstacle_speed_mps = 0.0;
  const auto d_nom = f.step();
  EXPECT_TRUE(isDrivingState(d_nom.state));
  EXPECT_GT(d_nom.out_v, 1.0);
  EXPECT_NEAR(d_nom.out_w, 0.0, 0.15);

  // Uniform robust CBF-QP (u = 0.60 m/s) with gamma = 1.0:
  // opposing wall constraints require gamma*(h_L + h_R) >= 2*u; slight off-center collapses
  // feasibility -> fail-closed stop (demonstrating the ISSf-CBF narrow-corridor cliff).
  f.cfg.cbf.obstacle_speed_mps = 0.60;
  const auto d_rob = f.step();
  EXPECT_EQ(d_rob.state, SafetyState::kStopCollision);
  EXPECT_EQ(d_rob.reason, "cbf_qp_infeasible");
  EXPECT_DOUBLE_EQ(d_rob.out_v, 0.0);
}

TEST(CbfSafetyFilterTest, SensorAgeDeductionAndAccelSlewBound)
{
  TestFixture f;
  f.in.command.v = 1.5;
  f.in.command.w = 0.0;
  f.in.body.vx_mps = 1.0;
  f.in.body.speed_mps = 1.0;
  f.in.map.stamp_s = 9.4;  // 0.6 s stale map
  f.setMapCellWorld(1.8, 0.0, 100);  // Cell boundary at x = 1.75 m -> d_plus = 1.50 m

  f.cfg.cbf.use_sensor_age = false;
  const auto d_no_age = f.step();
  EXPECT_EQ(d_no_age.state, SafetyState::kSlow);

  f.cfg.cbf.use_sensor_age = true;
  const auto d_with_age = f.step();
  EXPECT_EQ(d_with_age.state, SafetyState::kSlow);
  EXPECT_LT(d_with_age.out_v, d_no_age.out_v - 0.3);

  // Embedded camera source age (cam_age_s) is also accounted for even when map stamp is fresh.
  f.in.map.stamp_s = 9.98;
  f.source->cam_age_s = 0.02;
  const auto d_fresh_src = f.step();
  f.source->cam_age_s = 0.70;
  const auto d_aged_src = f.step();
  EXPECT_LT(d_aged_src.out_v, d_fresh_src.out_v - 0.3);

  // Acceleration slew bound: |v - vx| <= a_max * T_s.
  TestFixture f2;
  f2.in.body.vx_mps = 0.2;
  f2.in.command.v = 1.5;
  f2.cfg.cbf.accel_limit_mps2 = 4.0;
  f2.cfg.cbf.period_s = 0.05;  // max step dv = 0.20 m/s -> v <= 0.40 m/s
  const auto d_slew = f2.step();
  EXPECT_EQ(d_slew.state, SafetyState::kSlow);
  EXPECT_NEAR(d_slew.out_v, 0.40, 1e-9);
}

TEST(CbfSafetyFilterTest, SharedInfrastructureGatesAndObserveMode)
{
  // Missing permit blocks before CBF runs.
  {
    TestFixture f;
    f.in.permit.state = 1;
    const auto d = f.step();
    EXPECT_EQ(d.state, SafetyState::kNoPermit);
    EXPECT_DOUBLE_EQ(d.out_v, 0.0);
  }
  // Invalid goal blocks via shared dual-source liveness gate.
  {
    TestFixture f;
    f.ds_in.goal_valid = false;
    const auto d = f.step();
    EXPECT_EQ(d.state, SafetyState::kStopCollision);
    EXPECT_EQ(d.reason, "goal_invalid");
    EXPECT_DOUBLE_EQ(d.out_v, 0.0);
  }
  // enforce = false preserves diagnostics while passing raw command untouched.
  {
    TestFixture f;
    f.params.enforce = false;
    f.in.command.v = 1.4;
    f.in.command.w = 0.2;
    f.frames.back().points.push_back({1.0, 0.0});
    const auto d = f.step();
    EXPECT_EQ(d.state, SafetyState::kSlow);
    EXPECT_EQ(d.reason, "cbf_qp_filter");
    EXPECT_FALSE(d.enforced);
    EXPECT_DOUBLE_EQ(d.out_v, 1.4);
    EXPECT_DOUBLE_EQ(d.out_w, 0.2);
  }
}

TEST(CbfSafetyFilterTest, RuntimeLatencyWellUnderHalfMillisecondAt20Hz)
{
  TestFixture f;
  // Populate dense local obstacles in map + 300 LiDAR points across 3 frames.
  for (int gx = 64; gx <= 96; ++gx) {
    f.map_data[static_cast<size_t>(90) * 160 + static_cast<size_t>(gx)] = 100;
    f.map_data[static_cast<size_t>(70) * 160 + static_cast<size_t>(gx)] = 100;
  }
  f.frames.clear();
  for (int k = 0; k < 3; ++k) {
    LidarWorldFrame fr;
    fr.stamp = 9.85 + 0.05 * k;
    fr.sensor_origin = {0.0, 0.0};
    fr.voxel_radius_m = 0.025;
    for (int i = 0; i < 100; ++i) {
      const double a = (2.0 * 3.14159265358979323846 * i) / 100.0;
      const double r = 1.55 + 0.30 * std::sin(3.0 * a + k);
      fr.points.push_back({r * std::cos(a), r * std::sin(a)});
    }
    f.frames.push_back(fr);
  }

  SafetyPolicy policy;
  policy.setParams(f.params);
  DualSourceSafetyResult ds_res;

  // Warmup
  for (int i = 0; i < 10; ++i) {
    (void)stepSafety(policy, f.in, f.cfg, f.ds_in, f.source, f.frames, f.ws, ds_res);
  }

  constexpr int kRuns = 200;
  std::vector<double> us_samples;
  us_samples.reserve(kRuns);
  for (int i = 0; i < kRuns; ++i) {
    const auto t0 = std::chrono::steady_clock::now();
    const auto d = stepSafety(policy, f.in, f.cfg, f.ds_in, f.source, f.frames, f.ws, ds_res);
    const auto t1 = std::chrono::steady_clock::now();
    ASSERT_TRUE(isDrivingState(d.state));
    us_samples.push_back(
      std::chrono::duration<double, std::micro>(t1 - t0).count());
  }
  std::sort(us_samples.begin(), us_samples.end());
  const double p99_ms = us_samples[static_cast<size_t>(0.99 * (kRuns - 1))] / 1000.0;
  EXPECT_LT(p99_ms, 0.5) << "p99 latency exceeded 0.5 ms: " << p99_ms << " ms";
}

TEST(CbfSafetyFilterTest, TraceWriteAndOfflineReplayExactParity)
{
  TestFixture f;
  SafetyPolicy policy;
  policy.setParams(f.params);

  const std::string trace_path =
    (std::filesystem::temp_directory_path() / "agc_test_cbf_qp_replay.jsonl").string();
  std::remove(trace_path.c_str());

  {
    SafetyTraceWriter writer(trace_path, f.params, f.cfg);

    // Tick 1: free pass
    DualSourceSafetyResult r1;
    auto d1 = stepSafety(policy, f.in, f.cfg, f.ds_in, f.source, f.frames, f.ws, r1);
    ASSERT_EQ(d1.state, SafetyState::kPass);
    ASSERT_TRUE(writer.write(f.in, f.ds_in, f.source, f.frames, d1, r1, 20.0));

    // Tick 2: off-center obstacle -> active CBF steering/slowing
    f.in.now_s += 0.05;
    f.in.command.stamp_s += 0.05;
    f.in.body.stamp_s += 0.05;
    f.frames.back().points.push_back({0.95, 0.45});
    DualSourceSafetyResult r2;
    auto d2 = stepSafety(policy, f.in, f.cfg, f.ds_in, f.source, f.frames, f.ws, r2);
    ASSERT_EQ(d2.state, SafetyState::kSlow);
    ASSERT_EQ(d2.reason, "cbf_qp_filter");
    ASSERT_TRUE(writer.write(f.in, f.ds_in, f.source, f.frames, d2, r2, 20.0));

    // Tick 3: surrounded -> fail-closed infeasible
    f.in.now_s += 0.05;
    f.in.command.stamp_s += 0.05;
    f.in.body.stamp_s += 0.05;
    f.frames.back().points.push_back({0.45, 0.25});
    f.frames.back().points.push_back({0.45, -0.25});
    f.frames.back().points.push_back({-0.45, 0.25});
    f.frames.back().points.push_back({-0.45, -0.25});
    DualSourceSafetyResult r3;
    auto d3 = stepSafety(policy, f.in, f.cfg, f.ds_in, f.source, f.frames, f.ws, r3);
    ASSERT_EQ(d3.state, SafetyState::kStopCollision);
    ASSERT_EQ(d3.reason, "cbf_qp_infeasible");
    ASSERT_TRUE(writer.write(f.in, f.ds_in, f.source, f.frames, d3, r3, 20.0));
  }

  const auto report = agc_ground::replay::runTraceFile(trace_path, false);
  std::remove(trace_path.c_str());

  EXPECT_TRUE(report.passed())
    << "replay failed: err=" << report.error
    << " state_mm=" << report.state_mismatch
    << " reason_mm=" << report.reason_mismatch
    << " speed_mm=" << report.speed_mismatch
    << " flag_mm=" << report.flag_mismatch;
  EXPECT_EQ(report.matched, 3);
}

TEST(CbfSafetyFilterTest, SafetyModeParsingAndEffectiveResolution)
{
  EXPECT_EQ(parseSafetyMode("legacy"), SafetyMode::kLegacy);
  EXPECT_EQ(parseSafetyMode("fixed"), SafetyMode::kFixed);
  EXPECT_EQ(parseSafetyMode("envelope_isotropic"), SafetyMode::kEnvelopeIsotropic);
  EXPECT_EQ(parseSafetyMode("envelope_directional"), SafetyMode::kEnvelopeDirectional);
  EXPECT_EQ(parseSafetyMode("cbf_qp"), SafetyMode::kCbfQp);
  EXPECT_FALSE(parseSafetyMode("unknown_mode").has_value());

  DualSourceSafetyConfig cfg;
  EXPECT_EQ(effectiveSafetyMode(cfg), SafetyMode::kFixed);
  EXPECT_FALSE(usesBrakingEnvelope(cfg));

  cfg.braking_envelope.enabled = true;
  cfg.braking_envelope.mode = BrakingEnvelopeMode::kDirectional;
  EXPECT_EQ(effectiveSafetyMode(cfg), SafetyMode::kEnvelopeDirectional);
  EXPECT_TRUE(usesBrakingEnvelope(cfg));
  EXPECT_EQ(effectiveBrakingEnvelopeMode(cfg), BrakingEnvelopeMode::kDirectional);

  cfg.safety_mode = SafetyMode::kCbfQp;
  EXPECT_EQ(effectiveSafetyMode(cfg), SafetyMode::kCbfQp);
  EXPECT_FALSE(usesBrakingEnvelope(cfg));
}

}  // namespace
