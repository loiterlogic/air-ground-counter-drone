#include <gtest/gtest.h>

#include <cmath>
#include <filesystem>

#include "agc_ground/lidar_safety_filter.hpp"
#include "safety_replay_lib.hpp"

namespace agc_ground
{
namespace
{

TEST(BrakingEnvelope, InverseIsTightAndMonotoneAcrossOperatingSpeeds)
{
  const BrakingEnvelope envelope{0.55, 3.2754, 0.20, 0.5};
  ASSERT_TRUE(envelope.valid());
  EXPECT_DOUBLE_EQ(envelope.speedLimit(envelope.requiredClearance(0.0)), 0.0);
  for (int i = 1; i <= 150; ++i) {
    const double speed = i / 100.0;
    const double radius = envelope.requiredClearance(speed);
    EXPECT_NEAR(envelope.speedLimit(radius), speed, 1e-12);
    EXPECT_NEAR(envelope.speedLimit(envelope.requiredClearance(-speed)), speed, 1e-12);
    EXPECT_LT(envelope.speedLimit(radius - 1e-4), speed);
    EXPECT_GT(envelope.speedLimit(radius + 1e-4), speed);
  }
  EXPECT_DOUBLE_EQ(envelope.speedLimit(std::numeric_limits<double>::quiet_NaN()), 0.0);
  const BrakingEnvelope no_brakes{0.55, 0.0, 0.20, 0.5};
  EXPECT_DOUBLE_EQ(no_brakes.speedLimit(2.0), 0.0);
}

TEST(BrakingEnvelope, ReactionAndBrakingPreserveClearanceWithApproachingObstacle)
{
  const BrakingEnvelope envelope{0.55, 3.2754, 0.20, 0.5};
  const double initial_speed = 1.5;
  const double stop_time = envelope.reaction_s + initial_speed / envelope.decel_mps2;
  const double critical_gap = envelope.requiredClearance(initial_speed);
  for (int i = 0; i <= 100; ++i) {
    const double t = stop_time * i / 100.0;
    const double braking = std::max(0.0, t - envelope.reaction_s);
    const double travel = initial_speed * t - 0.5 * envelope.decel_mps2 * braking * braking;
    const double gap = critical_gap - travel - envelope.obstacle_speed_mps * t;
    const double speed = std::max(0.0, initial_speed - envelope.decel_mps2 * braking);
    const BrakingEnvelope remaining{
      std::max(0.0, envelope.reaction_s - t), envelope.decel_mps2,
      envelope.margin_m, envelope.obstacle_speed_mps};
    EXPECT_NEAR(gap, remaining.requiredClearance(speed), 1e-12);
  }
  EXPECT_LT(envelope.speedLimit(critical_gap - 1e-3), initial_speed);
}

TEST(BrakingEnvelope, VisibilityStopsAtOcclusionOrMissingCoverage)
{
  constexpr double pi = 3.14159265358979323846;
  const LidarSafetyParams params;
  LidarVisibility visibility;
  for (int i = 0; i < 72; ++i) {
    const double angle = (i + 0.5) * (2.0 * pi / 72) - pi;
    visibility.observe(3.0 * std::cos(angle), 3.0 * std::sin(angle), 0.0, false, params);
    if (i < 71) {EXPECT_DOUBLE_EQ(visibility.radius(), 0.0);}
  }
  EXPECT_NEAR(visibility.radius(), 3.0, 1e-12);
  visibility.observe(1.5, 0.0, 0.3, true, params);
  visibility.observe(8.0, 0.0, 0.0, false, params);
  EXPECT_DOUBLE_EQ(visibility.radius(), 1.5);
}

class EnvelopeSafety : public testing::Test
{
protected:
  EnvelopeSafety()
  {
    SafetyParams params;
    params.permit_require = false;
    policy.setParams(params);
    cfg.braking_envelope.enabled = true;
    cfg.braking_envelope.obstacle_speed_mps = 0.5;
    in.has_map = in.has_body = in.has_command = true;
    in.map = {grid.data(), 100, 100, 0.1, -5.0, -5.0, true, 0.0};
    in.body = {0.0, 0.0, 0.0, true, true, 0.0, 0.0};
    in.command = {1.5, 0.5, true, true, true, 0.0};
  }

  void inputAt(double now, double lidar_radius, double camera_age = 0.0, bool camera_ok = true)
  {
    in.now_s = in.body.stamp_s = in.command.stamp_s = in.map.stamp_s = now;
    ds.map_stamp_ns = static_cast<int64_t>(std::llround(now * 1e9));
    ds.goal_valid = true;
    ds.goal_update_s = now;
    source = {ds.map_stamp_ns, true, camera_ok, lidar_radius >= 0.0,
      camera_age, 0.0, static_cast<uint8_t>(
        !camera_ok ? MapSourceMode::kLidarOnly :
        lidar_radius >= 0.0 ? MapSourceMode::kFull : MapSourceMode::kCamOnly)};
    ds.last_lidar_stamp_s = lidar_radius >= 0.0 ? now : -1.0;
    if (lidar_radius >= 0.0) {
      LidarWorldFrame frame;
      frame.stamp = now;
      frame.visible_radius_m = lidar_radius;
      frames.push_back(frame);
    }
  }

  SafetyDecision step()
  {
    return stepSafety(policy, in, cfg, ds, source, frames, workspace, outcome);
  }

  std::vector<int8_t> grid = std::vector<int8_t>(10000, 0);
  SafetyPolicy policy;
  SafetyInputs in;
  DualSourceSafetyConfig cfg;
  DualSourceSafetyInputs ds;
  MapSourceStatusRecord source;
  std::deque<LidarWorldFrame> frames;
  LidarSweepWorkspace workspace;
  DualSourceSafetyResult outcome;
};

TEST_F(EnvelopeSafety, DropoutReducesTrustAndDisablesTravelAtExpiry)
{
  inputAt(10.0, 4.0);
  EXPECT_DOUBLE_EQ(step().out_v, 1.5);
  inputAt(10.1, 1.65, 0.0, false);
  const auto camera_dropout = step();
  EXPECT_TRUE(outcome.cam_degraded);
  EXPECT_GT(camera_dropout.out_v, 0.0);
  EXPECT_LT(camera_dropout.out_v, 1.5);
  EXPECT_NEAR(camera_dropout.out_w / camera_dropout.out_v, 1.0 / 3.0, 1e-12);

  inputAt(10.5, -1.0, 0.7);
  const auto lidar_dropout = step();
  EXPECT_TRUE(outcome.lidar_stale);
  EXPECT_GT(lidar_dropout.out_v, 0.0);
  EXPECT_LT(lidar_dropout.out_v, 1.5);
  const double previous_radius = outcome.effective_radius_m;
  inputAt(10.6, -1.0, 1.5);
  EXPECT_EQ(step().state, SafetyState::kStopCollision);
  EXPECT_LT(outcome.effective_radius_m, previous_radius);
  inputAt(10.7, -1.0, 1.61);
  EXPECT_EQ(step().reason, "lidar_or_source_status_missing");
}

TEST_F(EnvelopeSafety, SuddenObstacleUsesMeasuredSpeedAndRetainsIndependentVeto)
{
  inputAt(20.0, 4.0);
  EXPECT_DOUBLE_EQ(step().out_v, 1.5);
  inputAt(20.1, 1.65);
  in.body.speed_mps = 1.5;
  const auto over_limit = step();
  EXPECT_EQ(over_limit.state, SafetyState::kStopCollision);
  EXPECT_EQ(over_limit.reason, "braking_envelope_stop");
  EXPECT_DOUBLE_EQ(over_limit.out_v, 0.0);
  EXPECT_DOUBLE_EQ(over_limit.out_w, 0.0);

  in.body.speed_mps = 0.0;
  inputAt(20.2, 4.0);
  frames.back().points.push_back({0.8, 0.0});
  EXPECT_EQ(step().reason, "lidar_braking_sweep");
  in.map_valid_flag = false;
  EXPECT_EQ(step().state, SafetyState::kMapInvalid);
}

TEST_F(EnvelopeSafety, LegacyArmRetainsFixedDegradedCaps)
{
  cfg.braking_envelope.enabled = false;
  inputAt(30.0, 1.9, 0.0, false);
  EXPECT_DOUBLE_EQ(step().out_v, cfg.camera_stale_cap_mps);
  inputAt(30.5, -1.0);
  EXPECT_DOUBLE_EQ(step().out_v, cfg.lidar_stale_cap_mps);
}

TEST_F(EnvelopeSafety, SimulationAblationsKeepInputAndPermitChecks)
{
  cfg.braking_envelope.enabled = false;
  cfg.simulation_skip_map_release = true;
  in.has_command = false;
  EXPECT_EQ(step().state, SafetyState::kNoCommand);
  in.has_command = true;
  in.has_map = false;
  EXPECT_EQ(step().state, SafetyState::kMapMissing);
  in.has_map = true;
  in.map_valid_flag = false;
  EXPECT_EQ(step().state, SafetyState::kMapInvalid);
  in.map_valid_flag = true;
  auto params = policy.params();
  params.permit_require = true;
  policy.setParams(params);
  EXPECT_EQ(step().state, SafetyState::kNoPermit);
}

TEST_F(EnvelopeSafety, SimulationAblationsSkipOnlyTheirSelectedGeometry)
{
  cfg.braking_envelope.enabled = false;
  inputAt(1.0, 6.0);
  frames.back().points = {{0.7, 0.1}};
  cfg.simulation_skip_map_release = true;
  EXPECT_EQ(step().reason, "lidar_braking_sweep");
  cfg.simulation_skip_map_release = false;
  cfg.simulation_skip_lidar_veto = true;
  EXPECT_EQ(step().state, SafetyState::kPass);
  std::fill(grid.begin(), grid.end(), 100);
  EXPECT_FALSE(isDrivingState(step().state));
}

TEST_F(EnvelopeSafety, RecordedEnvelopeInputsReplayExactly)
{
  const auto path = std::filesystem::path(testing::TempDir()) / "agc-braking-envelope-trace.jsonl";
  {
    SafetyTraceWriter writer(path.string(), policy.params(), cfg);
    inputAt(40.0, 1.65);
    frames.back().sensor_origin.x = 0.1;
    const auto limited = step();
    ASSERT_EQ(limited.reason, "braking_envelope_speed_cap");
    EXPECT_TRUE(writer.write(in, ds, source, frames, limited, outcome, 20.0));
    inputAt(40.1, 1.65);
    in.body.speed_mps = 1.5;
    const auto stopped = step();
    EXPECT_EQ(stopped.reason, "braking_envelope_stop");
    EXPECT_TRUE(writer.write(in, ds, source, frames, stopped, outcome, 20.0));

    inputAt(40.2, 4.0);
    in.command.v = in.command.w = 0.0;
    in.body.vx_mps = 0.0;
    in.body.vy_mps = -1.0;
    in.body.wz_radps = 0.0;
    in.body.speed_mps = 1.0;
    frames.back().points.push_back({0.0, -0.90});
    const auto coast = step();
    EXPECT_EQ(coast.reason, "lidar_braking_sweep");
    EXPECT_DOUBLE_EQ(coast.out_v, 0.0);
    EXPECT_DOUBLE_EQ(coast.out_w, 0.0);
    EXPECT_TRUE(writer.write(in, ds, source, frames, coast, outcome, 20.0));
  }
  const auto report = replay::runTraceFile(path.string());
  std::filesystem::remove(path);
  EXPECT_TRUE(report.passed()) << report.error;
  EXPECT_EQ(report.matched, 3);
}

}  // namespace
}  // namespace agc_ground
