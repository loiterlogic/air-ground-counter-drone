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

TEST_F(EnvelopeSafety, NarrowCorridorDirectionalCruisesWhileIsotropicStalls)
{
  // Build a 2.30 m wide straight corridor (y = +/- 1.15 m walls) in a 10x10 m, 0.1 m grid.
  for (int gy = 0; gy < 100; ++gy) {
    const double cy = -5.0 + (gy + 0.5) * 0.1;
    if (std::abs(cy) >= 1.20) {
      for (int gx = 0; gx < 100; ++gx) {
        grid[static_cast<size_t>(gy) * 100 + static_cast<size_t>(gx)] = 100;
      }
    }
  }
  // Construct matching 72-sector LiDAR visibility: corridor walls at y = +/- 1.15 m, open x.
  std::array<double, PolarFreeProfile::kSectors> sectors{};
  for (size_t k = 0; k < PolarFreeProfile::kSectors; ++k) {
    const double ang = -PolarFreeProfile::kPi +
      (static_cast<double>(k) + 0.5) * PolarFreeProfile::kSectorWidth;
    const double abs_sin = std::abs(std::sin(ang));
    sectors[k] = abs_sin > 1e-3 ? std::min(10.0, 1.15 / abs_sin) : 10.0;
  }

  in.command = {1.5, 0.0, true, true, true, 0.0};
  in.body = {0.0, 0.0, 0.0, true, true, 0.0, 0.0};
  cfg.braking_envelope.obstacle_speed_mps = 0.5;
  cfg.braking_envelope.period_s = 0.10;
  cfg.braking_envelope.margin_m = 0.20;

  // Isotropic arm stalls or crawls in a 2.30 m corridor.
  cfg.braking_envelope.mode = BrakingEnvelopeMode::kIsotropic;
  inputAt(50.0, 1.15);
  frames.back().visible_sector_radii_m = sectors;
  const auto iso = step();
  EXPECT_LT(iso.out_v, 0.5);

  // Directional arm cruises at full 1.5 m/s through the exact same 2.30 m corridor.
  policy.reset();
  frames.clear();
  cfg.braking_envelope.mode = BrakingEnvelopeMode::kDirectional;
  inputAt(51.0, 1.15);
  frames.back().visible_sector_radii_m = sectors;
  const auto dir = step();
  EXPECT_EQ(dir.state, SafetyState::kPass);
  EXPECT_DOUBLE_EQ(dir.out_v, 1.5);
  EXPECT_DOUBLE_EQ(outcome.envelope_speed_mps, 1.5);
}

TEST_F(EnvelopeSafety, ObliqueDynamicCutInIsStrictlyBoundedByDirectionalTube)
{
  // Place an oblique pillar at (1.5, 0.70) in map and LiDAR, which threatens a 1.5 m/s pass
  // under adversarial u = 0.5 m/s (lateral clearance 0.70 - 0.285 = 0.415 < u*T_stop + m).
  for (int gy = 56; gy <= 58; ++gy) {
    for (int gx = 64; gx <= 66; ++gx) {
      grid[static_cast<size_t>(gy) * 100 + static_cast<size_t>(gx)] = 100;
    }
  }
  cfg.braking_envelope.mode = BrakingEnvelopeMode::kDirectional;
  cfg.braking_envelope.obstacle_speed_mps = 0.5;
  cfg.braking_envelope.period_s = 0.10;
  cfg.braking_envelope.margin_m = 0.20;

  in.command = {1.5, 0.0, true, true, true, 0.0};
  in.body = {0.0, 0.0, 0.0, true, true, 0.0, 0.0};
  inputAt(60.0, 6.0);
  const auto d = step();
  EXPECT_TRUE(isDrivingState(d.state));
  EXPECT_GT(d.out_v, 0.0);
  EXPECT_LT(d.out_v, 1.5);
  EXPECT_EQ(d.reason, "braking_envelope_speed_cap");

  // Verify the released speed strictly preserves >= margin_m against an adversarial obstacle
  // charging directly from the nearest occupied cell edge (1.40, 0.60) at speed u = 0.5 m/s.
  const double v = d.out_v;
  const double tau = policy.params().t_react + cfg.braking_envelope.period_s;
  const double a = policy.params().a_brake;
  const double t_stop = tau + v / a;
  const Point2 obs{1.40, 0.60};
  for (int i = 0; i <= 50; ++i) {
    const double t = t_stop * i / 50.0;
    const double braking = std::max(0.0, t - tau);
    const double x_t = v * t - 0.5 * a * braking * braking;
    const FootprintPose pose{{x_t, 0.0}, 1.0, 0.0};
    const double fp_dist = distanceToFootprint(
      obs, pose, policy.params().footprint_half_length, policy.params().footprint_half_width);
    EXPECT_GE(fp_dist - cfg.braking_envelope.obstacle_speed_mps * t,
      cfg.braking_envelope.margin_m - 1e-2);
  }
}

TEST_F(EnvelopeSafety, TurningArcProtectsCornerSweepAgainstInsidePillar)
{
  // Place a pillar at (1.15, 1.05) — clear when driving straight, inside the left-turn arc.
  for (int gy = 60; gy <= 62; ++gy) {
    for (int gx = 61; gx <= 63; ++gx) {
      grid[static_cast<size_t>(gy) * 100 + static_cast<size_t>(gx)] = 100;
    }
  }
  cfg.braking_envelope.mode = BrakingEnvelopeMode::kDirectional;
  cfg.braking_envelope.obstacle_speed_mps = 0.5;
  cfg.braking_envelope.period_s = 0.10;

  in.body = {0.0, 0.0, 0.0, true, true, 0.0, 0.0};
  in.command = {1.5, 0.0, true, true, true, 0.0};
  inputAt(70.0, 6.0);
  (void)step();
  const double straight_cap = outcome.envelope_speed_mps;

  policy.reset();
  frames.clear();
  in.command = {1.5, 1.4, true, true, true, 0.0};
  inputAt(71.0, 6.0);
  (void)step();
  const double turning_cap = outcome.envelope_speed_mps;

  EXPECT_GT(straight_cap, turning_cap + 0.2);
  EXPECT_GT(turning_cap, 0.0);
}

TEST_F(EnvelopeSafety, DirectionalMapCheckDoesNotExtendAnObliqueWallPastItsCells)
{
  // 743020/ugv_only at 70.152 s. The south face of the wall ends to the left
  // of the UGV. The map's polar reduction extends its near corner into the
  // clear swept tube, even though a slow arc fits the measured grid.
  grid.assign(24 * 24, 0);
  in.map = {grid.data(), 24, 24, 0.5, -5.2, -5.083, true, 0.0};
  std::fill_n(grid.begin() + 12 * 24, 10, 100);
  std::fill_n(grid.begin() + 13 * 24, 10, 100);
  cfg.safety_mode = SafetyMode::kEnvelopeDirectional;
  cfg.braking_envelope.mode = BrakingEnvelopeMode::kDirectional;
  cfg.braking_envelope.period_s = 0.10;
  cfg.expect_overhead_source = false;
  in.body.yaw = 0.1741;
  in.body.speed_mps = 0.000073;
  in.body.vx_mps = -in.body.speed_mps;
  in.command.v = 0.8068;
  in.command.w = 0.3637;
  inputAt(70.152, 4.0, -1.0, false);
  in.body.stamp_s = 70.104;
  in.map.stamp_s = 70.0;
  ds.map_stamp_ns = source.stamp_ns = 70000000000;
  source.lidar_age_s = 0.10;

  const auto decision = step();
  EXPECT_GE(decision.out_v, 0.3);
  EXPECT_NEAR(decision.out_w, decision.out_v * in.command.w / in.command.v, 1e-12);

  cfg.braking_envelope.refine_map_cells = false;
  const auto unrefined = step();
  EXPECT_LT(unrefined.out_v, decision.out_v);
  EXPECT_EQ(unrefined.reason, "braking_envelope_speed_cap");
  cfg.braking_envelope.refine_map_cells = true;

  // Strong map evidence cannot overrule a restricted independent laser profile.
  frames.back().visible_radius_m = 0.5;
  EXPECT_EQ(step().reason, "braking_envelope_stop");
  frames.back().visible_radius_m = 4.0;

  // A cell directly ahead intersects the inflated footprint, even at rest.
  grid[10 * 24 + 11] = -1;
  EXPECT_EQ(step().reason, "braking_envelope_stop");
  grid[10 * 24 + 11] = 100;
  EXPECT_EQ(step().reason, "braking_envelope_stop");
}

TEST_F(EnvelopeSafety, RearUnknownCellClearedByPassiveSafetyAndBlocksReverse)
{
  // Replicate real navigation trace t=27.452: isolated unknown cell (-1) at (-0.95, 0.25)
  // with 2 Hz map age 0.35 s (tau ~ 0.63 s -> u*tau + m ~ 0.52 m > 0.396 m rear bumper gap).
  grid[52 * 100 + 40] = -1;

  cfg.braking_envelope.obstacle_speed_mps = 0.5;
  cfg.braking_envelope.period_s = 0.10;
  cfg.braking_envelope.margin_m = 0.20;
  in.body = {0.0, 0.0, 0.0, true, true, 0.0, 0.8};
  in.command = {1.0, 0.0, true, true, true, 0.0};

  auto inputWithMapAge = [&](double now_s) {
      inputAt(now_s, 5.0);
      in.map.stamp_s = now_s - 0.35;
      ds.map_stamp_ns = static_cast<int64_t>(std::llround(in.map.stamp_s * 1e9));
      source.stamp_ns = ds.map_stamp_ns;
    };

  // Isotropic stops hard because rear unknown cell collapses effective radius.
  cfg.braking_envelope.mode = BrakingEnvelopeMode::kIsotropic;
  inputWithMapAge(80.0);
  const auto iso = step();
  EXPECT_EQ(iso.state, SafetyState::kStopCollision);

  // Directional with passive rear clip drives smoothly at full commanded speed (even from v=0).
  policy.reset();
  frames.clear();
  cfg.braking_envelope.mode = BrakingEnvelopeMode::kDirectional;
  cfg.braking_envelope.rear_passive_clip = true;
  in.body.speed_mps = 0.0;
  inputWithMapAge(81.0);
  const auto dir_start = step();
  EXPECT_EQ(dir_start.state, SafetyState::kPass);
  EXPECT_DOUBLE_EQ(dir_start.out_v, 1.0);

  // Disabling rear_passive_clip (ablation) catches the rear unknown cell under u*tau + m > 0.396.
  policy.reset();
  frames.clear();
  cfg.braking_envelope.rear_passive_clip = false;
  inputWithMapAge(82.0);
  const auto dir_unclipped = step();
  EXPECT_EQ(dir_unclipped.state, SafetyState::kStopCollision);

  // Commanding REVERSE with rear_passive_clip=true flips the passive plane backward and stops!
  policy.reset();
  frames.clear();
  cfg.braking_envelope.rear_passive_clip = true;
  in.command = {-1.0, 0.0, true, true, true, 0.0};
  inputWithMapAge(83.0);
  const auto dir_rev = step();
  EXPECT_EQ(dir_rev.state, SafetyState::kStopCollision);
}

TEST_F(EnvelopeSafety, DecoupledOneStepForwardInvarianceAndTrackingErrorInBothModes)
{
  for (const auto mode : {BrakingEnvelopeMode::kIsotropic, BrakingEnvelopeMode::kDirectional}) {
    policy.reset();
    frames.clear();
    cfg.braking_envelope.mode = mode;
    cfg.braking_envelope.obstacle_speed_mps = 0.5;
    cfg.braking_envelope.period_s = 0.10;
    cfg.braking_envelope.margin_m = 0.20;
    cfg.braking_envelope.tracking_speed_error_mps = 0.04;

    in.body = {0.0, 0.0, 0.0, true, true, 0.0, 0.0};
    in.command = {1.5, 0.0, true, true, true, 0.0};
    const double test_radius = 1.50;
    inputAt(90.0, test_radius);
    const auto probe = step();
    ASSERT_TRUE(isDrivingState(probe.state));
    const double v_cmd = outcome.envelope_speed_mps;
    const double v_hold = outcome.envelope_release_speed_mps;
    const double v_stop = outcome.envelope_stop_speed_mps;
    ASSERT_GT(v_cmd, 0.1);
    ASSERT_NEAR(v_hold - v_cmd, 0.04, 1e-9);
    ASSERT_LT(v_stop, 1.5);
    ASSERT_GT(v_stop, v_hold + 0.05);

    // Tracking overshoot within eps_v (v_cmd < v_body <= v_hold) must NOT chatter-stop.
    in.body.speed_mps = v_cmd + 0.03;
    inputAt(90.05, test_radius);
    const auto smooth = step();
    EXPECT_TRUE(isDrivingState(smooth.state));
    EXPECT_EQ(smooth.reason, "braking_envelope_speed_cap");
    EXPECT_NEAR(smooth.out_v, v_cmd, 1e-9);

    // Exceeding one-step release gate v_hold (even while still <= v_stop) MUST trigger
    // immediate fail-closed braking to preserve discrete-time forward invariance.
    in.body.speed_mps = v_hold + 0.02;
    ASSERT_LT(in.body.speed_mps, v_stop);
    inputAt(90.10, test_radius);
    const auto stop = step();
    EXPECT_EQ(stop.state, SafetyState::kStopCollision);
    EXPECT_EQ(stop.reason, "braking_envelope_stop");
    EXPECT_DOUBLE_EQ(stop.out_v, 0.0);

    // Increasing eps_v strictly reduces v_cmd while leaving v_hold and v_stop unchanged.
    cfg.braking_envelope.tracking_speed_error_mps = 0.09;
    in.body.speed_mps = 0.0;
    inputAt(90.15, test_radius);
    (void)step();
    EXPECT_NEAR(outcome.envelope_stop_speed_mps, v_stop, 1e-9);
    EXPECT_NEAR(outcome.envelope_release_speed_mps, v_hold, 1e-9);
    EXPECT_NEAR(outcome.envelope_speed_mps, std::max(0.0, v_hold - 0.09), 1e-9);
  }
}

TEST_F(EnvelopeSafety, TightCurvatureCommandPreservesMonotonicityAndStraightCoasting)
{
  cfg.braking_envelope.mode = BrakingEnvelopeMode::kDirectional;
  cfg.braking_envelope.obstacle_speed_mps = 0.5;
  cfg.braking_envelope.period_s = 0.10;
  cfg.braking_envelope.tracking_speed_error_mps = 0.0;

  // Car is coasting straight at 0.8 m/s in open space while planner requests a tight turn
  // (v=0.15, w=1.8 -> kappa=12 rad/m, w_cap/|kappa|=0.167 m/s < 0.8 m/s).
  // Current straight motion must NOT falsely stop because of the new curvature's speed cap.
  in.body = {0.0, 0.0, 0.0, true, true, 0.0, 0.8};
  in.body.vx_mps = 0.8;
  in.body.wz_radps = 0.0;
  in.command = {0.15, 1.8, true, true, true, 0.0};
  inputAt(95.0, 5.0);
  const auto turn_cmd = step();
  EXPECT_TRUE(isDrivingState(turn_cmd.state));
  EXPECT_NEAR(turn_cmd.out_v, 0.15, 1e-9);
  EXPECT_LE(outcome.envelope_release_speed_mps, policy.params().w_cap / 12.0 + 1e-9);
}

TEST_F(EnvelopeSafety, ZeroMarginRearFootprintOverlapIsCaughtFailClosed)
{
  // With body_age = 0 (pose_uncertainty = 0) and straight motion (chord_margin = 0),
  // body_margin_m == 0.0. An unobserved LiDAR sector (r_k = 0.0) or an obstacle overlapping
  // the rear footprint MUST still fail closed (never slip through `0.0 < 0.0`).
  DirectionalEnvelopeQuery q;
  q.body_x = 0.0;
  q.body_y = 0.0;
  q.body_yaw = 0.0;
  q.margin_m = 0.20;
  q.pose_uncertainty_m = 0.0;
  q.obstacle_speed_mps = 0.5;
  q.rear_passive_clip = true;

  auto profile = PolarFreeProfile::uniform({0.0, 0.0}, 5.0);
  // Set pure rear sector (pi rad -> sector 0) to 0.0 (unobserved blind sector touching chassis).
  profile.radii[0] = 0.0;
  const auto tube = buildTranslationBrakingTube(q, 0.30, 1.0, 1.0, 0.0);
  EXPECT_FALSE(tubeContainedInProfile(tube, profile));

  // Set pure rear sector to 0.30 m (< half_length 0.5037 m, overlapping rear half of chassis).
  profile.radii[0] = 0.30;
  EXPECT_FALSE(tubeContainedInProfile(tube, profile));

  // Set pure rear sector to 0.70 m (> half_length 0.5037 m, clear behind rear bumper).
  profile.radii[0] = 0.70;
  EXPECT_TRUE(tubeContainedInProfile(tube, profile));
}

TEST_F(EnvelopeSafety, DirectionalModeAllowsInPlaceRotationAndThrottlesUnderMapDelay)
{
  // 2.30 m corridor (walls at y = +/- 1.15 m).
  for (int gy = 0; gy < 100; ++gy) {
    const double cy = -5.0 + (gy + 0.5) * 0.1;
    if (std::abs(cy) >= 1.20) {
      for (int gx = 0; gx < 100; ++gx) {
        grid[static_cast<size_t>(gy) * 100 + static_cast<size_t>(gx)] = 100;
      }
    }
  }
  std::array<double, PolarFreeProfile::kSectors> sectors{};
  for (size_t k = 0; k < PolarFreeProfile::kSectors; ++k) {
    const double ang = -PolarFreeProfile::kPi +
      (static_cast<double>(k) + 0.5) * PolarFreeProfile::kSectorWidth;
    const double abs_sin = std::abs(std::sin(ang));
    sectors[k] = abs_sin > 1e-3 ? std::min(10.0, 1.15 / abs_sin) : 10.0;
  }

  cfg.braking_envelope.mode = BrakingEnvelopeMode::kDirectional;
  cfg.braking_envelope.obstacle_speed_mps = 0.5;
  cfg.braking_envelope.period_s = 0.10;

  // Pure in-place rotation succeeds in a 2.30 m corridor.
  in.body = {0.0, 0.0, 0.0, true, true, 0.0, 0.0};
  in.command = {0.0, 0.8, true, true, true, 0.0};
  inputAt(100.0, 1.15);
  frames.back().visible_sector_radii_m = sectors;
  const auto rot = step();
  EXPECT_TRUE(isDrivingState(rot.state));
  EXPECT_GT(rot.out_w, 0.0);

  // Under map delay (map_age = 1.0 s -> larger tau), directional envelope genuinely throttles speed.
  policy.reset();
  frames.clear();
  in.command = {1.5, 0.0, true, true, true, 0.0};
  inputAt(105.0, 1.15);
  frames.back().visible_sector_radii_m = sectors;
  const auto nominal = step();
  EXPECT_DOUBLE_EQ(nominal.out_v, 1.5);

  inputAt(105.1, 1.15);
  in.map.stamp_s = 104.1;  // 1.0 s map delay
  ds.map_stamp_ns = static_cast<int64_t>(std::llround(in.map.stamp_s * 1e9));
  source.stamp_ns = ds.map_stamp_ns;
  frames.back().visible_sector_radii_m = sectors;
  const auto delayed = step();
  EXPECT_LT(delayed.out_v, nominal.out_v);
}

TEST_F(EnvelopeSafety, DirectionalMapDelayContractsOnlyWhenTheBrakingTubeReachesAWall)
{
  cfg.safety_mode = SafetyMode::kEnvelopeDirectional;
  in.command = {1.5, 0.0, true, true, true, 0.0};

  const auto decideAt = [&](double now, double map_age, double wall_y) {
      for (int row = 0; row < 100; ++row) {
        const double y = -5.0 + (row + 0.5) * 0.1;
        std::fill_n(grid.begin() + row * 100, 100, std::abs(y) >= wall_y ? 100 : 0);
      }
      inputAt(now, 4.8);
      in.map.stamp_s = now - map_age;
      ds.map_stamp_ns = static_cast<int64_t>(std::llround(in.map.stamp_s * 1e9));
      source.stamp_ns = ds.map_stamp_ns;
      return step();
    };

  EXPECT_DOUBLE_EQ(decideAt(100.0, 0.0, 1.15).out_v, 1.5);
  const auto narrow_delayed = decideAt(100.1, 0.9, 1.15);
  EXPECT_EQ(narrow_delayed.reason, "braking_envelope_speed_cap");
  EXPECT_GT(narrow_delayed.out_v, 0.0);
  EXPECT_LT(narrow_delayed.out_v, 1.5);
  const auto wide_delayed = decideAt(100.2, 0.9, 2.50);
  EXPECT_EQ(wide_delayed.reason, "braking_envelope_pass");
  EXPECT_DOUBLE_EQ(wide_delayed.out_v, 1.5);
}

TEST_F(EnvelopeSafety, DirectionalRecordedTraceReplaysExactly)
{
  const auto path = std::filesystem::path(testing::TempDir()) / "agc-directional-envelope-trace.jsonl";
  cfg.braking_envelope.mode = BrakingEnvelopeMode::kDirectional;
  cfg.braking_envelope.tracking_speed_error_mps = 0.04;
  cfg.braking_envelope.obstacle_speed_mps = 0.5;
  cfg.braking_envelope.period_s = 0.10;

  std::array<double, PolarFreeProfile::kSectors> sectors{};
  for (size_t k = 0; k < PolarFreeProfile::kSectors; ++k) {
    const double ang = -PolarFreeProfile::kPi +
      (static_cast<double>(k) + 0.5) * PolarFreeProfile::kSectorWidth;
    sectors[k] = std::abs(ang) < 0.5 ? 2.1 : 1.15;
  }

  {
    SafetyTraceWriter writer(path.string(), policy.params(), cfg);
    in.command = {1.5, 0.2, true, true, true, 0.0};
    inputAt(120.0, 1.15);
    frames.back().sensor_origin = {-0.1, 0.05};
    frames.back().visible_sector_radii_m = sectors;
    const auto capped = step();
    ASSERT_TRUE(isDrivingState(capped.state));
    ASSERT_EQ(capped.reason, "braking_envelope_speed_cap");
    EXPECT_TRUE(writer.write(in, ds, source, frames, capped, outcome, 20.0));

    inputAt(120.05, 1.15);
    in.body.speed_mps = outcome.envelope_speed_mps + 0.02;
    frames.back().sensor_origin = {-0.1, 0.05};
    frames.back().visible_sector_radii_m = sectors;
    const auto smooth = step();
    EXPECT_TRUE(isDrivingState(smooth.state));
    EXPECT_TRUE(writer.write(in, ds, source, frames, smooth, outcome, 20.0));

    inputAt(120.10, 1.15);
    in.body.speed_mps = outcome.envelope_stop_speed_mps + 0.10;
    frames.back().sensor_origin = {-0.1, 0.05};
    frames.back().visible_sector_radii_m = sectors;
    const auto stopped = step();
    EXPECT_EQ(stopped.reason, "braking_envelope_stop");
    EXPECT_TRUE(writer.write(in, ds, source, frames, stopped, outcome, 20.0));
  }

  const auto report = replay::runTraceFile(path.string());
  std::filesystem::remove(path);
  EXPECT_TRUE(report.passed()) << report.error;
  EXPECT_EQ(report.matched, 3);
}

TEST_F(EnvelopeSafety, ConfiguredUgvOnlyAvoidsCameraFaultCapAndStillFailCloses)
{
  cfg.braking_envelope.enabled = false;
  cfg.safety_mode = SafetyMode::kFixed;
  cfg.expect_overhead_source = false;
  cfg.expect_lidar_source = true;

  inputAt(130.0, 5.0);
  source.cam_valid = false;
  source.lidar_valid = true;
  source.cam_age_s = -1.0;
  source.lidar_age_s = 0.04;
  source.mode = static_cast<uint8_t>(MapSourceMode::kLidarOnly);

  const auto pass = step();
  EXPECT_EQ(pass.state, SafetyState::kPass);
  EXPECT_DOUBLE_EQ(pass.out_v, 1.5);
  EXPECT_FALSE(outcome.cam_degraded);
  EXPECT_EQ(outcome.effective_mode, MapSourceMode::kLidarOnly);

  // Even when overhead camera is not expected, stale raw LiDAR with no camera MUST fail-closed.
  inputAt(130.4, 5.0);
  ds.last_lidar_stamp_s = 130.0;
  ds.lidar_rx_age_s = 0.45;
  source.cam_valid = false;
  source.lidar_valid = true;
  source.mode = static_cast<uint8_t>(MapSourceMode::kLidarOnly);
  const auto stop_fixed = step();
  EXPECT_EQ(stop_fixed.state, SafetyState::kStopCollision);
  EXPECT_EQ(stop_fixed.reason, "lidar_or_source_status_missing");
  EXPECT_DOUBLE_EQ(stop_fixed.out_v, 0.0);

  // Same fail-closed guarantee holds under CBF-QP mode.
  policy.reset();
  cfg.safety_mode = SafetyMode::kCbfQp;
  inputAt(131.0, 5.0);
  ds.last_lidar_stamp_s = 130.5;
  ds.lidar_rx_age_s = 0.55;
  source.cam_valid = false;
  source.lidar_valid = true;
  source.mode = static_cast<uint8_t>(MapSourceMode::kLidarOnly);
  const auto stop_cbf = step();
  EXPECT_EQ(stop_cbf.state, SafetyState::kStopCollision);
  EXPECT_EQ(stop_cbf.reason, "lidar_or_source_status_missing");
  EXPECT_DOUBLE_EQ(stop_cbf.out_v, 0.0);
}

TEST_F(EnvelopeSafety, ConfiguredCamOnlyPurgesDirectLidarAndStaysPureCamera)
{
  cfg.expect_overhead_source = true;
  cfg.expect_lidar_source = false;

  // 1) Fixed mode: configured CAM-only is NOT treated as degraded even with no raw LiDAR.
  cfg.braking_envelope.enabled = false;
  cfg.safety_mode = SafetyMode::kFixed;
  inputAt(140.0, 5.0);
  ds.last_lidar_stamp_s = -1.0;
  ds.lidar_rx_age_s = 99.0;
  source.cam_valid = true;
  source.lidar_valid = false;
  source.cam_age_s = 0.05;
  source.lidar_age_s = -1.0;
  source.mode = static_cast<uint8_t>(MapSourceMode::kCamOnly);
  const auto pass_fixed = step();
  EXPECT_EQ(pass_fixed.state, SafetyState::kPass);
  EXPECT_DOUBLE_EQ(pass_fixed.out_v, 1.5);
  EXPECT_FALSE(outcome.cam_degraded);
  EXPECT_FALSE(outcome.lidar_stale);
  EXPECT_TRUE(frames.empty());

  // 2) Envelope directional + CBF-QP: even if direct LiDAR points were injected,
  //    expect_lidar_source=false purges them so the arm consumes zero ground LiDAR.
  cfg.braking_envelope.enabled = true;
  cfg.braking_envelope.mode = BrakingEnvelopeMode::kDirectional;
  cfg.safety_mode = SafetyMode::kEnvelopeDirectional;
  inputAt(141.0, 5.0);
  frames.back().points.push_back({0.9, 0.0});  // Would trigger lidar_braking_sweep if leaked.
  frames.back().visible_radius_m = 0.7;
  source.cam_valid = true;
  source.lidar_valid = false;
  source.cam_age_s = 0.05;
  source.lidar_age_s = -1.0;
  source.mode = static_cast<uint8_t>(MapSourceMode::kCamOnly);
  const auto pass_env = step();
  EXPECT_EQ(pass_env.state, SafetyState::kPass);
  EXPECT_EQ(pass_env.reason, "braking_envelope_pass");
  EXPECT_DOUBLE_EQ(pass_env.out_v, 1.5);
  EXPECT_FALSE(outcome.lidar_stale);
  EXPECT_TRUE(frames.empty());

  cfg.braking_envelope.enabled = false;
  cfg.safety_mode = SafetyMode::kCbfQp;
  inputAt(141.1, 5.0);
  frames.back().points.push_back({0.7, 0.0});
  source.cam_valid = true;
  source.lidar_valid = false;
  source.mode = static_cast<uint8_t>(MapSourceMode::kCamOnly);
  const auto pass_cbf = step();
  EXPECT_EQ(pass_cbf.state, SafetyState::kPass);
  EXPECT_TRUE(frames.empty());

  // 3) Fail-closed preserved: losing camera (kInvalid) or drifting to kLidarOnly stops immediately.
  cfg.braking_envelope.enabled = true;
  cfg.safety_mode = SafetyMode::kEnvelopeDirectional;
  inputAt(142.0, 5.0);
  source.cam_valid = false;
  source.lidar_valid = false;
  source.mode = static_cast<uint8_t>(MapSourceMode::kInvalid);
  const auto stop_invalid = step();
  EXPECT_EQ(stop_invalid.state, SafetyState::kStopCollision);
  EXPECT_EQ(stop_invalid.reason, "lidar_or_source_status_missing");
  EXPECT_DOUBLE_EQ(stop_invalid.out_v, 0.0);

  inputAt(142.1, 5.0);
  source.cam_valid = false;
  source.lidar_valid = true;
  source.lidar_age_s = 0.05;
  source.mode = static_cast<uint8_t>(MapSourceMode::kLidarOnly);
  const auto stop_drift = step();
  EXPECT_EQ(stop_drift.state, SafetyState::kStopCollision);
  EXPECT_EQ(stop_drift.reason, "lidar_or_source_status_missing");
  EXPECT_DOUBLE_EQ(stop_drift.out_v, 0.0);
}

TEST_F(EnvelopeSafety, SingleSourceExpectationTraceReplaysExactly)
{
  const auto path = std::filesystem::path(testing::TempDir()) / "agc-single-source-trace.jsonl";
  cfg.braking_envelope.enabled = false;
  cfg.safety_mode = SafetyMode::kFixed;
  cfg.expect_overhead_source = false;
  cfg.expect_lidar_source = true;

  {
    SafetyTraceWriter writer(path.string(), policy.params(), cfg);
    inputAt(150.0, 5.0);
    source.cam_valid = false;
    source.lidar_valid = true;
    source.cam_age_s = -1.0;
    source.lidar_age_s = 0.04;
    source.mode = static_cast<uint8_t>(MapSourceMode::kLidarOnly);
    const auto pass = step();
    ASSERT_DOUBLE_EQ(pass.out_v, 1.5);
    ASSERT_FALSE(outcome.cam_degraded);
    EXPECT_TRUE(writer.write(in, ds, source, frames, pass, outcome, 20.0));
  }

  const auto report = replay::runTraceFile(path.string());
  std::filesystem::remove(path);
  EXPECT_TRUE(report.passed()) << report.error;
  EXPECT_EQ(report.matched, 1);

  // Symmetric CAM-only directional envelope trace with zero direct LiDAR frames.
  const auto cam_path =
    std::filesystem::path(testing::TempDir()) / "agc-cam-only-trace.jsonl";
  cfg.braking_envelope.enabled = true;
  cfg.braking_envelope.mode = BrakingEnvelopeMode::kDirectional;
  cfg.safety_mode = SafetyMode::kEnvelopeDirectional;
  cfg.expect_overhead_source = true;
  cfg.expect_lidar_source = false;
  {
    SafetyTraceWriter writer(cam_path.string(), policy.params(), cfg);
    inputAt(160.0, 5.0);
    frames.clear();
    ds.last_lidar_stamp_s = -1.0;
    ds.lidar_rx_age_s = 99.0;
    source.cam_valid = true;
    source.lidar_valid = false;
    source.cam_age_s = 0.05;
    source.lidar_age_s = -1.0;
    source.mode = static_cast<uint8_t>(MapSourceMode::kCamOnly);
    const auto pass = step();
    ASSERT_EQ(pass.state, SafetyState::kPass);
    ASSERT_DOUBLE_EQ(pass.out_v, 1.5);
    ASSERT_FALSE(outcome.lidar_stale);
    ASSERT_TRUE(frames.empty());
    EXPECT_TRUE(writer.write(in, ds, source, frames, pass, outcome, 20.0));
  }
  const auto cam_report = replay::runTraceFile(cam_path.string());
  std::filesystem::remove(cam_path);
  EXPECT_TRUE(cam_report.passed()) << cam_report.error;
  EXPECT_EQ(cam_report.matched, 1);
}

TEST_F(EnvelopeSafety, StandaloneDirectionalModeAvoidsLegacyDeadlockAndDoubleInflationOn99Halo)
{
  // Reproduces the sparse_map geometry observed in ugv_only @ t=99.5s:
  // physical pillar (100) at y=+1.75m, inscribed inflation ring (99) at y=+1.15..1.55m,
  // soft cost band (5/44) at y=+0.75..1.05m, and opposite pillar (100) at y=-1.75m.
  for (int gy = 0; gy < 100; ++gy) {
    const double cy = -5.0 + (gy + 0.5) * 0.1;
    for (int gx = 0; gx < 100; ++gx) {
      const double cx = -5.0 + (gx + 0.5) * 0.1;
      const double d_top = std::hypot(cx - 1.0, cy - 1.75);
      const double d_bot = std::hypot(cx - 1.0, cy + 1.75);
      const double d = std::min(d_top, d_bot);
      int8_t val = 0;
      if (d <= 0.30) {val = 100;}
      else if (d <= 0.90) {val = 99;}
      else if (d <= 1.30) {val = 44;}
      grid[static_cast<size_t>(gy) * 100 + static_cast<size_t>(gx)] = val;
    }
  }

  cfg.safety_mode = SafetyMode::kEnvelopeDirectional;
  cfg.braking_envelope.enabled = true;
  cfg.braking_envelope.mode = BrakingEnvelopeMode::kDirectional;
  cfg.braking_envelope.obstacle_speed_mps = 0.50;
  cfg.braking_envelope.period_s = 0.10;
  cfg.expect_overhead_source = false;
  cfg.expect_lidar_source = true;

  std::array<double, PolarFreeProfile::kSectors> sectors{};
  for (size_t k = 0; k < PolarFreeProfile::kSectors; ++k) {
    const double ang = -PolarFreeProfile::kPi +
      (static_cast<double>(k) + 0.5) * PolarFreeProfile::kSectorWidth;
    const double abs_sin = std::abs(std::sin(ang));
    sectors[k] = abs_sin > 1e-3 ? std::min(10.0, 1.45 / abs_sin) : 10.0;
  }

  in.body = {0.0, 0.0, 0.0, true, true, 0.0, 0.0};
  in.command = {1.5, 0.0, true, true, true, 0.0};
  // Even at worst-case 2 Hz map_age = 0.50 s, car passes cleanly without legacy SLOW/STOP_EMERGENCY.
  inputAt(160.5, 1.45);
  in.map.stamp_s = 160.0;
  ds.map_stamp_ns = 160000000000LL;
  source.stamp_ns = ds.map_stamp_ns;
  source.cam_valid = false;
  source.lidar_valid = true;
  source.mode = static_cast<uint8_t>(MapSourceMode::kLidarOnly);
  frames.back().visible_sector_radii_m = sectors;

  const auto pass = step();
  EXPECT_EQ(pass.state, SafetyState::kPass);
  EXPECT_EQ(pass.reason, "braking_envelope_pass");
  EXPECT_DOUBLE_EQ(pass.out_v, 1.5);
  EXPECT_FALSE(outcome.cam_degraded);

  // Unknown (-1) cell directly ahead within braking horizon MUST still throttle/stop.
  for (int gy = 48; gy <= 52; ++gy) {
    for (int gx = 62; gx <= 66; ++gx) {
      grid[static_cast<size_t>(gy) * 100 + static_cast<size_t>(gx)] = -1;
    }
  }
  inputAt(160.55, 1.45);
  in.map.stamp_s = 160.5;
  ds.map_stamp_ns = 160500000000LL;
  source.stamp_ns = ds.map_stamp_ns;
  source.cam_valid = false;
  source.lidar_valid = true;
  source.mode = static_cast<uint8_t>(MapSourceMode::kLidarOnly);
  frames.back().visible_sector_radii_m = sectors;
  const auto capped = step();
  EXPECT_LT(capped.out_v, 1.5);
  EXPECT_TRUE(capped.reason == "braking_envelope_speed_cap" ||
    capped.reason == "braking_envelope_stop");

  // Raw LiDAR point inside braking sweep MUST still trigger hard lidar_braking_sweep veto.
  inputAt(160.60, 1.45);
  in.map.stamp_s = 160.5;
  ds.map_stamp_ns = 160500000000LL;
  source.stamp_ns = ds.map_stamp_ns;
  source.cam_valid = false;
  source.lidar_valid = true;
  source.mode = static_cast<uint8_t>(MapSourceMode::kLidarOnly);
  frames.back().points.push_back({0.95, 0.0});
  const auto veto = step();
  EXPECT_EQ(veto.state, SafetyState::kStopCollision);
  EXPECT_EQ(veto.reason, "lidar_braking_sweep");
  EXPECT_DOUBLE_EQ(veto.out_v, 0.0);
}

TEST_F(EnvelopeSafety, StationaryKinematicPoseUncertaintyPreventsGridQuantizationDeadlock)
{
  cfg.safety_mode = SafetyMode::kEnvelopeDirectional;
  cfg.braking_envelope.enabled = true;
  cfg.braking_envelope.mode = BrakingEnvelopeMode::kDirectional;
  cfg.braking_envelope.margin_m = 0.20;
  cfg.braking_envelope.obstacle_speed_mps = 0.5;
  cfg.braking_envelope.period_s = 0.10;
  cfg.braking_envelope.refine_map_cells = true;

  // 0.5 m grid with a wall at x in [0.95, 1.45] -> footprint front at x = +0.5037
  // leaves ~0.446 m clearance: larger than margin + u*tau_cmd (~0.424 m) + kinematic
  // stationary uncertainty (~0.009 m), but smaller than + v_cap * body_age (~0.090 m).
  std::vector<int8_t> local_grid(24 * 24, 0);
  for (int gy = 0; gy < 24; ++gy) {
    local_grid[static_cast<size_t>(gy) * 24 + 14] = 100;  // x in [1.0, 1.5]
  }
  in.map = {local_grid.data(), 24, 24, 0.5, -6.0, -6.0, true, 0.0};
  in.body = {0.04, 0.0, 0.0, true, true, 0.0, 0.0};
  in.body.vx_mps = 0.0;
  in.body.vy_mps = 0.0;
  in.body.wz_radps = 0.0;
  in.command = {0.0, -1.2, true, true, true, 0.0};

  inputAt(170.06, 4.0);
  in.body.stamp_s = 170.00;  // body_age = 0.06 s (typical 20-30 Hz odom lag)
  in.map.stamp_s = 170.01;
  ds.map_stamp_ns = 170010000000LL;
  source.stamp_ns = ds.map_stamp_ns;
  source.cam_age_s = 0.08;
  source.lidar_age_s = 0.04;

  // Stationary vehicle rotating away from the wall must NOT lock up at (0, 0).
  const auto rot = step();
  EXPECT_TRUE(isDrivingState(rot.state)) << rot.reason;
  EXPECT_DOUBLE_EQ(rot.out_v, 0.0);
  EXPECT_LT(rot.out_w, -0.1);

  // Non-finite body speed must remain strictly fail-closed to full v_cap * body_age.
  in.body.speed_mps = std::numeric_limits<double>::quiet_NaN();
  inputAt(170.11, 4.0);
  in.body.stamp_s = 170.05;
  in.map.stamp_s = 170.06;
  ds.map_stamp_ns = 170060000000LL;
  source.stamp_ns = ds.map_stamp_ns;
  const auto unknown_speed = step();
  EXPECT_EQ(unknown_speed.state, SafetyState::kStopCollision);
  EXPECT_EQ(unknown_speed.reason, "braking_envelope_stop");
  EXPECT_DOUBLE_EQ(unknown_speed.out_w, 0.0);
}

TEST_F(EnvelopeSafety, StationaryBlockedTranslationFallsBackToCertifiedInPlaceRotation)
{
  cfg.safety_mode = SafetyMode::kEnvelopeDirectional;
  cfg.braking_envelope.enabled = true;
  cfg.braking_envelope.mode = BrakingEnvelopeMode::kDirectional;
  cfg.braking_envelope.margin_m = 0.20;
  cfg.braking_envelope.obstacle_speed_mps = 0.5;
  cfg.braking_envelope.period_s = 0.10;
  cfg.braking_envelope.refine_map_cells = true;

  // Obstacle block directly ahead (x in [1.0, 1.5], y in [-0.5, 0.5]):
  // forward clearance from nose (+0.5037) is ~0.496 m; margin + u*tau_cmd (~0.37 m) leaves
  // enough room to rotate away safely, while a steep curved command with high tracking error
  // or blocked forward arc falls back to certified in-place rotation (v = 0, w != 0).
  std::vector<int8_t> local_grid(24 * 24, 0);
  for (int gy = 11; gy <= 12; ++gy) {
    local_grid[static_cast<size_t>(gy) * 24 + 14] = 100;  // x in [1.0, 1.5], y in [-0.5, 0.5]
  }
  in.map = {local_grid.data(), 24, 24, 0.5, -6.0, -6.0, true, 0.0};
  in.body = {0.0, 0.0, 0.0, true, true, 0.0, 0.0};
  in.body.vx_mps = 0.0;
  in.body.vy_mps = 0.0;
  in.body.wz_radps = 0.0;
  // Require eps_v > v_hold_cmd so forward translation is blocked while pure rotation is certified.
  cfg.braking_envelope.tracking_speed_error_mps = 1.0;
  in.command = {1.0, -0.8, true, true, true, 0.0};

  inputAt(180.02, 4.0);
  in.body.stamp_s = 180.00;
  in.map.stamp_s = 180.00;
  ds.map_stamp_ns = 180000000000LL;
  source.stamp_ns = ds.map_stamp_ns;
  source.cam_age_s = 0.05;
  source.lidar_age_s = 0.02;

  const auto fallback = step();
  EXPECT_EQ(fallback.state, SafetyState::kSlow);
  EXPECT_EQ(fallback.reason, "braking_envelope_speed_cap");
  EXPECT_DOUBLE_EQ(fallback.out_v, 0.0);
  EXPECT_LT(fallback.out_w, -0.1);
  EXPECT_GE(fallback.out_w, -0.8);

  // If the obstacle intrudes into the 360-deg rotation envelope too, must still fail-closed.
  local_grid[12 * 24 + 13] = 100;  // x in [0.5, 1.0], y in [0.0, 0.5] -> touches nose
  inputAt(180.07, 4.0);
  in.body.stamp_s = 180.05;
  in.map.stamp_s = 180.05;
  ds.map_stamp_ns = 180050000000LL;
  source.stamp_ns = ds.map_stamp_ns;
  const auto blocked = step();
  EXPECT_EQ(blocked.state, SafetyState::kStopCollision);
  EXPECT_EQ(blocked.reason, "braking_envelope_stop");
  EXPECT_DOUBLE_EQ(blocked.out_v, 0.0);
  EXPECT_DOUBLE_EQ(blocked.out_w, 0.0);
}

}  // namespace
}  // namespace agc_ground
