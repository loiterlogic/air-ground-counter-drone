#include <gtest/gtest.h>

#include "agc_sim/step_controller_core.hpp"

namespace agc_sim
{
namespace
{

constexpr std::int64_t kMs = 1'000'000LL;
constexpr std::int64_t kSec = 1'000'000'000LL;

TEST(StepControllerCoreTest, ComputeStepPlanExactAndQuantized)
{
  // 100 ms / 4 ms = exact 25 steps, 0 drift
  const auto p100 = computeStepPlan(0, 0.1, 0.004);
  ASSERT_TRUE(p100.valid);
  EXPECT_EQ(p100.multi_step, 25u);
  EXPECT_EQ(p100.step_dt_ns, 100 * kMs);
  EXPECT_TRUE(p100.exact_multiple);
  EXPECT_EQ(p100.quantization_error_ns, 0);

  // Explicit multi_step overrides default_step_dt_s
  const auto p_explicit = computeStepPlan(10, 0.1, 0.004);
  ASSERT_TRUE(p_explicit.valid);
  EXPECT_EQ(p_explicit.multi_step, 10u);
  EXPECT_EQ(p_explicit.step_dt_ns, 40 * kMs);
  EXPECT_TRUE(p_explicit.exact_multiple);

  // Non-multiple 50 ms / 4 ms = 12.5 -> rounds cleanly to 13 steps (52 ms), reports quantization error
  const auto p50 = computeStepPlan(0, 0.05, 0.004);
  ASSERT_TRUE(p50.valid);
  EXPECT_EQ(p50.multi_step, 13u);
  EXPECT_EQ(p50.step_dt_ns, 52 * kMs);
  EXPECT_FALSE(p50.exact_multiple);
  EXPECT_EQ(p50.quantization_error_ns, 2 * kMs);

  // Rejects invalid physics_dt_s
  EXPECT_FALSE(computeStepPlan(0, 0.1, 0.0).valid);
  EXPECT_FALSE(computeStepPlan(0, -0.1, 0.004).valid);
}

TEST(StepControllerCoreTest, BarrierWaitsForClockAndFreshPipelineOutputs)
{
  StepControllerConfig cfg;
  cfg.physics_dt_s = 0.004;
  cfg.default_step_dt_s = 0.1;
  cfg.odom_max_lag_s = 0.05;
  cfg.scan_max_lag_s = 0.05;
  cfg.safety_max_lag_s = 0.075;

  StepControllerCore core(cfg);
  core.onClock(10 * kSec);
  core.onOdom(10 * kSec);
  core.onScan(10 * kSec);
  core.onSafety(10 * kSec);

  const auto plan = computeStepPlan(25, cfg.default_step_dt_s, cfg.physics_dt_s);
  const auto snap = core.beginStep(plan, /*wait_for_pipeline=*/ true);
  EXPECT_EQ(snap.target_sim_ns, 10 * kSec + 100 * kMs);

  // Clock advances halfway -> not ready
  core.onClock(10 * kSec + 50 * kMs);
  auto st = core.evaluateBarrier(snap);
  EXPECT_FALSE(st.clock_reached);
  EXPECT_FALSE(st.all_ready);

  // Clock reaches target, but downstream topics still have pre-step timestamps
  core.onClock(10 * kSec + 100 * kMs);
  st = core.evaluateBarrier(snap);
  EXPECT_TRUE(st.clock_reached);
  EXPECT_FALSE(st.odom_ready);
  EXPECT_FALSE(st.scan_ready);
  EXPECT_FALSE(st.safety_ready);
  EXPECT_FALSE(st.all_ready);

  // Downstream topics publish fresh post-step outputs within natural lag window
  core.onOdom(10 * kSec + 80 * kMs);
  core.onScan(10 * kSec + 90 * kMs);
  st = core.evaluateBarrier(snap);
  EXPECT_TRUE(st.odom_ready);
  EXPECT_TRUE(st.scan_ready);
  EXPECT_FALSE(st.safety_ready);
  EXPECT_FALSE(st.all_ready);

  core.onSafety(10 * kSec + 50 * kMs);  // 50 ms lag <= 75 ms safety_max_lag_s
  st = core.evaluateBarrier(snap);
  EXPECT_TRUE(st.safety_ready);
  EXPECT_TRUE(st.all_ready);
}

TEST(StepControllerCoreTest, SmallSubstepAllowsFreshUnchangedSlowTopic)
{
  StepControllerConfig cfg;
  cfg.odom_max_lag_s = 0.05;
  cfg.scan_max_lag_s = 0.05;
  cfg.safety_max_lag_s = 0.075;

  StepControllerCore core(cfg);
  core.onClock(5 * kSec);
  core.onOdom(5 * kSec);
  core.onScan(5 * kSec);
  core.onSafety(5 * kSec);

  // 20 ms substep (< 50 ms / 75 ms lag): previous 5.000s sample is still within 20 ms of 5.020s
  const auto plan = computeStepPlan(5, 0.02, 0.004);
  const auto snap = core.beginStep(plan, /*wait_for_pipeline=*/ true);
  core.onClock(5 * kSec + 20 * kMs);

  const auto st = core.evaluateBarrier(snap);
  EXPECT_TRUE(st.clock_reached);
  EXPECT_TRUE(st.odom_ready);
  EXPECT_TRUE(st.scan_ready);
  EXPECT_TRUE(st.safety_ready);
  EXPECT_TRUE(st.all_ready);
}

TEST(StepControllerCoreTest, ClockOnlyModeSkipsPipelineWait)
{
  StepControllerCore core;
  core.onClock(2 * kSec);
  const auto plan = computeStepPlan(10, 0.04, 0.004);
  const auto snap = core.beginStep(plan, /*wait_for_pipeline=*/ false);

  core.onClock(2 * kSec + 40 * kMs);
  const auto st = core.evaluateBarrier(snap);
  EXPECT_TRUE(st.clock_reached);
  EXPECT_FALSE(st.odom_ready);
  EXPECT_TRUE(st.all_ready);
}

TEST(StepControllerCoreTest, ClockRollbackResetsCachedTopicStamps)
{
  StepControllerCore core;
  core.onClock(20 * kSec);
  core.onOdom(20 * kSec);
  core.onScan(20 * kSec);
  core.onSafety(20 * kSec);

  const auto plan = computeStepPlan(25, 0.1, 0.004);
  const auto snap = core.beginStep(plan, true);

  // Simulation reset pulls clock back to 1.0 s
  EXPECT_TRUE(core.onClock(1 * kSec));
  EXPECT_EQ(core.rollbackCount(), 1u);

  const auto st = core.evaluateBarrier(snap);
  EXPECT_TRUE(st.rollback_detected);
  EXPECT_FALSE(st.all_ready);

  // Subsequent step after reset starts cleanly from new clock and requires fresh stamps
  const auto snap2 = core.beginStep(plan, true);
  core.onClock(1 * kSec + 100 * kMs);
  const auto st2 = core.evaluateBarrier(snap2);
  EXPECT_TRUE(st2.clock_reached);
  EXPECT_FALSE(st2.odom_ready);
  EXPECT_FALSE(st2.all_ready);
}

StepControllerConfig mapOnlyConfig()
{
  StepControllerConfig cfg;
  cfg.require_odom = cfg.require_scan = cfg.require_safety = false;
  cfg.require_map = true;
  return cfg;
}

TEST(StepControllerCoreTest, MapBarrierUsesNaturalCadenceAndRevokesOnInvalidity)
{
  StepControllerCore core(mapOnlyConfig());
  core.onClock(10 * kSec);
  core.onNavigationMap(-1, 10 * kSec, true);
  const auto plan = computeStepPlan(25, 0.1, 0.004);
  ASSERT_TRUE(core.mapReadyToPause());
  for (int i = 1; i <= 5; ++i) {
    const auto snap = core.beginStep(plan, true);
    core.onClock(10 * kSec + i * 100 * kMs);
    EXPECT_TRUE(core.evaluateBarrier(snap).all_ready);
  }
  EXPECT_FALSE(core.mapReadyToPause());
  const auto stale = core.beginStep(plan, true);
  core.onClock(stale.target_sim_ns);
  EXPECT_FALSE(core.evaluateBarrier(stale).map_ready);
  core.onNavigationMap(-1, 10 * kSec + 500 * kMs, true);
  EXPECT_TRUE(core.evaluateBarrier(stale).all_ready);
  core.onNavigationMap(-1, 10 * kSec + 500 * kMs, false);
  core.onNavigationMap(-1, 10 * kSec + 500 * kMs, true);  // replay of invalidated stamp
  EXPECT_FALSE(core.evaluateBarrier(stale).map_ready);
  core.onNavigationMap(-1, 0, true);  // no arrival-time fallback for maps
  EXPECT_FALSE(core.evaluateBarrier(stale).map_ready);
  core.onNavigationMap(-1, stale.target_sim_ns, true);
  EXPECT_TRUE(core.evaluateBarrier(stale).all_ready);
}

TEST(StepControllerCoreTest, FifthBeatNeedsCurrentEpochMapAtCadenceBoundary)
{
  constexpr auto start = 10 * kSec;
  auto cfg = mapOnlyConfig();
  cfg.map_max_lag_s = 0.49;
  StepControllerCore core(cfg);
  core.onClock(start);
  core.onResetEpoch(3);
  core.onNavigationMap(3, start, true);
  const auto plan = computeStepPlan(25, 0.1, 0.004);
  for (int beat = 1; beat <= 4; ++beat) {
    const auto snap = core.beginStep(plan, true);
    core.onClock(start + beat * 100 * kMs);
    ASSERT_TRUE(core.evaluateBarrier(snap).all_ready) << beat;
  }

  const auto fifth = core.beginStep(plan, true);
  core.onClock(start + 448 * kMs);
  core.onNavigationMap(3, core.currentSimNs(), true);  // early map cannot re-anchor
  core.onClock(fifth.target_sim_ns);
  EXPECT_TRUE(core.evaluateBarrier(fifth).clock_reached);
  core.onNavigationMap(3, start + 450 * kMs, true);  // fresh arrival; age alone would pass
  EXPECT_FALSE(core.evaluateBarrier(fifth).map_ready);
  core.onNavigationMap(2, fifth.target_sim_ns, true);
  EXPECT_FALSE(core.evaluateBarrier(fifth).map_ready);
  core.onNavigationMap(3, fifth.target_sim_ns, true);
  ASSERT_TRUE(core.evaluateBarrier(fifth).all_ready);  // no next clock needed
  EXPECT_EQ(core.currentSimNs(), fifth.target_sim_ns);

  for (int beat = 6; beat <= 9; ++beat) {
    const auto snap = core.beginStep(plan, true);
    core.onClock(start + beat * 100 * kMs);
    ASSERT_TRUE(core.evaluateBarrier(snap).all_ready) << beat;
  }
  const auto tenth = core.beginStep(plan, true);
  core.onClock(tenth.target_sim_ns);
  EXPECT_FALSE(core.evaluateBarrier(tenth).map_ready);
  core.onNavigationMap(3, tenth.target_sim_ns, true);
  EXPECT_TRUE(core.evaluateBarrier(tenth).all_ready);
}

TEST(StepControllerCoreTest, StrictProfileDoesNotHideUnalignedTimerGap)
{
  constexpr auto anchor = 10 * kSec;
  auto cfg = mapOnlyConfig();
  cfg.map_max_lag_s = 0.49;
  StepControllerCore core(cfg);
  const auto plan = computeStepPlan(25, 0.1, 0.004);
  core.onClock(anchor);
  core.onNavigationMap(-1, anchor, true);
  core.onClock(anchor + 92 * kMs);  // independent pause phase; fourth target is +492 ms
  for (int beat = 1; beat <= 4; ++beat) {
    const auto snap = core.beginStep(plan, true);
    core.onClock(snap.target_sim_ns);
    ASSERT_TRUE(core.evaluateBarrier(snap).clock_reached);
    EXPECT_EQ(core.evaluateBarrier(snap).all_ready, beat < 4) << beat;
  }
  EXPECT_EQ(core.currentSimNs(), anchor + 492 * kMs);
  // The 2 Hz producer cannot publish its next geometry at 492 ms while paused.
}

TEST(StepControllerCoreTest, StrictCadenceReanchorsOnlyAfterEpochChangeOrRewind)
{
  constexpr auto start = 10 * kSec;
  auto cfg = mapOnlyConfig();
  cfg.map_max_lag_s = 0.49;
  StepControllerCore core(cfg);
  const auto plan = computeStepPlan(25, 0.1, 0.004);
  core.onClock(start);
  core.onResetEpoch(3);

  const auto cold = core.beginStep(plan, true);
  core.onClock(cold.target_sim_ns);
  EXPECT_FALSE(core.evaluateBarrier(cold).map_ready);
  core.onNavigationMap(2, cold.target_sim_ns, true);
  EXPECT_FALSE(core.evaluateBarrier(cold).map_ready);
  core.onNavigationMap(3, cold.target_sim_ns, true);
  EXPECT_TRUE(core.evaluateBarrier(cold).all_ready);

  core.onClock(start + 500 * kMs);
  core.onResetEpoch(4);
  const auto after_epoch = core.beginStep(plan, true);
  core.onClock(start + 550 * kMs);
  core.onNavigationMap(4, core.currentSimNs(), true);
  core.onClock(after_epoch.target_sim_ns);
  EXPECT_TRUE(core.evaluateBarrier(after_epoch).all_ready);  // old 0.60 boundary discarded

  EXPECT_TRUE(core.onClock(kSec));
  const auto after_rewind = core.beginStep(plan, true);
  core.onNavigationMap(4, start + 550 * kMs, true);
  core.onNavigationMap(4, kSec, true);  // rewind floor is not a fresh stamp
  core.onClock(after_rewind.target_sim_ns);
  EXPECT_FALSE(core.evaluateBarrier(after_rewind).map_ready);
  core.onNavigationMap(4, after_rewind.target_sim_ns, true);
  EXPECT_TRUE(core.evaluateBarrier(after_rewind).all_ready);
}

TEST(StepControllerCoreTest, SameEpochRequiresFreshMapAfterClockRollback)
{
  StepControllerCore core(mapOnlyConfig());
  core.onClock(20 * kSec);
  core.onResetEpoch(3);
  core.onNavigationMap(3, 20 * kSec, true);
  const auto plan = computeStepPlan(25, 0.1, 0.004);
  const auto before = core.beginStep(plan, true);
  EXPECT_TRUE(core.onClock(2 * kSec));
  const auto after = core.beginStep(plan, true);
  core.onNavigationMap(3, 20 * kSec, true);  // delayed historical latched data
  core.onNavigationMap(3, 2 * kSec, true);  // at rewind floor
  core.onClock(after.target_sim_ns);
  EXPECT_FALSE(core.evaluateBarrier(after).map_ready);
  core.onNavigationMap(3, after.target_sim_ns, true);
  EXPECT_TRUE(core.evaluateBarrier(after).all_ready);
  core.onClock(20 * kSec + 100 * kMs);
  EXPECT_TRUE(core.evaluateBarrier(before).rollback_detected);
  EXPECT_FALSE(core.evaluateBarrier(before).all_ready);
}

TEST(StepControllerCoreTest, NavigationEpochAndResetEpochMayArriveInEitherOrder)
{
  StepControllerCore core(mapOnlyConfig());
  core.onClock(10 * kSec);
  core.onResetEpoch(2);
  core.onNavigationMap(2, 10 * kSec, true);
  const auto plan = computeStepPlan(25, 0.1, 0.004);
  const auto snap = core.beginStep(plan, true);
  core.onClock(snap.target_sim_ns);
  EXPECT_TRUE(core.evaluateBarrier(snap).map_ready);
  core.onResetEpoch(3);
  core.onNavigationMap(2, snap.target_sim_ns, true);
  EXPECT_FALSE(core.evaluateBarrier(snap).map_ready);
  core.onNavigationMap(3, snap.target_sim_ns, true);
  EXPECT_TRUE(core.evaluateBarrier(snap).all_ready);

  core.onClock(snap.target_sim_ns + 4 * kMs);
  core.onNavigationMap(4, core.currentSimNs(), true);
  EXPECT_FALSE(core.evaluateBarrier(snap).map_ready);
  core.onNavigationMap(3, core.currentSimNs(), true);
  EXPECT_FALSE(core.evaluateBarrier(snap).map_ready);
  core.onResetEpoch(4);
  EXPECT_TRUE(core.evaluateBarrier(snap).all_ready);
  core.onResetEpoch(3);  // delayed epoch notification cannot restore an older generation
  EXPECT_TRUE(core.evaluateBarrier(snap).all_ready);
}

TEST(StepControllerCoreTest, FutureMapDoesNotSatisfyBarrierAndClockOnlyCanBypass)
{
  StepControllerCore core(mapOnlyConfig());
  core.onClock(10 * kSec);
  const auto plan = computeStepPlan(25, 0.1, 0.004);
  const auto snap = core.beginStep(plan, false);
  core.onNavigationMap(-1, 30 * kSec, true);
  core.onClock(snap.target_sim_ns);
  core.onNavigationMap(-1, snap.target_sim_ns + 4 * kMs, true);
  EXPECT_FALSE(core.evaluateBarrier(snap).map_ready);
  EXPECT_TRUE(core.evaluateBarrier(snap).all_ready);
  core.onClock(snap.target_sim_ns + 4 * kMs);
  EXPECT_TRUE(core.evaluateBarrier(snap).map_ready);
}

TEST(StepControllerCoreTest, WideStepRequiresAdvancingMapStamp)
{
  StepControllerCore core(mapOnlyConfig());
  core.onClock(10 * kSec);
  core.onNavigationMap(-1, 10 * kSec, true);
  const auto plan = computeStepPlan(138, 0.1, 0.004);
  const auto snap = core.beginStep(plan, true);
  core.onClock(snap.target_sim_ns);
  core.onNavigationMap(-1, 10 * kSec, true);  // fast self-refresh of old geometry
  EXPECT_FALSE(core.evaluateBarrier(snap).map_ready);
  core.onNavigationMap(-1, 10 * kSec + 500 * kMs, true);
  EXPECT_TRUE(core.evaluateBarrier(snap).all_ready);
}

}  // namespace
}  // namespace agc_sim
