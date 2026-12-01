// run_logger 纯指标校验、归桶、接触上升沿与横向误差几何核单测（零 ROS 依赖）。

#include <gtest/gtest.h>

#include <cmath>
#include <string>
#include <unordered_set>
#include <utility>
#include <vector>

#include "agc_task/mission_opportunity.hpp"
#include "agc_task/run_logger_metrics.hpp"

TEST(RunLoggerMetrics, SafetyReasonBucketingCoversAllCategories)
{
  EXPECT_EQ(agc_task::safetyReasonBucket("task state=0"), "task idle");
  EXPECT_EQ(agc_task::safetyReasonBucket("task state=2"), "task target acquired");
  EXPECT_EQ(
    agc_task::safetyReasonBucket("corridor d=0.30 < emergency 0.50"),
    "corridor below emergency distance");
  EXPECT_EQ(
    agc_task::safetyReasonBucket("corridor d=0.80 < collision 1.00"),
    "corridor below collision distance");
  EXPECT_EQ(agc_task::safetyReasonBucket("swept hit idx=4"), "swept hit");
  EXPECT_EQ(agc_task::safetyReasonBucket("map age=0.82 > 0.50"), "map age");
  EXPECT_EQ(agc_task::safetyReasonBucket("custom_reason"), "custom_reason");
}

TEST(RunLoggerMetrics, ActiveObstacleSilenceDoesNotIncludeStartupAndCountsWindowEdges)
{
  agc_task::ObstacleArrivalWindow window;
  EXPECT_FALSE(window.longestSilence(12.0));
  window.start(20.0);
  EXPECT_DOUBLE_EQ(window.longestSilence(25.0).value(), 5.0);
  window.observe(19.0, 1.0);
  window.observe(20.2, 1.0);
  window.observe(21.5, 1.0);
  window.observe(21.4, 1.0);
  window.observe(21.7, 1.0);
  EXPECT_EQ(window.messages(), 3u);
  EXPECT_EQ(window.gapsOver(), 1u);
  EXPECT_NEAR(window.longestSilence(23.5).value(), 1.8, 1e-9);
}

TEST(RunLoggerMetrics, CampaignNameValidationEnforcesConvention)
{
  std::string why;
  EXPECT_TRUE(agc_task::campaignNameOk("mission-eval", &why));
  EXPECT_TRUE(agc_task::campaignNameOk("dual-source-ground-acceptance", &why));

  EXPECT_FALSE(agc_task::campaignNameOk("a", &why));
  EXPECT_FALSE(agc_task::campaignNameOk("Upper", &why));
  EXPECT_FALSE(agc_task::campaignNameOk("bad--name", &why));
  EXPECT_FALSE(agc_task::campaignNameOk("trailing-", &why));
  EXPECT_FALSE(agc_task::campaignNameOk("p1-eval", &why));
  EXPECT_FALSE(agc_task::campaignNameOk("s08-check", &why));
  EXPECT_FALSE(agc_task::campaignNameOk("round-3", &why));
  EXPECT_FALSE(agc_task::campaignNameOk("test", &why));
  EXPECT_FALSE(agc_task::campaignNameOk("tmp", &why));
}

TEST(RunLoggerMetrics, LateralErrorProjectsOntoNearestSegmentAndPercentiles)
{
  const std::vector<std::pair<double, double>> path = {{0.0, 0.0}, {10.0, 0.0}};
  // 车朝正东 (yaw=0) 位于 (5, -0.4)：路径在车体左侧 +0.4 m
  const auto s1 = agc_task::projectLateralError(5.0, -0.4, 0.0, path);
  ASSERT_TRUE(s1.valid);
  EXPECT_NEAR(s1.signed_ey, 0.4, 1e-9);

  // 超出 5 m（d2 > 25）视作换路瞬态忽略
  const auto far_sample = agc_task::projectLateralError(5.0, 6.0, 0.0, path);
  EXPECT_FALSE(far_sample.valid);

  // 最近秩分位数与空样本 null
  EXPECT_EQ(agc_task::formatNearestRankPercentile({}, 0.50), "null");
  const std::vector<double> vals = {0.5, 0.1, 0.4, 0.2, 0.3};
  EXPECT_NEAR(std::stod(agc_task::formatNearestRankPercentile(vals, 0.50)), 0.3, 1e-9);
  EXPECT_NEAR(std::stod(agc_task::formatNearestRankPercentile(vals, 0.95)), 0.5, 1e-9);
}

TEST(RunLoggerMetrics, RisingContactEventsFilterGroundAndDeduplicateSteadyContact)
{
  std::unordered_set<std::string> prev;

  agc_task::RawContactPair ground_hit;
  ground_hit.collision1 = "agc_car::base_collision";
  ground_hit.collision2 = "ground_plane::collision";
  ground_hit.min_finite_depth = 0.01;

  agc_task::RawContactPair pole_hit_a;
  pole_hit_a.collision1 = "agc_car::chassis";
  pole_hit_a.collision2 = "pole_01::collision";
  pole_hit_a.min_finite_depth = 0.08;
  pole_hit_a.have_pos = true;
  pole_hit_a.pos_x = 1.0;
  pole_hit_a.pos_y = 2.0;
  pole_hit_a.pos_z = 0.5;

  agc_task::RawContactPair pole_hit_b;
  pole_hit_b.collision1 = "pole_01::collision";
  pole_hit_b.collision2 = "agc_car::bumper";
  pole_hit_b.min_finite_depth = 0.03;

  agc_task::RawContactPair self_hit;
  self_hit.collision1 = "agc_car::wheel_fl";
  self_hit.collision2 = "agc_car::chassis";

  // 帧 1：排除 ground_plane 与车↔车，同实体取最小穿透深度 0.03 与首个有效位置
  const auto e1 = agc_task::detectRisingContactEvents(
    {ground_hit, pole_hit_a, pole_hit_b, self_hit}, 12.5, prev);
  ASSERT_EQ(e1.size(), 1u);
  EXPECT_EQ(e1[0].other, "pole_01::collision");
  EXPECT_DOUBLE_EQ(e1[0].t_sim_s, 12.5);
  EXPECT_TRUE(e1[0].have_depth);
  EXPECT_NEAR(e1[0].depth, 0.03, 1e-9);
  EXPECT_TRUE(e1[0].have_pos);
  EXPECT_DOUBLE_EQ(e1[0].pos_x, 1.0);

  // 帧 2：持续接触同一物体不重复计数
  const auto e2 = agc_task::detectRisingContactEvents({pole_hit_a}, 12.6, prev);
  EXPECT_TRUE(e2.empty());

  // 帧 3：脱离接触后再帧 4 重撞 → 再次上升沿计数
  EXPECT_TRUE(agc_task::detectRisingContactEvents({}, 12.7, prev).empty());
  const auto e4 = agc_task::detectRisingContactEvents({pole_hit_a}, 12.8, prev);
  ASSERT_EQ(e4.size(), 1u);
  EXPECT_DOUBLE_EQ(e4[0].t_sim_s, 12.8);
}

namespace
{
using Opportunity = agc_task::MissionOpportunity;
using State = Opportunity::State;
using Ns = Opportunity::Ns;
using Kind = Opportunity::Interval::Kind;
constexpr Ns ms = Opportunity::kSecond / 1000;
constexpr Ns t0 = 10000 * ms;

struct OpportunityRun
{
  Opportunity recorder;
  std::uint64_t state_seq{0}, target_seq{0};

  explicit OpportunityRun(double max_age = 0.5) : recorder(max_age)
  {
    recorder.episode(7);
    state(t0 - 100 * ms, State::Acquired);
    state(t0, State::Approach);
  }

  void state(Ns ts, State value = State::Approach)
  {recorder.state(ts, value, "event", {"task", ++state_seq});}

  void target(Ns ts, std::optional<Ns> source)
  {recorder.target(ts, source, {"targets", ++target_seq});}

  void fill(Ns through)
  {
    for (auto ts = t0; ts <= through; ts += 100 * ms) {
      target(ts, ts);
      if (ts > t0 && (ts - t0) % (1000 * ms) == 0) {state(ts);}
    }
  }
};

void expectOpportunityCoverage(const Opportunity::Result & r)
{
  ASSERT_TRUE(r.t0 && r.known && r.missing && r.post && r.exposure);
  Ns cursor = *r.t0;
  for (const auto & span : r.intervals) {
    EXPECT_EQ(span.start, cursor);
    EXPECT_GT(span.end, span.start);
    cursor = span.end;
  }
  EXPECT_EQ(cursor, *r.t0 + Opportunity::kBudget);
  EXPECT_EQ(*r.known + *r.missing + *r.post, Opportunity::kBudget);
  EXPECT_LE(*r.exposure, *r.known);
}
}  // namespace

TEST(MissionOpportunity, FixedBudgetClipsBeforeLaterTerminal)
{
  OpportunityRun run;
  run.fill(t0 + Opportunity::kBudget + 100 * ms);
  EXPECT_EQ(run.recorder.result().fraction, 1.0);  // No terminal required at the budget.
  run.state(t0 + Opportunity::kBudget + 100 * ms, State::Failed);
  const auto r = run.recorder.result();
  expectOpportunityCoverage(r);
  EXPECT_EQ(r.t0, t0);
  EXPECT_EQ(r.tau, t0 + Opportunity::kBudget + 100 * ms);
  EXPECT_EQ(r.known, Opportunity::kBudget);
  EXPECT_EQ(r.missing, 0);
  EXPECT_EQ(r.post, 0);
  EXPECT_EQ(r.exposure, Opportunity::kBudget);
  EXPECT_EQ(r.fraction, 1.0);
}

TEST(MissionOpportunity, StaleAndEmptyAreKnownZeroAndEarlyTerminalClips)
{
  OpportunityRun run;
  run.target(t0 - 50 * ms, t0 - 100 * ms);
  run.target(t0 + 750 * ms, std::nullopt);
  run.target(t0 + 950 * ms, t0 + 950 * ms);
  run.state(t0 + 900 * ms, State::Success);
  const auto r = run.recorder.result();
  expectOpportunityCoverage(r);
  ASSERT_TRUE(r.terminal);
  EXPECT_TRUE(r.terminal->verified);
  EXPECT_EQ(r.tau, t0 + 900 * ms);
  EXPECT_EQ(r.known, 900 * ms);
  EXPECT_EQ(r.missing, 0);
  EXPECT_EQ(r.exposure, 400 * ms);
  EXPECT_EQ(r.post, Opportunity::kBudget - 900 * ms);
  EXPECT_EQ(r.fraction, 0.4 / 60.0);
  ASSERT_EQ(r.intervals.size(), 4u);
  EXPECT_EQ(r.intervals[0].end, t0 + 400 * ms);
  EXPECT_EQ(r.intervals[0].observation_stamp, t0 - 100 * ms);
  EXPECT_EQ(r.intervals[1].kind, Kind::NotVisible);
  EXPECT_EQ(r.intervals[2].kind, Kind::NotVisible);
  EXPECT_EQ(r.intervals[3].kind, Kind::PostTerminal);
  EXPECT_NE(Opportunity::json(r).find("\"definition_version\": \"mission_opportunity_v1\""),
    std::string::npos);
}

TEST(MissionOpportunity, TransportGapAndUnobservedTailGiveBoundsNotPoint)
{
  OpportunityRun run;
  run.target(t0, t0);
  run.target(t0 + 100 * ms, t0 + 100 * ms);
  ++run.target_seq;  // DDS publication gap, not a known empty frame.
  run.target(t0 + 300 * ms, std::nullopt);
  run.target(t0 + 600 * ms, std::nullopt);
  run.state(t0 + 700 * ms, State::Success);
  const auto r = run.recorder.result();
  expectOpportunityCoverage(r);
  EXPECT_EQ(r.known, 400 * ms);
  EXPECT_EQ(r.missing, 300 * ms);
  EXPECT_EQ(r.exposure, 100 * ms);
  EXPECT_EQ(r.lower, 0.1 / 60.0);
  EXPECT_EQ(r.upper, 0.4 / 60.0);
  EXPECT_FALSE(r.fraction);
  EXPECT_STREQ(r.status, "bounded");
}

TEST(MissionOpportunity, AResetBeforeApproachDoesNotMixClockEpochs)
{
  Opportunity run;
  run.episode(7);
  run.state(t0 + 1000 * ms, State::Acquired, "event", {"task", 1});
  run.target(t0 + 1000 * ms, t0 + 1000 * ms, {"targets", 1});
  run.clockDiscontinuity();
  run.state(t0 - 100 * ms, State::Acquired, "event", {"task", 2});
  run.state(t0, State::Approach, "event", {"task", 3});
  run.state(t0, State::Success, "event", {"task", 4});
  const auto r = run.result();
  expectOpportunityCoverage(r);
  EXPECT_EQ(r.t0, t0);
  EXPECT_EQ(r.tau, t0);
  EXPECT_EQ(r.known, 0);
  EXPECT_EQ(r.missing, 0);
  EXPECT_EQ(r.post, Opportunity::kBudget);
  EXPECT_EQ(r.fraction, 0.0);
}

TEST(MissionOpportunity, HealthyLookingSilenceOverGapIsNotEvidenceOfStaleness)
{
  OpportunityRun run;
  run.target(t0, t0);
  run.target(t0 + 1001 * ms, std::nullopt);  // Consecutive DDS, but heartbeat budget violated.
  run.target(t0 + 1100 * ms, std::nullopt);
  run.state(t0 + 1050 * ms, State::Success);
  const auto r = run.recorder.result();
  expectOpportunityCoverage(r);
  EXPECT_EQ(r.known, 49 * ms);
  EXPECT_EQ(r.missing, 1001 * ms);
  EXPECT_EQ(r.exposure, 0);
  EXPECT_FALSE(r.fraction);
}

TEST(MissionOpportunity, UnconfirmedTerminalDoesNotZeroFillRemainingBudget)
{
  OpportunityRun run;
  run.fill(t0 + 1300 * ms);
  ++run.state_seq;
  run.state(t0 + 1400 * ms, State::Success);
  run.state(t0 + 1500 * ms, State::Success);  // Heartbeat cannot verify missed transition.
  const auto r = run.recorder.result();
  expectOpportunityCoverage(r);
  ASSERT_TRUE(r.terminal);
  EXPECT_EQ(r.terminal->stamp, t0 + 1400 * ms);
  EXPECT_FALSE(r.terminal->verified);
  EXPECT_FALSE(r.tau);
  EXPECT_EQ(r.known, 1000 * ms);
  EXPECT_EQ(r.missing, 59000 * ms);
  EXPECT_EQ(r.post, 0);
  EXPECT_FALSE(r.fraction);
  EXPECT_EQ(r.lower, 1.0 / 60.0);
  EXPECT_EQ(r.upper, 1.0);
}

TEST(MissionOpportunity, MissingTransitionsAndUnknownEpisodeNeverProducePoint)
{
  Opportunity late;
  late.episode(7);
  late.state(t0, State::Approach, "ground_approach", {"task", 10});
  late.state(t0 + 100 * ms, State::Approach, "ground_approach", {"task", 11});
  EXPECT_FALSE(late.result().t0);
  EXPECT_FALSE(late.result().lower);

  Opportunity no_sequence;
  no_sequence.episode(7);
  no_sequence.state(t0 - 100 * ms, State::Acquired, "event", {"task", std::nullopt});
  no_sequence.state(t0, State::Approach, "event", {"task", std::nullopt});
  EXPECT_FALSE(no_sequence.result().t0);

  OpportunityRun multiple;
  multiple.recorder.episode(8);
  multiple.fill(t0 + Opportunity::kBudget);
  const auto r = multiple.recorder.result();
  expectOpportunityCoverage(r);
  EXPECT_FALSE(r.fraction);
  EXPECT_FALSE(r.lower);
  EXPECT_STREQ(r.reason, "unverified_episode_identity");
}

TEST(MissionOpportunity, TerminalBeforeApproachIsRecordedButNotComputable)
{
  Opportunity run;
  run.episode(7);
  run.state(t0 - 100 * ms, State::Search, "event", {"task", 1});
  run.state(t0, State::Failed, "TIMEOUT", {"task", 2});
  const auto r = run.result();
  EXPECT_FALSE(r.t0);
  EXPECT_EQ(r.tau, t0);
  ASSERT_TRUE(r.terminal);
  EXPECT_TRUE(r.terminal->verified);
  EXPECT_EQ(r.terminal->reason, "TIMEOUT");
  EXPECT_FALSE(r.missing);
  EXPECT_FALSE(r.fraction);
  EXPECT_FALSE(r.lower);
}

TEST(MissionOpportunity, ClockRollbackWithStartLeavesEntireBudgetUnknown)
{
  OpportunityRun run;
  run.fill(t0 + 1000 * ms);
  run.recorder.clockDiscontinuity();
  const auto r = run.recorder.result();
  expectOpportunityCoverage(r);
  EXPECT_EQ(r.known, 0);
  EXPECT_EQ(r.missing, Opportunity::kBudget);
  EXPECT_EQ(r.post, 0);
  EXPECT_FALSE(r.fraction);
  EXPECT_EQ(r.lower, 0.0);
  EXPECT_EQ(r.upper, 1.0);
  EXPECT_STREQ(r.reason, "clock_discontinuity");
}

TEST(MissionOpportunity, AbortedEvenAtFullExposureAndInfraAreNotComputable)
{
  for (auto state : {State::Aborted, State::Infra}) {
    OpportunityRun run;
    run.fill(t0 + Opportunity::kBudget);
    run.state(t0 + Opportunity::kBudget, state);
    const auto r = run.recorder.result();
    expectOpportunityCoverage(r);
    EXPECT_EQ(r.tau, t0 + Opportunity::kBudget);
    EXPECT_EQ(r.exposure, Opportunity::kBudget);
    EXPECT_FALSE(r.fraction);
    EXPECT_FALSE(r.lower);
    EXPECT_FALSE(r.upper);
    EXPECT_STREQ(r.reason, state == State::Aborted ? "aborted" : "infra_failure");
    EXPECT_STREQ(r.status, "not_computable");
  }
}

TEST(MissionOpportunity, ExplicitTransportLossAndMalformedTerminalFailClosed)
{
  OpportunityRun run;
  run.target(t0, t0);
  run.recorder.breakTargetStream();
  run.target(t0 + 100 * ms, t0 + 100 * ms);
  run.target(t0 + 200 * ms, t0 + 201 * ms);  // Observation cannot follow publication.
  run.target(t0 + 300 * ms, t0 + 300 * ms);
  run.target(t0 + 400 * ms, t0 + 400 * ms);
  run.state(t0 + 400 * ms);
  run.recorder.unverifiedState(State::Aborted, "bad time");
  run.state(t0 + 500 * ms, State::Aborted);
  const auto r = run.recorder.result();
  expectOpportunityCoverage(r);
  EXPECT_EQ(r.exposure, 100 * ms);
  EXPECT_EQ(r.missing, Opportunity::kBudget - 100 * ms);
  ASSERT_TRUE(r.terminal);
  EXPECT_FALSE(r.terminal->stamp);
  EXPECT_FALSE(r.tau);
  EXPECT_FALSE(r.fraction);
  EXPECT_STREQ(r.reason, "aborted");
}
