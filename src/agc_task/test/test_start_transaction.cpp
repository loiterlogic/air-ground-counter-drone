// start_transaction 纯 C++ 单元测试（无 ROS 依赖，毫秒级覆盖全部编排分支与取消路径）。

#include <gtest/gtest.h>

#include <cstdint>
#include <fstream>
#include <regex>
#include <string>

#include "agc_task/start_transaction.hpp"

using agc_task::ServiceCallStatus;
using agc_task::ServiceTarget;
using agc_task::StartTransaction;
using agc_task::StartTxConfig;
using agc_task::StartTxOutcome;
using agc_task::StartTxSnapshot;
namespace sp = agc_task::start_phase;

namespace
{

constexpr int64_t kSec = 1000000000LL;

StartTxConfig full_cfg()
{
  StartTxConfig c;
  c.world_name = "agc_world";
  c.require_scenario_ready = true;
  c.scenario_ready_topic = "/agc/scenario/ready";
  c.scenario_ready_wait_s = 5.0;
  c.service_wait_s = 2.0;
  c.reset_call_timeout_s = 4.0;
  c.reset_max_attempts = 3;
  c.epoch_wait_s = 0.5;
  c.odom_valid_max_age_s = 1.0;
  c.cmd_max_age_s = 0.5;
  c.air_present = true;
  c.air_hover_climb_m = 2.3;
  c.air_hover_timeout_s = 10.0;
  return c;
}

StartTxSnapshot base_snap(double mono_s = 100.0, int64_t sim_ns = 10 * kSec)
{
  StartTxSnapshot s;
  s.mono_s = mono_s;
  s.sim_ns = sim_ns;
  s.have_scenario_ready = true;
  s.scenario_ready = true;
  s.current_epoch = 0;
  s.reset_service_ready = true;
  s.phase_service_ready = true;
  s.release_service_ready = true;
  s.have_odom_valid = true;
  s.odom_valid = true;
  s.last_odom_valid_rx_ns = sim_ns;
  s.have_car = true;
  s.last_car_odom_rx_ns = sim_ns;
  s.have_cmd = true;
  s.last_cmd_rx_ns = sim_ns;
  s.have_air_odom = true;
  s.air_z = 0.0;
  s.air_z_min = 0.0;
  return s;
}

}  // namespace

TEST(StartTransaction, PhaseConstantsMatchActionDefinition)
{
  const std::string action_path =
    std::string(AGC_TASK_SOURCE_DIR) + "/../agc_msgs/action/RunMission.action";
  std::ifstream ifs(action_path);
  ASSERT_TRUE(ifs.is_open()) << "无法打开 " << action_path;
  std::string content((std::istreambuf_iterator<char>(ifs)), std::istreambuf_iterator<char>());

  auto expect_const = [&](const std::string & name, uint8_t value) {
    const std::string needle = "uint8 " + name + "=" + std::to_string(value);
    EXPECT_NE(content.find(needle), std::string::npos) << "缺少或值不符: " << needle;
  };
  expect_const("PHASE_IDLE", sp::IDLE);
  expect_const("PHASE_WAIT_SCENARIO_READY", sp::WAIT_SCENARIO_READY);
  expect_const("PHASE_RESETTING", sp::RESETTING);
  expect_const("PHASE_WAITING_EPOCH", sp::WAITING_EPOCH);
  expect_const("PHASE_RESETTING_PHASE", sp::RESETTING_PHASE);
  expect_const("PHASE_WAITING_GATES", sp::WAITING_GATES);
  expect_const("PHASE_WAITING_AIR_HOVER", sp::WAITING_AIR_HOVER);
  expect_const("PHASE_RELEASING_CONTROL", sp::RELEASING_CONTROL);
  expect_const("PHASE_ACTIVE", sp::ACTIVE);
}

TEST(StartTransaction, FullAirHappyPathWalksAllPhases)
{
  StartTransaction tx(full_cfg());
  auto s = base_snap(100.0, 10 * kSec);
  s.have_scenario_ready = false;

  auto fx = tx.begin(s);
  EXPECT_TRUE(tx.active());
  EXPECT_EQ(tx.phase(), sp::WAIT_SCENARIO_READY);
  EXPECT_EQ(fx.call_service, ServiceTarget::None);

  // 场景就绪 → 立即发起复位
  s.mono_s = 100.2;
  s.have_scenario_ready = true;
  s.scenario_ready = true;
  fx = tx.tick(s);
  EXPECT_EQ(tx.phase(), sp::RESETTING);
  EXPECT_EQ(fx.call_service, ServiceTarget::ScenarioReset);
  const uint64_t reset_tok = fx.request_token;
  EXPECT_GT(reset_tok, 0u);

  // 复位成功，但 epoch 尚未递增 → WAITING_EPOCH
  s.mono_s = 100.5;
  s.sim_ns = 10 * kSec + 100000000LL;
  fx = tx.on_service_result(reset_tok, ServiceCallStatus::Ok, s, {1, s.sim_ns});
  EXPECT_TRUE(fx.publish_reset_stats);
  EXPECT_EQ(fx.reset_retries, 0);
  EXPECT_FALSE(fx.reset_failed);
  EXPECT_EQ(tx.phase(), sp::WAITING_EPOCH);

  // epoch 递增 → 发布 episode 并立即发起相位复位
  s.mono_s = 100.6;
  s.current_epoch = 1;
  fx = tx.tick(s);
  EXPECT_TRUE(fx.publish_episode);
  EXPECT_EQ(fx.episode_epoch, 1);
  EXPECT_EQ(tx.phase(), sp::RESETTING_PHASE);
  EXPECT_EQ(fx.call_service, ServiceTarget::AirResetPhase);
  const uint64_t phase_tok = fx.request_token;

  // 相位复位成功 → 进入门禁等待
  s.mono_s = 100.8;
  fx = tx.on_service_result(phase_tok, ServiceCallStatus::Ok, s);
  EXPECT_EQ(tx.phase(), sp::WAITING_GATES);

  // 仿真时钟推进且复位后收到新鲜数据 → 进入 WAITING_AIR_HOVER
  s.mono_s = 100.9;
  s.sim_ns = 10 * kSec + 250000000LL;
  s.last_odom_valid_rx_ns = s.sim_ns;
  s.last_car_odom_rx_ns = s.sim_ns;
  s.last_cmd_rx_ns = s.sim_ns;
  fx = tx.tick(s);
  EXPECT_EQ(tx.phase(), sp::WAITING_AIR_HOVER);

  // 爬升达标 → 立即发起 release_control
  s.mono_s = 103.0;
  s.sim_ns = 12 * kSec;
  s.air_z = 2.4;
  fx = tx.tick(s);
  EXPECT_EQ(tx.phase(), sp::RELEASING_CONTROL);
  EXPECT_EQ(fx.call_service, ServiceTarget::AirReleaseControl);
  const uint64_t rel_tok = fx.request_token;

  // release_control 成功 → 整个事务完成
  s.mono_s = 103.1;
  fx = tx.on_service_result(rel_tok, ServiceCallStatus::Ok, s);
  EXPECT_TRUE(fx.finished);
  EXPECT_EQ(fx.outcome, StartTxOutcome::Succeeded);
  EXPECT_FALSE(tx.active());
  EXPECT_NE(fx.message.find("started: AIR_SEARCH [evid]"), std::string::npos);
}

TEST(StartTransaction, ScenarioNotReadyRejectsWithoutInfraFailure)
{
  StartTransaction tx(full_cfg());
  auto s = base_snap(10.0, 10 * kSec);
  s.have_scenario_ready = true;
  s.scenario_ready = false;

  auto fx = tx.begin(s);
  EXPECT_TRUE(fx.finished);
  EXPECT_EQ(fx.outcome, StartTxOutcome::Rejected);
  EXPECT_NE(fx.message.find("scenario_not_ready"), std::string::npos);
  EXPECT_FALSE(tx.active());

  // 未收到任何状态超时
  s.have_scenario_ready = false;
  fx = tx.begin(s);
  EXPECT_FALSE(fx.finished);
  s.mono_s = 15.1;
  fx = tx.tick(s);
  EXPECT_TRUE(fx.finished);
  EXPECT_EQ(fx.outcome, StartTxOutcome::Rejected);
  EXPECT_NE(fx.message.find("scenario_not_ready"), std::string::npos);
}

TEST(StartTransaction, ResetRetriesAndOutcomeTriState)
{
  auto cfg = full_cfg();
  cfg.require_scenario_ready = false;
  cfg.air_present = false;
  StartTransaction tx(cfg);

  // 1) 第一次失败、第二次成功
  auto s = base_snap(10.0, 10 * kSec);
  auto fx = tx.begin(s);
  EXPECT_EQ(fx.call_service, ServiceTarget::ScenarioReset);
  uint64_t tok = fx.request_token;
  const auto failed_sequence = fx.reset_request_sequence;

  fx = tx.on_service_result(tok, ServiceCallStatus::Failed, s);
  EXPECT_FALSE(fx.finished);
  EXPECT_EQ(tx.reset_attempt(), 2);
  EXPECT_EQ(fx.call_service, ServiceTarget::ScenarioReset);
  EXPECT_NE(fx.reset_request_sequence, failed_sequence);
  tok = fx.request_token;

  s.current_epoch = 1;
  fx = tx.on_service_result(tok, ServiceCallStatus::Ok, s, {1, s.sim_ns});
  EXPECT_TRUE(fx.publish_reset_stats);
  EXPECT_EQ(fx.reset_retries, 1);
  EXPECT_FALSE(fx.reset_failed);
  EXPECT_EQ(tx.phase(), sp::WAITING_GATES);
  tx.cancel();

  // 2) 连续 3 次确定性失败 → InfraFailure("reset_failed")
  fx = tx.begin(s);
  for (int i = 0; i < 3; ++i) {
    ASSERT_EQ(fx.call_service, ServiceTarget::ScenarioReset);
    fx = tx.on_service_result(fx.request_token, ServiceCallStatus::Failed, s);
  }
  EXPECT_TRUE(fx.finished);
  EXPECT_EQ(fx.outcome, StartTxOutcome::InfraFailure);
  EXPECT_EQ(fx.reason_code, "reset_failed");
  EXPECT_TRUE(fx.publish_reset_stats);
  EXPECT_EQ(fx.reset_retries, 2);
  EXPECT_TRUE(fx.reset_failed);

  // 3) 连续 3 次调用超时 → 取消悬挂请求并判 Indeterminate（不置 INFRA_FAILURE）
  s.mono_s = 50.0;
  fx = tx.begin(s);
  const auto timed_out_sequence = fx.reset_request_sequence;
  for (int i = 0; i < 3; ++i) {
    ASSERT_EQ(fx.call_service, ServiceTarget::ScenarioReset);
    EXPECT_EQ(fx.reset_request_sequence, timed_out_sequence);
    s.mono_s += 4.1;
    fx = tx.tick(s);
    EXPECT_EQ(fx.cancel_service, ServiceTarget::ScenarioReset);
  }
  EXPECT_TRUE(fx.finished);
  EXPECT_EQ(fx.outcome, StartTxOutcome::Indeterminate);
  EXPECT_TRUE(fx.reason_code.empty());
  EXPECT_TRUE(fx.publish_reset_stats);
  EXPECT_TRUE(fx.reset_failed);
}

TEST(StartTransaction, RetriesLostReceiptAndUsesOnlyItsCommittedEpoch)
{
  auto cfg = full_cfg();
  cfg.air_present = false;
  StartTransaction tx(cfg);
  auto s = base_snap();
  auto request = tx.begin(s);
  s.mono_s += cfg.reset_call_timeout_s;
  s.sim_ns += kSec;
  s.current_epoch = 1;  // Another broadcast alone does not prove this reset committed.
  auto retry = tx.tick(s);
  EXPECT_EQ(retry.cancel_token, request.request_token);
  EXPECT_NE(retry.request_token, request.request_token);
  EXPECT_EQ(retry.reset_request_sequence, request.reset_request_sequence);

  const agc_task::ResetCommit commit{2, s.sim_ns - kSec / 2};
  EXPECT_FALSE(tx.on_service_result(request.request_token, ServiceCallStatus::Ok, s, commit)
    .publish_episode);
  auto fx = tx.on_service_result(retry.request_token, ServiceCallStatus::Ok, s, commit);
  EXPECT_FALSE(fx.publish_episode);
  EXPECT_EQ(tx.phase(), sp::WAITING_EPOCH);
  EXPECT_EQ(tx.reset_done_ns(), commit.sim_ns);

  s.current_epoch = 2;
  fx = tx.tick(s);
  EXPECT_TRUE(fx.publish_episode);
  EXPECT_EQ(fx.episode_epoch, 2);
  EXPECT_EQ(tx.phase(), sp::WAITING_GATES);
  s.current_epoch = 3;
  fx = tx.tick(s);
  EXPECT_EQ(fx.outcome, StartTxOutcome::Indeterminate);
  EXPECT_NE(fx.message.find("reset_epoch_changed"), std::string::npos);
}

TEST(StartTransaction, NeverFallsBackToAnUnconfirmedEpoch)
{
  for (int broadcast_epoch : {1, 3}) {
    StartTransaction tx(full_cfg());
    auto s = base_snap();
    const auto request = tx.begin(s);
    s.current_epoch = broadcast_epoch;
    auto fx = tx.on_service_result(request.request_token, ServiceCallStatus::Ok, s, {2, s.sim_ns});
    EXPECT_FALSE(fx.publish_episode);
    if (broadcast_epoch < 2) {
      ASSERT_FALSE(fx.finished);
      s.mono_s += 0.6;
      fx = tx.tick(s);
    }
    EXPECT_TRUE(fx.finished);
    EXPECT_FALSE(fx.publish_episode);
    EXPECT_EQ(fx.outcome, StartTxOutcome::Indeterminate);
  }
}

TEST(StartTransaction, GateDiagnosticsAndFrozenClock)
{
  auto cfg = full_cfg();
  cfg.require_scenario_ready = false;
  cfg.air_present = false;
  StartTransaction tx(cfg);

  // 时钟冻结（reset 后 sim_ns 未推进）→ clock_not_progressing
  auto s = base_snap(20.0, 10 * kSec);
  auto fx = tx.begin(s);
  s.current_epoch = 1;
  fx = tx.on_service_result(fx.request_token, ServiceCallStatus::Ok, s, {1, s.sim_ns});
  ASSERT_EQ(tx.phase(), sp::WAITING_GATES);

  s.mono_s = 21.1;  // 超过 odom_valid_max_age_s=1.0，但 sim_ns 未前进
  fx = tx.tick(s);
  EXPECT_TRUE(fx.finished);
  EXPECT_EQ(fx.outcome, StartTxOutcome::InfraFailure);
  EXPECT_EQ(fx.reason_code, "clock_not_progressing");

  // 时钟推进但只有复位前旧数据 → odom_valid_stale
  s = base_snap(30.0, 10 * kSec);
  s.last_odom_valid_rx_ns = 9 * kSec;
  fx = tx.begin(s);
  s.current_epoch = 2;
  fx = tx.on_service_result(fx.request_token, ServiceCallStatus::Ok, s, {2, s.sim_ns});
  s.sim_ns = 10 * kSec + 50000000LL;
  s.last_car_odom_rx_ns = s.sim_ns;
  s.last_cmd_rx_ns = s.sim_ns;
  s.mono_s = 31.1;
  fx = tx.tick(s);
  EXPECT_TRUE(fx.finished);
  EXPECT_EQ(fx.outcome, StartTxOutcome::InfraFailure);
  EXPECT_EQ(fx.reason_code, "odom_valid_stale");

  // 复位后先收到无效状态，再收到同一世代的有效里程计。
  s = base_snap(40.0, 10 * kSec);
  s.odom_valid = false;
  fx = tx.begin(s);
  s.current_epoch = 3;
  fx = tx.on_service_result(fx.request_token, ServiceCallStatus::Ok, s, {3, s.sim_ns});
  s.sim_ns = 10 * kSec + 50000000LL;
  s.last_odom_valid_rx_ns = s.sim_ns;
  s.last_car_odom_rx_ns = s.sim_ns;
  s.last_cmd_rx_ns = s.sim_ns;
  fx = tx.tick(s);
  ASSERT_FALSE(fx.finished);
  s.odom_valid = true;
  fx = tx.tick(s);
  ASSERT_TRUE(fx.finished);
  EXPECT_EQ(fx.outcome, StartTxOutcome::Succeeded);

  // 整个等待窗口内都没有有效里程计，保留失败原因。
  s = base_snap(50.0, 10 * kSec);
  s.odom_valid = false;
  fx = tx.begin(s);
  s.current_epoch = 4;
  fx = tx.on_service_result(fx.request_token, ServiceCallStatus::Ok, s, {4, s.sim_ns});
  s.sim_ns += 50000000LL;
  s.last_odom_valid_rx_ns = s.last_car_odom_rx_ns = s.last_cmd_rx_ns = s.sim_ns;
  s.mono_s += 1.1;
  fx = tx.tick(s);
  ASSERT_TRUE(fx.finished);
  EXPECT_EQ(fx.outcome, StartTxOutcome::InfraFailure);
  EXPECT_EQ(fx.reason_code, "odom_invalid");
}

TEST(StartTransaction, AirHoverUsesSimClockAndHandlesPauseAndJump)
{
  auto cfg = full_cfg();
  cfg.require_scenario_ready = false;
  cfg.air_present = true;
  cfg.air_hover_timeout_s = 10.0;
  StartTransaction tx(cfg);

  auto s = base_snap(10.0, 10 * kSec);
  auto fx = tx.begin(s);
  s.current_epoch = 1;
  fx = tx.on_service_result(fx.request_token, ServiceCallStatus::Ok, s, {1, s.sim_ns});
  ASSERT_EQ(tx.phase(), sp::RESETTING_PHASE);
  fx = tx.on_service_result(fx.request_token, ServiceCallStatus::Ok, s);
  ASSERT_EQ(tx.phase(), sp::WAITING_GATES);

  s.sim_ns = 10 * kSec + 100000000LL;
  s.last_odom_valid_rx_ns = s.sim_ns;
  s.last_car_odom_rx_ns = s.sim_ns;
  s.last_cmd_rx_ns = s.sim_ns;
  fx = tx.tick(s);
  ASSERT_EQ(tx.phase(), sp::WAITING_AIR_HOVER);

  // 仿真暂停（墙钟推进 60s，仿真时钟不动）→ 不得误超时
  s.mono_s = 70.0;
  fx = tx.tick(s);
  EXPECT_FALSE(fx.finished);
  EXPECT_EQ(tx.phase(), sp::WAITING_AIR_HOVER);

  // 仿真时钟回退 → 自动重锚，不误超时
  s.sim_ns = 2 * kSec;
  fx = tx.tick(s);
  EXPECT_FALSE(fx.finished);

  // 仿真时钟从新锚点推进 9.5s → 尚未超时
  s.sim_ns = 11 * kSec + 500000000LL;
  fx = tx.tick(s);
  EXPECT_FALSE(fx.finished);

  // 推进满 10s → air_hover_timeout
  s.sim_ns = 12 * kSec + 100000000LL;
  fx = tx.tick(s);
  EXPECT_TRUE(fx.finished);
  EXPECT_EQ(fx.outcome, StartTxOutcome::InfraFailure);
  EXPECT_EQ(fx.reason_code, "air_hover_timeout");
}

TEST(StartTransaction, CancelCleansPendingRequestAndIgnoresLateReply)
{
  auto cfg = full_cfg();
  cfg.require_scenario_ready = false;
  StartTransaction tx(cfg);

  auto s = base_snap(10.0, 10 * kSec);
  auto fx = tx.begin(s);
  ASSERT_EQ(tx.phase(), sp::RESETTING);
  const uint64_t pending_tok = fx.request_token;

  // 重入被立即拒绝，不干扰进行中的事务
  auto reentry = tx.begin(s);
  EXPECT_TRUE(reentry.finished);
  EXPECT_EQ(reentry.outcome, StartTxOutcome::Rejected);
  EXPECT_TRUE(tx.active());

  // 取消正在进行的复位请求
  auto cancel_fx = tx.cancel("action_canceled");
  EXPECT_TRUE(cancel_fx.finished);
  EXPECT_EQ(cancel_fx.outcome, StartTxOutcome::Canceled);
  EXPECT_EQ(cancel_fx.cancel_service, ServiceTarget::ScenarioReset);
  EXPECT_EQ(cancel_fx.cancel_token, pending_tok);
  EXPECT_FALSE(tx.active());

  // 迟到的旧回复被安全忽略
  auto late = tx.on_service_result(pending_tok, ServiceCallStatus::Ok, s);
  EXPECT_FALSE(late.finished);
  EXPECT_FALSE(late.publish_episode);
  EXPECT_FALSE(tx.active());
}
