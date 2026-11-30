// start_transaction —— 任务启动编排的纯事件驱动状态机（无 ROS 依赖，可毫秒级单测）。
// 编排顺序（见 ADR-0014 / ADR-0038）：
//   WAIT_SCENARIO_READY → RESETTING(最多3次) → WAITING_EPOCH → RESETTING_PHASE(仅含空中域)
//   → WAITING_GATES(时钟进展+复位后新鲜数据) → WAITING_AIR_HOVER(仿真时钟超时) → RELEASING_CONTROL
// 支持任意阶段即时 Cancel（清理悬挂服务请求，不污染既有状态与终态锁存）。

#ifndef AGC_TASK__START_TRANSACTION_HPP_
#define AGC_TASK__START_TRANSACTION_HPP_

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <string>

namespace agc_task
{

// 阶段编码（与 `agc_msgs/action/RunMission.action` 的 `PHASE_*` 常量逐值一致）。
namespace start_phase
{
constexpr uint8_t IDLE = 0;
constexpr uint8_t WAIT_SCENARIO_READY = 1;
constexpr uint8_t RESETTING = 2;
constexpr uint8_t WAITING_EPOCH = 3;
constexpr uint8_t RESETTING_PHASE = 4;
constexpr uint8_t WAITING_GATES = 5;
constexpr uint8_t WAITING_AIR_HOVER = 6;
constexpr uint8_t RELEASING_CONTROL = 7;
constexpr uint8_t ACTIVE = 8;

inline const char * name_of(uint8_t phase)
{
  switch (phase) {
    case IDLE: return "IDLE";
    case WAIT_SCENARIO_READY: return "WAIT_SCENARIO_READY";
    case RESETTING: return "RESETTING";
    case WAITING_EPOCH: return "WAITING_EPOCH";
    case RESETTING_PHASE: return "RESETTING_PHASE";
    case WAITING_GATES: return "WAITING_GATES";
    case WAITING_AIR_HOVER: return "WAITING_AIR_HOVER";
    case RELEASING_CONTROL: return "RELEASING_CONTROL";
    case ACTIVE: return "ACTIVE";
    default: return "UNKNOWN";
  }
}
}  // namespace start_phase

enum class ServiceTarget : uint8_t
{
  None = 0,
  ScenarioReset = 1,
  AirResetPhase = 2,
  AirReleaseControl = 3,
};

enum class ServiceCallStatus : uint8_t
{
  Ok = 0,
  Failed = 1,
  Indeterminate = 2,
};

enum class StartTxOutcome : uint8_t
{
  None = 0,
  Succeeded = 1,
  InfraFailure = 2,
  Indeterminate = 3,
  Rejected = 4,
  Canceled = 5,
};

struct StartTxConfig
{
  std::string world_name{"agc_world"};
  bool require_scenario_ready{true};
  std::string scenario_ready_topic{"/agc/scenario/ready"};
  double scenario_ready_wait_s{30.0};
  double service_wait_s{2.0};
  double reset_call_timeout_s{8.0};
  int reset_max_attempts{3};
  double epoch_wait_s{0.5};
  double odom_valid_max_age_s{1.0};
  double cmd_max_age_s{0.5};
  bool air_present{true};
  double air_hover_climb_m{2.3};
  double air_hover_timeout_s{45.0};
};

// 每次驱动状态机时由宿主传入的观测快照。
struct StartTxSnapshot
{
  double mono_s{0.0};        // 单调墙钟（s）：用于通信/服务/时钟门前置预算
  int64_t sim_ns{0};         // ROS 时钟（ns）：0 表示未同步；用于门禁进展与悬停超时

  bool have_scenario_ready{false};
  bool scenario_ready{false};
  int current_epoch{-1};

  bool reset_service_ready{false};
  bool phase_service_ready{false};
  bool release_service_ready{false};

  bool have_odom_valid{false};
  bool odom_valid{false};
  int64_t last_odom_valid_rx_ns{0};

  bool have_car{false};
  int64_t last_car_odom_rx_ns{0};

  bool have_cmd{false};
  int64_t last_cmd_rx_ns{0};

  bool have_air_odom{false};
  double air_z{0.0};
  double air_z_min{0.0};
};

// 单次推进产生的副作用清单（由 ROS 适配壳执行，零隐藏 I/O）。
struct StartTxEffects
{
  bool phase_changed{false};
  uint8_t phase{start_phase::IDLE};

  ServiceTarget call_service{ServiceTarget::None};
  uint64_t request_token{0};
  uint64_t reset_request_sequence{0};

  ServiceTarget cancel_service{ServiceTarget::None};
  uint64_t cancel_token{0};

  bool publish_reset_stats{false};
  int reset_retries{0};
  bool reset_failed{false};

  bool publish_episode{false};
  int episode_epoch{-1};

  bool finished{false};
  StartTxOutcome outcome{StartTxOutcome::None};
  std::string reason_code;
  std::string evidence;
  std::string message;
};

struct ResetCommit
{
  int epoch{-1};
  int64_t sim_ns{-1};
};

class StartTransaction
{
public:
  explicit StartTransaction(const StartTxConfig & cfg = StartTxConfig{})
  : cfg_(cfg)
  {}

  void set_config(const StartTxConfig & cfg) {cfg_ = cfg;}
  const StartTxConfig & config() const {return cfg_;}

  bool active() const {return phase_ != start_phase::IDLE;}
  uint8_t phase() const {return phase_;}
  int reset_attempt() const {return reset_attempt_;}
  int episode_epoch() const {return episode_epoch_;}
  int64_t reset_done_ns() const {return reset_done_ns_;}
  double elapsed_mono_s(double now_mono_s) const
  {
    return active() ? std::max(0.0, now_mono_s - tx_start_mono_s_) : 0.0;
  }

  StartTxEffects begin(const StartTxSnapshot & snap)
  {
    StartTxEffects fx;
    if (active()) {
      fx.finished = true;
      fx.outcome = StartTxOutcome::Rejected;
      fx.message = "start rejected: transaction_in_progress phase=" +
        std::string(start_phase::name_of(phase_));
      return fx;
    }

    tx_start_mono_s_ = snap.mono_s;
    ep_before_reset_ = snap.current_epoch;
    reset_attempt_ = 0;
    episode_epoch_ = -1;
    reset_done_ns_ = 0;
    clock_probe_start_ns_ = 0;
    hover_start_sim_ns_ = 0;
    req_sent_ = false;
    req_token_ = 0;
    reset_request_sequence_ = 0;
    evidence_.clear();

    if (cfg_.require_scenario_ready) {
      enter_phase(start_phase::WAIT_SCENARIO_READY, snap.mono_s, fx);
      step_wait_scenario_ready(snap, fx);
    } else {
      start_reset_attempt(1, snap, fx);
    }
    return fx;
  }

  StartTxEffects tick(const StartTxSnapshot & snap)
  {
    StartTxEffects fx;
    if (!active()) {return fx;}
    if (!check_confirmed_epoch(snap, fx)) {return fx;}

    switch (phase_) {
      case start_phase::WAIT_SCENARIO_READY:
        step_wait_scenario_ready(snap, fx);
        break;
      case start_phase::RESETTING:
        step_service_phase(ServiceTarget::ScenarioReset, snap.reset_service_ready, snap, fx);
        break;
      case start_phase::WAITING_EPOCH:
        step_waiting_epoch(snap, fx);
        break;
      case start_phase::RESETTING_PHASE:
        step_service_phase(ServiceTarget::AirResetPhase, snap.phase_service_ready, snap, fx);
        break;
      case start_phase::WAITING_GATES:
        step_waiting_gates(snap, fx);
        break;
      case start_phase::WAITING_AIR_HOVER:
        step_waiting_air_hover(snap, fx);
        break;
      case start_phase::RELEASING_CONTROL:
        step_service_phase(ServiceTarget::AirReleaseControl, snap.release_service_ready, snap, fx);
        break;
      default:
        break;
    }
    return fx;
  }

  StartTxEffects on_service_result(
    uint64_t token, ServiceCallStatus status, const StartTxSnapshot & snap,
    ResetCommit commit = {})
  {
    StartTxEffects fx;
    if (!active() || !req_sent_ || token != req_token_) {return fx;}

    req_sent_ = false;
    if (!check_confirmed_epoch(snap, fx)) {return fx;}
    switch (phase_) {
      case start_phase::RESETTING:
        handle_reset_outcome(status, commit, snap, fx);
        break;
      case start_phase::RESETTING_PHASE:
        handle_phase_reset_outcome(status, snap, fx);
        break;
      case start_phase::RELEASING_CONTROL:
        handle_release_outcome(status, fx);
        break;
      default:
        break;
    }
    return fx;
  }

  StartTxEffects cancel(const std::string & message = "start cancelled")
  {
    StartTxEffects fx;
    if (!active()) {return fx;}

    if (req_sent_) {
      fx.cancel_service = current_service_target();
      fx.cancel_token = req_token_;
      req_sent_ = false;
    }
    finish(StartTxOutcome::Canceled, "", evidence_, message, fx);
    return fx;
  }

private:
  static double ns_to_s(int64_t ns)
  {
    return static_cast<double>(ns) * 1e-9;
  }

  ServiceTarget current_service_target() const
  {
    switch (phase_) {
      case start_phase::RESETTING: return ServiceTarget::ScenarioReset;
      case start_phase::RESETTING_PHASE: return ServiceTarget::AirResetPhase;
      case start_phase::RELEASING_CONTROL: return ServiceTarget::AirReleaseControl;
      default: return ServiceTarget::None;
    }
  }

  void enter_phase(uint8_t next_phase, double mono_s, StartTxEffects & fx)
  {
    phase_ = next_phase;
    phase_start_mono_s_ = mono_s;
    subphase_start_mono_s_ = mono_s;
    req_sent_ = false;
    fx.phase_changed = true;
    fx.phase = next_phase;
  }

  void finish(
    StartTxOutcome outcome,
    const std::string & reason_code,
    const std::string & evidence,
    const std::string & message,
    StartTxEffects & fx)
  {
    phase_ = start_phase::IDLE;
    req_sent_ = false;
    fx.finished = true;
    fx.outcome = outcome;
    fx.reason_code = reason_code;
    fx.evidence = evidence;
    fx.message = message;
  }

  void step_wait_scenario_ready(const StartTxSnapshot & snap, StartTxEffects & fx)
  {
    if (snap.have_scenario_ready) {
      if (!snap.scenario_ready) {
        finish(
          StartTxOutcome::Rejected,
          "",
          "",
          "start rejected: scenario_not_ready (initial reset failed)",
          fx);
        return;
      }
      // 场景就绪后以当前 epoch 作为复位前基线
      ep_before_reset_ = snap.current_epoch;
      start_reset_attempt(1, snap, fx);
      return;
    }
    if (snap.mono_s - phase_start_mono_s_ >= cfg_.scenario_ready_wait_s) {
      finish(
        StartTxOutcome::Rejected,
        "",
        "",
        "start rejected: scenario_not_ready (no state on " +
        cfg_.scenario_ready_topic + " within " +
        std::to_string(cfg_.scenario_ready_wait_s) + " s)",
        fx);
    }
  }

  void start_reset_attempt(int attempt, const StartTxSnapshot & snap, StartTxEffects & fx)
  {
    reset_attempt_ = attempt;
    if (phase_ != start_phase::RESETTING) {
      enter_phase(start_phase::RESETTING, snap.mono_s, fx);
    } else {
      subphase_start_mono_s_ = snap.mono_s;
      req_sent_ = false;
    }
    step_service_phase(ServiceTarget::ScenarioReset, snap.reset_service_ready, snap, fx);
  }

  void step_service_phase(
    ServiceTarget target, bool service_ready, const StartTxSnapshot & snap, StartTxEffects & fx)
  {
    if (!req_sent_) {
      if (service_ready) {
        req_sent_ = true;
        req_token_ = ++next_token_;
        req_sent_mono_s_ = snap.mono_s;
        fx.call_service = target;
        fx.request_token = req_token_;
        if (target == ServiceTarget::ScenarioReset) {
          if (reset_request_sequence_ == 0) {reset_request_sequence_ = req_token_;}
          fx.reset_request_sequence = reset_request_sequence_;
        }
        return;
      }
      if (snap.mono_s - subphase_start_mono_s_ >= cfg_.service_wait_s) {
        handle_service_timeout_or_unavailable(target, snap, fx);
      }
      return;
    }

    if (snap.mono_s - req_sent_mono_s_ >= cfg_.reset_call_timeout_s) {
      fx.cancel_service = target;
      fx.cancel_token = req_token_;
      req_sent_ = false;
      handle_service_timeout_or_unavailable(target, snap, fx);
    }
  }

  void handle_service_timeout_or_unavailable(
    ServiceTarget target, const StartTxSnapshot & snap, StartTxEffects & fx)
  {
    switch (target) {
      case ServiceTarget::ScenarioReset:
        handle_reset_outcome(ServiceCallStatus::Indeterminate, {}, snap, fx);
        break;
      case ServiceTarget::AirResetPhase:
        handle_phase_reset_outcome(ServiceCallStatus::Indeterminate, snap, fx);
        break;
      case ServiceTarget::AirReleaseControl:
        handle_release_outcome(ServiceCallStatus::Indeterminate, fx);
        break;
      default:
        break;
    }
  }

  void handle_reset_outcome(
    ServiceCallStatus status, const ResetCommit & commit,
    const StartTxSnapshot & snap, StartTxEffects & fx)
  {
    if (status == ServiceCallStatus::Ok &&
      (commit.epoch < 0 || commit.epoch <= ep_before_reset_ || commit.sim_ns < 0))
    {
      status = ServiceCallStatus::Indeterminate;
    }
    if (status == ServiceCallStatus::Ok) {
      fx.publish_reset_stats = true;
      fx.reset_retries = reset_attempt_ - 1;
      fx.reset_failed = false;
      episode_epoch_ = commit.epoch;
      reset_done_ns_ = commit.sim_ns;
      enter_phase(start_phase::WAITING_EPOCH, snap.mono_s, fx);
      step_waiting_epoch(snap, fx);
      return;
    }

    const int max_attempts = std::max(1, cfg_.reset_max_attempts);
    if (reset_attempt_ < max_attempts) {
      // Only a definite failure authorizes a new reset. A lost reply may have committed.
      if (status == ServiceCallStatus::Failed) {reset_request_sequence_ = 0;}
      start_reset_attempt(reset_attempt_ + 1, snap, fx);
      return;
    }

    fx.publish_reset_stats = true;
    fx.reset_retries = reset_attempt_ - 1;
    fx.reset_failed = true;
    if (status == ServiceCallStatus::Failed) {
      finish(
        StartTxOutcome::InfraFailure,
        "reset_failed",
        "",
        "start rejected: reset_failed",
        fx);
    } else {
      finish(
        StartTxOutcome::Indeterminate,
        "",
        "",
        "start rejected: reset_indeterminate (slow/timeout; state unchanged)",
        fx);
    }
  }

  void step_waiting_epoch(const StartTxSnapshot & snap, StartTxEffects & fx)
  {
    if (snap.current_epoch != episode_epoch_) {
      if (snap.current_epoch > episode_epoch_) {
        reject_epoch("reset_epoch_superseded", fx);
      } else if (snap.mono_s - phase_start_mono_s_ >= cfg_.epoch_wait_s) {
        reject_epoch("reset_epoch_unconfirmed", fx);
      }
      return;
    }

    fx.publish_episode = true;
    fx.episode_epoch = episode_epoch_;

    if (cfg_.air_present) {
      enter_phase(start_phase::RESETTING_PHASE, snap.mono_s, fx);
      step_service_phase(ServiceTarget::AirResetPhase, snap.phase_service_ready, snap, fx);
    } else {
      enter_waiting_gates(snap, fx);
    }
  }

  bool check_confirmed_epoch(const StartTxSnapshot & snap, StartTxEffects & fx)
  {
    if (episode_epoch_ < 0 || phase_ == start_phase::WAITING_EPOCH ||
      snap.current_epoch == episode_epoch_)
    {
      return true;
    }
    reject_epoch("reset_epoch_changed", fx);
    return false;
  }

  void reject_epoch(const char * reason, StartTxEffects & fx)
  {
    if (req_sent_) {
      fx.cancel_service = current_service_target();
      fx.cancel_token = req_token_;
    }
    finish(StartTxOutcome::Indeterminate, "", evidence_,
      std::string("start rejected: ") + reason, fx);
  }

  void handle_phase_reset_outcome(
    ServiceCallStatus status, const StartTxSnapshot & snap, StartTxEffects & fx)
  {
    if (status == ServiceCallStatus::Ok) {
      enter_waiting_gates(snap, fx);
      return;
    }
    if (status == ServiceCallStatus::Failed) {
      finish(
        StartTxOutcome::InfraFailure,
        "phase_reset_failed",
        "",
        "start rejected: phase_reset_failed",
        fx);
      return;
    }
    finish(
      StartTxOutcome::Indeterminate,
      "",
      "",
      "start rejected: phase_reset_indeterminate (slow/timeout; state unchanged)",
      fx);
  }

  void enter_waiting_gates(const StartTxSnapshot & snap, StartTxEffects & fx)
  {
    clock_probe_start_ns_ = snap.sim_ns;
    enter_phase(start_phase::WAITING_GATES, snap.mono_s, fx);
    step_waiting_gates(snap, fx);
  }

  bool gates_ready(const StartTxSnapshot & snap) const
  {
    const int64_t t = snap.sim_ns;
    return t > 0 && t > clock_probe_start_ns_ && t > reset_done_ns_ &&
           snap.have_odom_valid && snap.odom_valid && snap.last_odom_valid_rx_ns >= reset_done_ns_ &&
           ns_to_s(t - snap.last_odom_valid_rx_ns) <= cfg_.odom_valid_max_age_s &&
           snap.have_car && snap.last_car_odom_rx_ns >= reset_done_ns_ &&
           ns_to_s(t - snap.last_car_odom_rx_ns) <= cfg_.odom_valid_max_age_s &&
           snap.have_cmd && snap.last_cmd_rx_ns >= reset_done_ns_ &&
           ns_to_s(t - snap.last_cmd_rx_ns) <= cfg_.cmd_max_age_s;
  }

  std::string format_evidence(
    const StartTxSnapshot & snap, double age_ov, double age_car, double age_cmd) const
  {
    char buf[512];
    std::snprintf(
      buf, sizeof(buf),
      "[evid] reset_done=%.9f now=%.9f clock_probe_start=%.9f world=%s "
      "odom_valid_rx=%.3f(age=%.3f,val=%d) ground_odom_rx=%.3f(age=%.3f) "
      "cmd_rx=%.3f(age=%.3f)",
      ns_to_s(reset_done_ns_), ns_to_s(snap.sim_ns), ns_to_s(clock_probe_start_ns_),
      cfg_.world_name.c_str(),
      ns_to_s(snap.last_odom_valid_rx_ns), age_ov, snap.odom_valid ? 1 : 0,
      ns_to_s(snap.last_car_odom_rx_ns), age_car,
      ns_to_s(snap.last_cmd_rx_ns), age_cmd);
    return std::string(buf);
  }

  void step_waiting_gates(const StartTxSnapshot & snap, StartTxEffects & fx)
  {
    const bool ready = gates_ready(snap);
    const bool timed_out = (snap.mono_s - phase_start_mono_s_ >= cfg_.odom_valid_max_age_s);
    if (!ready && !timed_out) {return;}

    const int64_t t_now = snap.sim_ns;
    const double age_ov = ns_to_s(t_now - snap.last_odom_valid_rx_ns);
    const double age_car = ns_to_s(t_now - snap.last_car_odom_rx_ns);
    const double age_cmd = ns_to_s(t_now - snap.last_cmd_rx_ns);

    const bool ov_fresh = snap.have_odom_valid &&
      snap.last_odom_valid_rx_ns >= reset_done_ns_ && age_ov <= cfg_.odom_valid_max_age_s;
    const bool car_fresh = snap.have_car &&
      snap.last_car_odom_rx_ns >= reset_done_ns_ && age_car <= cfg_.odom_valid_max_age_s;
    const bool cmd_fresh = snap.have_cmd &&
      snap.last_cmd_rx_ns >= reset_done_ns_ && age_cmd <= cfg_.cmd_max_age_s;
    const bool clock_synced = t_now > 0;
    const bool clock_advancing = t_now > clock_probe_start_ns_ && t_now > reset_done_ns_;

    std::string reason;
    if (!clock_synced) {reason = "clock_not_synced";}
    else if (!clock_advancing) {reason = "clock_not_progressing";}
    else if (cfg_.world_name != "agc_world") {reason = "single_world_mismatch";}
    else if (!ov_fresh) {reason = "odom_valid_stale";}
    else if (!snap.odom_valid) {reason = "odom_invalid";}
    else if (!car_fresh) {reason = "ground_odom_stale";}
    else if (!cmd_fresh) {reason = "cmd_vel_loopback_missing";}

    const std::string evid = format_evidence(snap, age_ov, age_car, age_cmd);
    if (!reason.empty()) {
      finish(
        StartTxOutcome::InfraFailure,
        reason,
        evid,
        "start rejected: " + reason + " " + evid,
        fx);
      return;
    }

    evidence_ = evid;
    if (cfg_.air_present) {
      hover_start_sim_ns_ = snap.sim_ns;
      enter_phase(start_phase::WAITING_AIR_HOVER, snap.mono_s, fx);
      step_waiting_air_hover(snap, fx);
    } else {
      finish(StartTxOutcome::Succeeded, "", evidence_, "started: AIR_SEARCH " + evidence_, fx);
    }
  }

  void step_waiting_air_hover(const StartTxSnapshot & snap, StartTxEffects & fx)
  {
    if (episode_epoch_ >= 0 && snap.current_epoch == episode_epoch_ && snap.have_air_odom &&
      (snap.air_z - snap.air_z_min) >= cfg_.air_hover_climb_m)
    {
      enter_phase(start_phase::RELEASING_CONTROL, snap.mono_s, fx);
      step_service_phase(ServiceTarget::AirReleaseControl, snap.release_service_ready, snap, fx);
      return;
    }

    // 悬停等待采用仿真时钟预算：仿真降速或暂停不误杀；时间回退时重锚起点。
    if (snap.sim_ns < hover_start_sim_ns_) {
      hover_start_sim_ns_ = snap.sim_ns;
    }
    const double hover_sim_elapsed_s = ns_to_s(snap.sim_ns - hover_start_sim_ns_);
    if (hover_sim_elapsed_s >= cfg_.air_hover_timeout_s) {
      finish(
        StartTxOutcome::InfraFailure,
        "air_hover_timeout",
        evidence_,
        "start rejected: air_hover_timeout",
        fx);
    }
  }

  void handle_release_outcome(ServiceCallStatus status, StartTxEffects & fx)
  {
    if (status == ServiceCallStatus::Ok) {
      finish(StartTxOutcome::Succeeded, "", evidence_, "started: AIR_SEARCH " + evidence_, fx);
      return;
    }
    if (status == ServiceCallStatus::Failed) {
      finish(
        StartTxOutcome::InfraFailure,
        "release_control_failed",
        evidence_,
        "start rejected: release_control_failed",
        fx);
      return;
    }
    finish(
      StartTxOutcome::Indeterminate,
      "",
      evidence_,
      "start rejected: release_control_indeterminate (slow/timeout; state unchanged)",
      fx);
  }

  StartTxConfig cfg_{};
  uint8_t phase_{start_phase::IDLE};
  double tx_start_mono_s_{0.0};
  double phase_start_mono_s_{0.0};
  double subphase_start_mono_s_{0.0};

  int ep_before_reset_{-1};
  int reset_attempt_{0};
  int episode_epoch_{-1};
  int64_t reset_done_ns_{0};
  int64_t clock_probe_start_ns_{0};
  int64_t hover_start_sim_ns_{0};

  bool req_sent_{false};
  uint64_t req_token_{0};
  uint64_t next_token_{0};
  uint64_t reset_request_sequence_{0};
  double req_sent_mono_s_{0.0};
  std::string evidence_;
};

}  // namespace agc_task

#endif  // AGC_TASK__START_TRANSACTION_HPP_
