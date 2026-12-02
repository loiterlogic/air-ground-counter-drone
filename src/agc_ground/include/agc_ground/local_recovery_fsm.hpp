// C++ ADR-0054 stuck recovery FSM for standalone C++ command sources (local_controller_node).
// Reuses agc_ground::progress::Monitor so the 6 shared stall criteria and 4 classification
// literals remain single-source with progress_monitor.hpp and agc_rl/recovery.py.
// Zero ROS dependency.
#ifndef AGC_GROUND__LOCAL_RECOVERY_FSM_HPP_
#define AGC_GROUND__LOCAL_RECOVERY_FSM_HPP_

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>

#include "agc_ground/progress_monitor.hpp"

namespace agc_ground
{

struct LocalRecoveryParams
{
  progress::Params monitor{};
  double replan_wait_s{2.0};
  double verify_s{2.0};
  double cooldown_s{1.0};
  int max_attempts{2};
  double total_budget_s{20.0};
};

struct LocalRecoveryInput
{
  double now_s{0.0};
  bool authorized{false};
  bool inputs_trusted{false};
  bool at_goal{false};
  double cmd_v{0.0};
  double cmd_w{0.0};
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
  bool safety_non_driving{false};
  std::string path_id;
  bool episode_changed{false};
  bool degraded_perception{false};
  bool reverse_active{false};
};

struct LocalRecoveryDecision
{
  std::string state{"NORMAL"};
  std::string classification{progress::kIdle};
  std::string action{"track"};   // track | stop | replan
  bool replan_request{false};
  bool latched{false};
  bool safety_stop{false};
  int attempts{0};
  int max_attempts{2};
  int replan_requests{0};
  double stalled_s{0.0};
  double progress_m{0.0};
  double progress_rad{0.0};
  double event_elapsed_s{0.0};
  double budget_left_s{20.0};
  std::string reason;
  int events_total{0};
  int events_recovered{0};
  int events_failed{0};
  std::string path_id;
};

class LocalRecoveryFsm
{
public:
  explicit LocalRecoveryFsm(const LocalRecoveryParams & p = LocalRecoveryParams())
  : params_(p), monitor_(p.monitor)
  {
    reset();
  }

  void reset()
  {
    monitor_.reset();
    state_ = "NORMAL";
    classification_ = progress::kIdle;
    attempts_ = 0;
    replan_requests_ = 0;
    state_enter_s_ = 0.0;
    event_start_s_ = 0.0;
    verify_x_ = 0.0;
    verify_y_ = 0.0;
    verify_path_id_.clear();
    last_path_id_.clear();
    replan_sent_in_state_ = false;
    latched_while_degraded_ = false;
    prev_degraded_ = false;
    have_now_ = false;
    last_now_s_ = 0.0;
  }

  LocalRecoveryDecision step(const LocalRecoveryInput & in)
  {
    LocalRecoveryDecision d;
    d.max_attempts = params_.max_attempts;
    d.events_total = events_total_;
    d.events_recovered = events_recovered_;
    d.events_failed = events_failed_;
    d.path_id = in.path_id;
    d.safety_stop = in.safety_non_driving;

    if (in.episode_changed) {
      reset();
    }
    if (!std::isfinite(in.now_s)) {
      d.state = state_;
      d.classification = "input_invalid";
      d.action = "stop";
      d.reason = "non_finite_time";
      return d;
    }
    if (have_now_ && in.now_s < last_now_s_) {
      reset();
    }
    const bool time_advanced = !have_now_ || in.now_s > last_now_s_;
    have_now_ = true;
    last_now_s_ = in.now_s;

    // ADR-0064: single-shot release of FAILED_STOP when recovering from degraded perception to FULL.
    if (state_ == "FAILED_STOP" && latched_while_degraded_ &&
      prev_degraded_ && !in.degraded_perception)
    {
      reset();
      have_now_ = true;
      last_now_s_ = in.now_s;
    }
    prev_degraded_ = in.degraded_perception;

    // Priority 1: untrusted inputs or unauthorized -> zero-velocity idle.
    if (!in.inputs_trusted) {
      d.state = state_;
      d.classification = "input_invalid";
      d.action = "stop";
      d.latched = (state_ == "FAILED_STOP");
      d.reason = "inputs_untrusted";
      return d;
    }
    if (!in.authorized) {
      if (state_ != "FAILED_STOP") {
        monitor_.reset();
        state_ = "NORMAL";
      }
      d.state = state_;
      d.classification = progress::kIdle;
      d.action = "stop";
      d.latched = (state_ == "FAILED_STOP");
      d.reason = "unauthorized";
      return d;
    }
    // Priority 2: at goal.
    if (in.at_goal) {
      if (state_ != "FAILED_STOP") {
        monitor_.reset();
        state_ = "NORMAL";
      }
      d.state = state_;
      d.classification = "at_goal";
      d.action = "stop";
      d.latched = (state_ == "FAILED_STOP");
      d.reason = "at_goal";
      return d;
    }
    // Priority 3: latched FAILED_STOP.
    if (state_ == "FAILED_STOP") {
      d.state = "FAILED_STOP";
      d.classification = "budget_exhausted";
      d.action = "stop";
      d.latched = true;
      d.attempts = attempts_;
      d.replan_requests = replan_requests_;
      d.budget_left_s = 0.0;
      d.reason = "failed_stop_latched";
      return d;
    }

    // Update shared progress monitor on simulation time advancement.
    progress::Sample sample;
    sample.now_s = in.now_s;
    sample.x = in.x;
    sample.y = in.y;
    sample.yaw = in.yaw;
    sample.cmd_v = in.cmd_v;
    sample.cmd_w = in.cmd_w;
    sample.safety_non_driving = in.safety_non_driving;
    const auto & mon = monitor_.step(sample);
    d.stalled_s = mon.stalled_s;
    d.progress_m = mon.progress_m;
    d.progress_rad = mon.progress_rad;

    if (!time_advanced) {
      d.state = state_;
      d.classification = classification_;
      d.action = (state_ == "RECOVER_REPLAN") ? "replan" : "track";
      d.attempts = attempts_;
      d.replan_requests = replan_requests_;
      d.reason = "sim_paused";
      return d;
    }

    // Check total recovery budget when inside an active recovery event.
    if (state_ == "RECOVER_REPLAN" || state_ == "VERIFY") {
      const double elapsed = in.now_s - event_start_s_;
      d.event_elapsed_s = elapsed;
      d.budget_left_s = std::max(0.0, params_.total_budget_s - elapsed);
      if (elapsed >= params_.total_budget_s) {
        return latchFailedStop(in, d, "total_budget_exhausted");
      }
    }

    if (state_ == "NORMAL") {
      classification_ = mon.classification;
      if (mon.state == "SUSPECTED" && !in.reverse_active) {
        state_ = "SUSPECTED";
        state_enter_s_ = in.now_s;
        event_start_s_ = in.now_s;
        attempts_ = 0;
        ++events_total_;
        d.events_total = events_total_;
        // Immediately enter first recovery replan attempt (ADR-0054).
        return enterReplan(in, d, mon.classification);
      }
      d.state = "NORMAL";
      d.classification = mon.classification;
      d.action = "track";
      d.reason = "normal";
      last_path_id_ = in.path_id;
      return d;
    }

    if (state_ == "RECOVER_REPLAN") {
      const bool got_new_path = !in.path_id.empty() && in.path_id != verify_path_id_;
      const double wait_s = in.now_s - state_enter_s_;
      if (got_new_path || wait_s >= params_.replan_wait_s) {
        state_ = "VERIFY";
        state_enter_s_ = in.now_s;
        verify_x_ = in.x;
        verify_y_ = in.y;
        d.state = "VERIFY";
        d.classification = "recovering";
        d.action = "track";
        d.attempts = attempts_;
        d.replan_requests = replan_requests_;
        d.reason = got_new_path ? "new_path_verify" : "replan_wait_elapsed";
        last_path_id_ = in.path_id;
        return d;
      }
      d.state = "RECOVER_REPLAN";
      d.classification = "recovering";
      d.action = "replan";
      d.replan_request = !replan_sent_in_state_;
      replan_sent_in_state_ = true;
      d.attempts = attempts_;
      d.replan_requests = replan_requests_;
      d.reason = "awaiting_replan";
      return d;
    }

    if (state_ == "VERIFY") {
      const double moved = std::hypot(in.x - verify_x_, in.y - verify_y_);
      const double verify_elapsed = in.now_s - state_enter_s_;
      if (moved >= params_.monitor.progress_translation_m) {
        ++events_recovered_;
        d.events_recovered = events_recovered_;
        state_ = "COOLDOWN";
        state_enter_s_ = in.now_s;
        monitor_.reset();
        d.state = "COOLDOWN";
        d.classification = "recovered";
        d.action = "track";
        d.attempts = attempts_;
        d.replan_requests = replan_requests_;
        d.reason = "verified_translation";
        return d;
      }
      if (verify_elapsed >= params_.verify_s) {
        if (attempts_ >= params_.max_attempts) {
          return latchFailedStop(in, d, "max_attempts_exhausted");
        }
        return enterReplan(in, d, mon.classification);
      }
      d.state = "VERIFY";
      d.classification = "recovering";
      d.action = "track";
      d.attempts = attempts_;
      d.replan_requests = replan_requests_;
      d.reason = "verifying_progress";
      return d;
    }

    if (state_ == "COOLDOWN") {
      if (in.now_s - state_enter_s_ >= params_.cooldown_s) {
        state_ = "NORMAL";
        d.state = "NORMAL";
        d.classification = progress::kIdle;
        d.action = "track";
        d.reason = "cooldown_complete";
        return d;
      }
      d.state = "COOLDOWN";
      d.classification = "recovered";
      d.action = "track";
      d.reason = "cooldown";
      return d;
    }

    d.state = state_;
    d.classification = classification_;
    d.action = "track";
    return d;
  }

  const std::string & state() const {return state_;}

private:
  LocalRecoveryDecision enterReplan(
    const LocalRecoveryInput & in, LocalRecoveryDecision d, const std::string & cls)
  {
    ++attempts_;
    ++replan_requests_;
    state_ = "RECOVER_REPLAN";
    classification_ = cls;
    state_enter_s_ = in.now_s;
    verify_path_id_ = in.path_id;
    replan_sent_in_state_ = true;

    d.state = "RECOVER_REPLAN";
    d.classification = cls;
    d.action = "replan";
    d.replan_request = true;
    d.attempts = attempts_;
    d.replan_requests = replan_requests_;
    d.reason = "recovery_replan_" + cls;
    return d;
  }

  LocalRecoveryDecision latchFailedStop(
    const LocalRecoveryInput & in, LocalRecoveryDecision d, const std::string & reason)
  {
    state_ = "FAILED_STOP";
    classification_ = "budget_exhausted";
    latched_while_degraded_ = in.degraded_perception;
    ++events_failed_;
    d.state = "FAILED_STOP";
    d.classification = "budget_exhausted";
    d.action = "stop";
    d.latched = true;
    d.attempts = attempts_;
    d.replan_requests = replan_requests_;
    d.budget_left_s = 0.0;
    d.events_failed = events_failed_;
    d.reason = reason;
    return d;
  }

  LocalRecoveryParams params_;
  progress::Monitor monitor_;
  std::string state_{"NORMAL"};
  std::string classification_{progress::kIdle};
  int attempts_{0};
  int replan_requests_{0};
  double state_enter_s_{0.0};
  double event_start_s_{0.0};
  double verify_x_{0.0};
  double verify_y_{0.0};
  std::string verify_path_id_;
  std::string last_path_id_;
  bool replan_sent_in_state_{false};
  bool latched_while_degraded_{false};
  bool prev_degraded_{false};
  bool have_now_{false};
  double last_now_s_{0.0};
  int events_total_{0};
  int events_recovered_{0};
  int events_failed_{0};
};

}  // namespace agc_ground

#endif  // AGC_GROUND__LOCAL_RECOVERY_FSM_HPP_
