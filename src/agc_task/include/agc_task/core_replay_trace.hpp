// Opt-in trace of actual pure-core calls: inputs and online results, in invocation order.
#ifndef AGC_TASK__CORE_REPLAY_TRACE_HPP_
#define AGC_TASK__CORE_REPLAY_TRACE_HPP_

#include <cmath>
#include <fstream>
#include <iomanip>
#include <initializer_list>
#include <limits>
#include <locale>
#include <sstream>
#include <stdexcept>
#include <string>
#include <type_traits>

#include "agc_task/start_transaction.hpp"
#include "agc_task/task_fsm.hpp"

namespace agc_task::core_replay
{
inline constexpr const char * kHeader = "AGC_CORE_TRACE 2";

// Hex keeps arbitrary UTF-8/control characters inside one physical record.
inline void write(std::ostream & out, const std::string & value)
{
  const char * digits = "0123456789abcdef";
  out << '-';
  for (const unsigned char c : value) {out << digits[c >> 4] << digits[c & 15];}
}

inline bool read(std::istream & in, std::string & value)
{
  std::string token;
  if (!(in >> token) || token[0] != '-' || token.size() % 2 == 0) {return false;}
  value.clear();
  for (size_t i = 1; i < token.size(); i += 2) {
    const auto nibble = [](char c) {return c <= '9' ? c - '0' : c - 'a' + 10;};
    const auto good = [](char c) {return (c >= '0' && c <= '9') || (c >= 'a' && c <= 'f');};
    if (!good(token[i]) || !good(token[i + 1])) {return false;}
    value += static_cast<char>(16 * nibble(token[i]) + nibble(token[i + 1]));
  }
  return true;
}

inline bool read(std::istream & in, double & value)
{
  std::string token;
  if (!(in >> token)) {return false;}
  if (token == "inf") {value = std::numeric_limits<double>::infinity(); return true;}
  if (token == "-inf") {value = -std::numeric_limits<double>::infinity(); return true;}
  if (token == "nan" || token == "-nan") {
    value = std::copysign(std::numeric_limits<double>::quiet_NaN(), token[0] == '-' ? -1.0 : 1.0);
    return true;
  }
  std::istringstream field(token);
  field.imbue(std::locale::classic());
  return (field >> value) && field.eof();
}

template<typename T> bool read(std::istream & in, T & value)
{
  return static_cast<bool>(in >> value);
}

template<typename T> void write(std::ostream & out, const T & value)
{
  if constexpr (std::is_enum_v<T> || std::is_same_v<T, uint8_t>) {
    out << static_cast<unsigned>(value);
  } else {out << value;}
}

template<typename T, typename F> void fields(T & v, F f)
{
  using Base = std::remove_const_t<T>;
  if constexpr (std::is_same_v<Base, TaskFsmInputs>) {
    f(v.now_s, v.start_s, v.t_max_s, v.fresh, v.have_target, v.target_conf, v.confidence_min,
      v.current_epoch, v.target_id, v.target_x, v.target_y, v.have_car, v.car_age_s, v.car_x,
      v.car_y, v.have_cmd, v.cmd_age_s, v.cmd_fresh_s, v.d_track_m, v.t_dwell_s,
      v.car_odom_max_age_s, v.tracking_milestone_is_terminal, v.link_loss_reason, v.link_loss_rx_s);
  } else if constexpr (std::is_same_v<Base, TaskFsmDecision>) {
    f(v.state_changed, v.next_state, v.reason, v.terminal, v.dwell_started, v.dwell_interrupted,
      v.dwell_interrupt_reason, v.dwell_segment_s, v.milestone_met_now);
  } else if constexpr (std::is_same_v<Base, StartTxConfig>) {
    f(v.world_name, v.require_scenario_ready, v.scenario_ready_topic, v.scenario_ready_wait_s,
      v.service_wait_s, v.reset_call_timeout_s, v.reset_max_attempts, v.epoch_wait_s,
      v.odom_valid_max_age_s, v.cmd_max_age_s, v.air_present, v.air_hover_climb_m,
      v.air_hover_timeout_s);
  } else if constexpr (std::is_same_v<Base, StartTxSnapshot>) {
    f(v.mono_s, v.sim_ns, v.have_scenario_ready, v.scenario_ready, v.current_epoch,
      v.reset_service_ready, v.phase_service_ready, v.release_service_ready, v.have_odom_valid,
      v.odom_valid, v.last_odom_valid_rx_ns, v.have_car, v.last_car_odom_rx_ns, v.have_cmd,
      v.last_cmd_rx_ns, v.have_air_odom, v.air_z, v.air_z_min);
  } else if constexpr (std::is_same_v<Base, StartTxEffects>) {
    f(v.phase_changed, v.phase, v.call_service, v.request_token, v.reset_request_sequence,
      v.cancel_service, v.cancel_token,
      v.publish_reset_stats, v.reset_retries, v.reset_failed, v.publish_episode, v.episode_epoch,
      v.finished, v.outcome, v.reason_code, v.evidence, v.message);
  }
}

template<typename T> void write_fields(std::ostream & out, const T & value)
{
  fields(value, [&out](const auto & ... args) {((out << ' ', write(out, args)), ...);});
}

template<typename T> bool read_fields(std::istream & in, T & value)
{
  bool ok = false;
  fields(value, [&](auto & ... args) {ok = (read(in, args) && ...);});
  return ok;
}

inline void setup(std::ostream & out)
{
  out.imbue(std::locale::classic());
  out << std::setprecision(std::numeric_limits<double>::max_digits10);
}

class CoreTrace
{
public:
  CoreTrace(const std::string & path, const StartTxConfig & cfg) : out_(path)
  {
    if (!out_) {throw std::runtime_error("cannot open core replay trace: " + path);}
    setup(out_);
    out_ << kHeader << '\n' << "start_config";
    write_fields(out_, cfg);
    out_ << '\n';
  }
  ~CoreTrace() {out_ << "footer " << count_ << '\n';}

  void task_event(const char * name) {row(name) << '\n';}
  void task_force(uint8_t state) {row("task_force") << ' ' << unsigned(state) << '\n';}
  void task_step(const TaskFsmInputs & in, const TaskFsmDecision & result)
  {
    auto & out = row("task_step");
    write_fields(out, in);
    decision(out, result);
  }
  void start_event(const char * event, const StartTxSnapshot & in, const StartTxEffects & result)
  {
    auto & out = row(event);
    write_fields(out, in);
    decision(out, result);
  }
  void start_service(
    uint64_t token, ServiceCallStatus status, const StartTxSnapshot & in,
    const StartTxEffects & result, ResetCommit commit = {})
  {
    auto & out = row("start_service");
    out << ' ' << token << ' ' << unsigned(status) << ' ' << commit.epoch << ' ' << commit.sim_ns;
    write_fields(out, in);
    decision(out, result);
  }
  void start_cancel(const std::string & message, const StartTxEffects & result)
  {
    auto & out = row("start_cancel");
    out << ' ';
    write(out, message);
    decision(out, result);
  }

private:
  std::ostream & row(const char * event)
  {
    out_ << ++count_ << ' ' << event;
    return out_;
  }
  template<typename T> static void decision(std::ostream & out, const T & result)
  {
    out << " =>";
    write_fields(out, result);
    out << '\n';
  }

  std::ofstream out_;
  size_t count_{0};
};
}  // namespace agc_task::core_replay

#endif  // AGC_TASK__CORE_REPLAY_TRACE_HPP_
