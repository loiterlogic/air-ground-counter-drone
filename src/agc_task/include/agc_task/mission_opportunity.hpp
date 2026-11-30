// ADR-0021 (g)(h): opportunity integration and evidence, independent of ROS and wall time.
// A span needs consecutive, same-writer samples from both inputs; a lone most-recent
// frame is never extended to finalization. The target predicate uses source-stamp
// freshness (not array arrival time), but only after the array publication made it known.
#ifndef AGC_TASK_MISSION_OPPORTUNITY_HPP_
#define AGC_TASK_MISSION_OPPORTUNITY_HPP_

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <limits>
#include <locale>
#include <optional>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "agc_task/json_value.hpp"

namespace agc_task
{

class MissionOpportunity
{
public:
  using Ns = std::int64_t;
  static constexpr Ns kSecond = 1000000000;
  static constexpr Ns kBudget = 60 * kSecond;
  // Both streams publish heartbeat frames. Even consecutive transport samples cannot
  // certify silence across an arbitrarily long simulation-time gap.
  static constexpr Ns kTargetGap = kSecond;
  static constexpr Ns kStateGap = 2 * kSecond;

  enum class State {Idle, Search, Acquired, Approach, Success, Failed, Captured, Aborted, Infra};

  struct Delivery
  {
    std::string writer;
    std::optional<std::uint64_t> sequence;

    bool follows(const Delivery & previous) const
    {
      return !writer.empty() && writer == previous.writer && sequence && previous.sequence &&
             *sequence > *previous.sequence && *sequence - *previous.sequence == 1;
    }
  };

  struct Interval
  {
    enum class Kind {Visible, NotVisible, MissingTarget, MissingState, InvalidClock, PostTerminal};
    Ns start;
    Ns end;
    Kind kind;
    std::optional<Ns> state_stamp, next_state_stamp;
    std::optional<Ns> array_stamp, observation_stamp, next_array_stamp;
  };

  struct Terminal
  {
    std::optional<Ns> stamp, predecessor_stamp;
    State state;
    std::string reason;
    bool verified;
  };

  struct Result
  {
    std::optional<Ns> t0, start_predecessor_stamp, tau, max_age;
    std::optional<int> episode;
    std::optional<Terminal> terminal;
    std::optional<Ns> known, missing, post, exposure;
    std::optional<double> fraction, lower, upper;
    std::vector<Interval> intervals;
    const char * status{"not_computable"};
    const char * reason{"unverified_ground_approach"};
  };

  explicit MissionOpportunity(double max_age_s = 0.5)
  {
    if (std::isfinite(max_age_s) && max_age_s >= 0.0 &&
      max_age_s < static_cast<double>(std::numeric_limits<Ns>::max() / kSecond))
    {
      max_age_ = static_cast<Ns>(std::llround(max_age_s * kSecond));
    }
  }

  void episode(int id)
  {
    if (id < 0 || (episode_ && id != *episode_)) {episode_inconsistent_ = true;}
    if (id >= 0 && !episode_) {episode_ = id;}
  }

  // Before t0 a reset simply discards evidence from the previous clock domain.
  // After t0 the fixed window cannot be placed on a single verified time axis.
  void clockDiscontinuity()
  {
    if (approach_seen_ || terminal_) {
      clock_invalid_ = true;
    }
    if (!t0_) {
      previous_target_.reset();
      previous_state_.reset();
      targets_.clear();
      states_.clear();
    }
  }

  void breakTargetStream() {target_broken_ = true;}
  void breakStateStream() {state_broken_ = true;}

  void unverifiedState(State value, const std::string & reason)
  {
    breakStateStream();
    if (value == State::Approach) {approach_seen_ = true;}
    if (!terminal_ && isTerminal(value)) {
      terminal_ = Terminal{{}, {}, value, reason, false};
    }
  }

  // array_stamp is the publication's simulation time, observation is the first track's
  // original observation time (null for a verified empty array).
  void target(Ns array_stamp, std::optional<Ns> observation, Delivery delivery)
  {
    if (!usable(array_stamp) || (observation && (!usable(*observation) || *observation > array_stamp)) ||
      (previous_target_ && array_stamp < previous_target_->stamp))
    {
      breakTargetStream();
      return;
    }
    if (previous_target_ && array_stamp > previous_target_->stamp &&
      (!t0_ || previous_target_->stamp < *t0_ + kBudget))
    {
      const bool connected = !target_broken_ && delivery.follows(previous_target_->delivery) &&
        array_stamp - previous_target_->stamp <= kTargetGap;
      targets_.push_back({previous_target_->stamp, array_stamp, previous_target_->observation, connected});
      if (!t0_ && targets_.size() > kMaxPreStartTargetSpans) {targets_.pop_front();}
    }
    previous_target_ = TargetSample{array_stamp, observation, std::move(delivery)};
    target_broken_ = false;
  }

  void state(Ns stamp, State state, std::string reason, Delivery delivery)
  {
    if (!usable(stamp) || (previous_state_ && stamp < previous_state_->stamp)) {
      unverifiedState(state, reason);
      return;
    }
    const auto predecessor = previous_state_ ? std::optional<Ns>{previous_state_->stamp} : std::nullopt;
    const bool connected = previous_state_ && !state_broken_ &&
      delivery.follows(previous_state_->delivery) && stamp - *predecessor <= kStateGap;
    // The task FSM enters GROUND_APPROACH only from TARGET_ACQUIRED. A first
    // transient-local snapshot in GROUND_APPROACH is not a transition timestamp.
    if (!approach_seen_ && !terminal_ && state == State::Approach) {
      approach_seen_ = true;
      if (connected && previous_state_->value == State::Acquired && !clock_invalid_) {
        t0_ = stamp;
        start_predecessor_ = predecessor;
      }
    }
    const bool verified_terminal = isTerminal(state) && connected &&
      active(previous_state_->value) && !reason.empty();
    if (t0_ && !terminal_ && previous_state_ && previous_state_->value == State::Approach &&
      *predecessor < *t0_ + kBudget && stamp > *predecessor)
    {
      states_.push_back({*predecessor, stamp, connected && (state == State::Approach || verified_terminal)});
    }
    if (!terminal_ && isTerminal(state)) {
      terminal_ = Terminal{stamp, predecessor, state, std::move(reason), verified_terminal};
    }
    previous_state_ = StateSample{stamp, state, std::move(delivery)};
    state_broken_ = false;
  }

  Result result() const
  {
    Result out;
    out.t0 = t0_;
    out.start_predecessor_stamp = start_predecessor_;
    out.episode = episode_;
    out.max_age = max_age_;
    out.terminal = terminal_;
    const bool aborted = terminal_ && terminal_->state == State::Aborted;
    const bool infra = terminal_ && terminal_->state == State::Infra;
    if (aborted) {out.reason = "aborted";}
    if (infra) {out.reason = "infra_failure";}
    if (out.terminal) {
      if (clock_invalid_) {out.terminal->verified = false;}
      if (out.terminal->verified) {out.tau = out.terminal->stamp;}
    }
    if (!t0_) {
      if (clock_invalid_ && !aborted && !infra) {out.reason = "clock_discontinuity";}
      return out;
    }
    const Ns end = *t0_ + kBudget;
    if (clock_invalid_) {
      if (!aborted && !infra) {out.reason = "clock_discontinuity";}
      out.known = out.post = out.exposure = 0;
      out.missing = kBudget;
      out.intervals.push_back({*t0_, end, Interval::Kind::InvalidClock, {}, {}, {}, {}, {}});
      if (!aborted && !infra && episode_ && !episode_inconsistent_ && max_age_) {
        out.status = "bounded";
        out.lower = 0.0;
        out.upper = 1.0;
      }
      return out;
    }
    const Ns pre_end = out.tau ? std::min(end, *out.tau) : end;
    if (pre_end < *t0_) {
      out.reason = "inconsistent_timing_or_coverage";
      return out;
    }
    integrate(out, pre_end);
    if (pre_end < end) {
      out.intervals.push_back({pre_end, end, Interval::Kind::PostTerminal, out.tau, {}, {}, {}, {}});
    }
    Ns cursor = *t0_, known = 0, missing = 0, post = 0, exposure = 0;
    for (const auto & span : out.intervals) {
      if (span.start != cursor || span.end <= span.start || span.end > end) {break;}
      const Ns dt = span.end - span.start;
      switch (span.kind) {
        case Interval::Kind::Visible: exposure += dt; [[fallthrough]];
        case Interval::Kind::NotVisible: known += dt; break;
        case Interval::Kind::PostTerminal: post += dt; break;
        default: missing += dt; break;
      }
      cursor = span.end;
    }
    if (cursor != end || known + missing + post != kBudget || post != end - pre_end) {
      out.reason = "inconsistent_timing_or_coverage";
      return out;
    }
    out.known = known;
    out.missing = missing;
    out.post = post;
    out.exposure = exposure;
    // Abnormal termination is not silently treated as a scientific mission outcome,
    // even if abort occurred at or after 60 seconds with 100% observed exposure.
    if (aborted || infra) {return out;}
    if (!episode_ || episode_inconsistent_) {
      out.reason = "unverified_episode_identity";
      return out;
    }
    if (!max_age_) {
      out.reason = "invalid_freshness_threshold";
      return out;
    }
    out.lower = static_cast<double>(exposure) / kBudget;
    out.upper = static_cast<double>(exposure + missing) / kBudget;
    if (missing > 0) {
      out.status = "bounded";
      out.reason = terminal_ && !terminal_->verified ? "unverified_terminal_transition" :
        "missing_preterminal_measurement";
    } else {
      out.status = "computed";
      out.reason = "none";
      out.fraction = out.lower;
    }
    return out;
  }

  static std::string json(const Result & out)
  {
    std::ostringstream os;
    os.imbue(std::locale::classic());
    os << "{\"definition_version\": \"mission_opportunity_v1\""
       << ", \"status\": " << jsonString(out.status) << ", \"reason\": " << jsonString(out.reason)
       << ", \"episode_id\": " << (out.episode ? std::to_string(*out.episode) : "null")
       << ", \"t0_s\": " << nsJson(out.t0) << ", \"tau_s\": " << nsJson(out.tau)
       << ", \"budget_s\": 60, \"target_max_age_s\": " << nsJson(out.max_age)
       << ", \"target_max_gap_s\": " << nsJson(kTargetGap)
       << ", \"state_max_gap_s\": " << nsJson(kStateGap)
       << ", \"start_predecessor_stamp_s\": " << nsJson(out.start_predecessor_stamp)
       << ", \"terminal_evidence\": ";
    if (out.terminal) {
      os << "{\"state\": " << jsonString(stateName(out.terminal->state))
         << ", \"reason_code\": " << jsonString(out.terminal->reason)
         << ", \"stamp_s\": " << nsJson(out.terminal->stamp)
         << ", \"predecessor_stamp_s\": " << nsJson(out.terminal->predecessor_stamp)
         << ", \"transition_verified\": " << jsonBool(out.terminal->verified) << "}";
    } else {os << "null";}
    os << ", \"known_preterminal_s\": " << nsJson(out.known)
       << ", \"missing_preterminal_s\": " << nsJson(out.missing)
       << ", \"post_terminal_budget_s\": " << nsJson(out.post)
       << ", \"opp_exposure_s\": " << nsJson(out.exposure)
       << ", \"mission_opportunity_fraction\": " << fractionJson(out.fraction)
       << ", \"lower_bound\": " << fractionJson(out.lower)
       << ", \"upper_bound\": " << fractionJson(out.upper)
       << ", \"intervals\": [";
    for (std::size_t i = 0; i < out.intervals.size(); ++i) {
      const auto & span = out.intervals[i];
      if (i) {os << ",";}
      const bool known = span.kind == Interval::Kind::Visible || span.kind == Interval::Kind::NotVisible;
      os << "\n      {\"start_s\": " << nsJson(span.start) << ", \"end_s\": " << nsJson(span.end)
         << ", \"kind\": " << jsonString(kindName(span.kind))
         << ", \"predicate_known\": " << jsonBool(known)
         << ", \"predicate_visible\": " << (known ? jsonBool(span.kind == Interval::Kind::Visible) : "null")
         << ", \"state_stamp_s\": " << nsJson(span.state_stamp)
         << ", \"next_state_stamp_s\": " << nsJson(span.next_state_stamp)
         << ", \"target_array_stamp_s\": " << nsJson(span.array_stamp)
         << ", \"target_observation_stamp_s\": " << nsJson(span.observation_stamp)
         << ", \"next_target_array_stamp_s\": " << nsJson(span.next_array_stamp) << "}";
    }
    return os.str() + (out.intervals.empty() ? "]}" : "\n    ]}");
  }

private:
  struct TargetSample {Ns stamp; std::optional<Ns> observation; Delivery delivery;};
  struct StateSample {Ns stamp; State value; Delivery delivery;};
  struct TargetSpan {Ns start, end; std::optional<Ns> observation; bool connected;};
  struct StateSpan {Ns start, end; bool connected;};
  static constexpr std::size_t kMaxPreStartTargetSpans = 12000;

  static bool usable(Ns stamp) {return stamp > 0 && stamp <= std::numeric_limits<Ns>::max() - kBudget;}
  static bool active(State state)
  {return state == State::Search || state == State::Acquired || state == State::Approach;}
  static bool isTerminal(State state) {return state != State::Idle && !active(state);}

  void integrate(Result & out, Ns end) const
  {
    auto target = targets_.begin();
    auto state = states_.begin();
    for (Ns t = *t0_, next = t; t < end; t = next) {
      while (target != targets_.end() && target->end <= t) {++target;}
      while (state != states_.end() && state->end <= t) {++state;}
      next = end;
      Interval span{t, end, Interval::Kind::MissingState, {}, {}, {}, {}, {}};
      bool state_known = false, target_known = false;
      if (state != states_.end()) {
        if (state->start <= t) {
          span.state_stamp = state->start;
          span.next_state_stamp = state->end;
          next = std::min(next, state->end);
          state_known = state->connected;
        } else {next = std::min(next, state->start);}
      }
      if (target != targets_.end()) {
        if (target->start <= t) {
          span.array_stamp = target->start;
          span.observation_stamp = target->observation;
          span.next_array_stamp = target->end;
          next = std::min(next, target->end);
          target_known = target->connected && max_age_.has_value();
        } else {next = std::min(next, target->start);}
      } else if (previous_target_ && previous_target_->stamp <= t) {
        span.array_stamp = previous_target_->stamp;
        span.observation_stamp = previous_target_->observation;
      } else if (previous_target_) {
        next = std::min(next, previous_target_->stamp);
      }
      if (!span.state_stamp && previous_state_ && previous_state_->stamp <= t) {
        span.state_stamp = previous_state_->stamp;
      }
      if (state_known) {
        span.kind = Interval::Kind::MissingTarget;
        if (target_known) {
          span.kind = Interval::Kind::NotVisible;
          if (span.observation_stamp && t - *span.observation_stamp < *max_age_) {
            // Freshness expires inside a heartbeat span; exact integer nanoseconds preserve coverage.
            next = t + std::min(next - t, *max_age_ - (t - *span.observation_stamp));
            span.kind = Interval::Kind::Visible;
          }
        }
      }
      span.end = next;
      out.intervals.push_back(span);
    }
  }

  static const char * stateName(State state)
  {
    switch (state) {
      case State::Idle: return "IDLE";
      case State::Search: return "AIR_SEARCH";
      case State::Acquired: return "TARGET_ACQUIRED";
      case State::Approach: return "GROUND_APPROACH";
      case State::Success: return "TRACKING_SUCCESS";
      case State::Failed: return "MISSION_FAILED";
      case State::Captured: return "CAPTURE_CONFIRMED";
      case State::Aborted: return "ABORTED";
      case State::Infra: return "INFRA_FAILURE";
    }
    return "UNKNOWN";
  }

  static const char * kindName(Interval::Kind kind)
  {
    switch (kind) {
      case Interval::Kind::Visible: return "visible";
      case Interval::Kind::NotVisible: return "not_visible";
      case Interval::Kind::MissingTarget: return "unverified_target_stream";
      case Interval::Kind::MissingState: return "unverified_state_stream";
      case Interval::Kind::InvalidClock: return "clock_discontinuity";
      case Interval::Kind::PostTerminal: return "post_terminal";
    }
    return "unknown";
  }

  static std::string nsJson(std::optional<Ns> v)
  {
    if (!v) {return "null";}
    const auto subsecond = std::to_string(kSecond + *v % kSecond).substr(1);
    return std::to_string(*v / kSecond) + "." + subsecond;
  }

  static std::string fractionJson(std::optional<double> v)
  {
    if (!v) {return "null";}
    std::ostringstream os;
    os.imbue(std::locale::classic());
    os.precision(std::numeric_limits<double>::max_digits10);
    os << *v;
    return os.str();
  }

  std::optional<Ns> max_age_, t0_, start_predecessor_;
  std::optional<int> episode_;
  std::optional<Terminal> terminal_;
  std::optional<TargetSample> previous_target_;
  std::optional<StateSample> previous_state_;
  std::deque<TargetSpan> targets_;
  std::vector<StateSpan> states_;
  bool target_broken_{false}, state_broken_{false}, clock_invalid_{false};
  bool approach_seen_{false}, episode_inconsistent_{false};
};

}  // namespace agc_task

#endif  // AGC_TASK_MISSION_OPPORTUNITY_HPP_
