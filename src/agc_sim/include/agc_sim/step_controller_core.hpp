#pragma once

// Zero-ROS, zero-Gazebo pure C++ core for synchronous lockstep simulation stepping.
// Computes exact integer physics-step plans, tracks simulation-clock progression and
// rollback resets, and evaluates downstream perception/safety pipeline barriers.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>

namespace agc_sim
{

struct StepControllerConfig
{
  double physics_dt_s{0.004};
  double default_step_dt_s{0.1};
  double clock_epsilon_s{1e-4};
  double default_wait_timeout_s{15.0};

  // Downstream topic barrier requirements (sim-time lag tolerance & expected period).
  bool require_odom{true};
  bool require_scan{true};
  bool require_safety{true};
  // Navigation is normally published at 2 Hz, independently of physics steps.
  // Keep the asynchronous default: 0.49 s is safe only with controlled map/step phase.
  bool require_map{false};
  double map_max_lag_s{0.55};
  double odom_max_lag_s{0.05};
  double scan_max_lag_s{0.05};
  double safety_max_lag_s{0.075};
};

struct StepPlan
{
  bool valid{false};
  std::uint32_t multi_step{0};
  std::int64_t physics_dt_ns{0};
  std::int64_t step_dt_ns{0};
  bool exact_multiple{false};
  std::int64_t quantization_error_ns{0};
  std::string error;
};

struct TopicCheckpoint
{
  std::uint64_t seq{0};
  std::int64_t stamp_ns{-1};
};

struct BarrierSnapshot
{
  std::int64_t start_sim_ns{0};
  std::int64_t target_sim_ns{0};
  std::int64_t step_dt_ns{0};
  std::uint64_t odom_start_seq{0};
  std::uint64_t scan_start_seq{0};
  std::uint64_t safety_start_seq{0};
  std::uint64_t map_start_seq{0};
  std::uint64_t rollback_count{0};
  bool wait_for_pipeline{true};
};

struct BarrierStatus
{
  bool clock_reached{false};
  bool odom_ready{false};
  bool scan_ready{false};
  bool safety_ready{false};
  bool map_ready{false};
  bool all_ready{false};
  bool rollback_detected{false};
};

inline std::int64_t secondsToNs(double seconds)
{
  if (!std::isfinite(seconds) || seconds < 0.0) {
    return 0;
  }
  return static_cast<std::int64_t>(std::llround(seconds * 1e9));
}

inline StepPlan computeStepPlan(
  std::uint32_t requested_multi_step,
  double default_step_dt_s,
  double physics_dt_s)
{
  StepPlan plan;
  if (!std::isfinite(physics_dt_s) || physics_dt_s <= 0.0) {
    plan.error = "physics_dt_s must be finite and > 0";
    return plan;
  }
  const std::int64_t phys_ns = secondsToNs(physics_dt_s);
  if (phys_ns <= 0) {
    plan.error = "physics_dt_s underflowed to 0 ns";
    return plan;
  }
  plan.physics_dt_ns = phys_ns;

  if (requested_multi_step > 0) {
    plan.multi_step = requested_multi_step;
    plan.step_dt_ns = static_cast<std::int64_t>(requested_multi_step) * phys_ns;
    plan.exact_multiple = true;
    plan.quantization_error_ns = 0;
    plan.valid = true;
    return plan;
  }

  if (!std::isfinite(default_step_dt_s) || default_step_dt_s <= 0.0) {
    plan.error = "default_step_dt_s must be finite and > 0";
    return plan;
  }

  const double raw_steps = default_step_dt_s / physics_dt_s;
  const long long rounded = std::max<long long>(1LL, std::llround(raw_steps));
  if (rounded > static_cast<long long>(std::numeric_limits<std::uint32_t>::max())) {
    plan.error = "computed multi_step exceeds uint32 range";
    return plan;
  }
  plan.multi_step = static_cast<std::uint32_t>(rounded);
  plan.step_dt_ns = static_cast<std::int64_t>(plan.multi_step) * phys_ns;
  const std::int64_t requested_ns = secondsToNs(default_step_dt_s);
  plan.quantization_error_ns = plan.step_dt_ns - requested_ns;
  plan.exact_multiple = (std::llabs(plan.quantization_error_ns) <= 1000LL);
  plan.valid = true;
  return plan;
}

class StepControllerCore
{
public:
  explicit StepControllerCore(const StepControllerConfig & cfg = StepControllerConfig{})
  : cfg_(cfg)
  {
  }

  const StepControllerConfig & config() const {return cfg_;}

  bool hasClock() const {return has_clock_;}
  std::int64_t currentSimNs() const {return current_sim_ns_;}
  std::uint64_t rollbackCount() const {return rollback_count_;}
  bool isPaused() const {return paused_;}

  void setPaused(bool paused) {paused_ = paused;}

  // Returns true if a clock rollback (simulation reset) was detected.
  bool onClock(std::int64_t sim_ns)
  {
    if (sim_ns < 0) {
      return false;
    }
    bool rollback = false;
    if (has_clock_ && sim_ns < current_sim_ns_) {
      rollback = true;
      ++rollback_count_;
      odom_.stamp_ns = -1;
      scan_.stamp_ns = -1;
      safety_.stamp_ns = -1;
      clearMap(sim_ns);
    }
    has_clock_ = true;
    current_sim_ns_ = sim_ns;
    return rollback;
  }

  void onOdom(std::int64_t stamp_ns)
  {
    recordTopic(odom_, stamp_ns);
  }

  void onScan(std::int64_t stamp_ns)
  {
    recordTopic(scan_, stamp_ns);
  }

  void onSafety(std::int64_t stamp_ns)
  {
    recordTopic(safety_, stamp_ns);
  }

  void onResetEpoch(std::int32_t epoch_id)
  {
    if (epoch_id <= reset_epoch_) {return;}
    reset_epoch_ = epoch_id;
    if (map_epoch_ < epoch_id) {
      clearMap(map_floor_ns_);
      map_epoch_ = epoch_id;
    }
  }

  void onNavigationMap(std::int32_t epoch_id, std::int64_t stamp_ns, bool valid)
  {
    if (epoch_id < map_epoch_) {return;}
    if (epoch_id != map_epoch_) {
      // The two latched topics may arrive in either order. A newer map epoch
      // revokes the old map, but cannot authorize readiness until confirmed.
      clearMap(map_floor_ns_);
      map_epoch_ = epoch_id;
    }
    if (!valid || stamp_ns <= 0) {
      map_valid_ = false;
      // Preserve the freshest observed stamp so delayed older maps cannot revive it.
      if (has_clock_ && stamp_ns <= current_sim_ns_) {
        map_.stamp_ns = std::max(map_.stamp_ns, stamp_ns);
      }
      return;
    }
    if (!has_clock_ || stamp_ns <= map_floor_ns_ || stamp_ns <= map_.stamp_ns ||
      stamp_ns > current_sim_ns_ + secondsToNs(cfg_.physics_dt_s))
    {
      // Never hold a far-future sample until it becomes fresh after a rewind.
      return;
    }
    map_valid_ = true;
    map_.stamp_ns = stamp_ns;
    if (map_cadence_anchor_ns_ < 0) {map_cadence_anchor_ns_ = stamp_ns;}
    ++map_.seq;
  }

  bool mapReadyToPause() const
  {
    const auto plan = computeStepPlan(0, cfg_.default_step_dt_s, cfg_.physics_dt_s);
    if (!plan.valid) {return false;}
    // Leave headroom for the first step without requiring a future map for a wide step.
    auto snap = beginStep(plan, false);
    snap.step_dt_ns = std::min(plan.step_dt_ns, secondsToNs(cfg_.map_max_lag_s) / 2);
    snap.target_sim_ns = snap.start_sim_ns + snap.step_dt_ns;
    return evaluateBarrier(snap).map_ready;
  }

  BarrierSnapshot beginStep(const StepPlan & plan, bool wait_for_pipeline) const
  {
    BarrierSnapshot snap;
    snap.start_sim_ns = has_clock_ ? current_sim_ns_ : 0;
    snap.step_dt_ns = plan.step_dt_ns;
    snap.target_sim_ns = snap.start_sim_ns + plan.step_dt_ns;
    snap.odom_start_seq = odom_.seq;
    snap.scan_start_seq = scan_.seq;
    snap.safety_start_seq = safety_.seq;
    snap.map_start_seq = map_.seq;
    snap.rollback_count = rollback_count_;
    snap.wait_for_pipeline = wait_for_pipeline;
    return snap;
  }

  BarrierStatus evaluateBarrier(const BarrierSnapshot & snap) const
  {
    BarrierStatus st;
    if (rollback_count_ != snap.rollback_count) {
      st.rollback_detected = true;
      return st;
    }

    const std::int64_t eps_ns = secondsToNs(cfg_.clock_epsilon_s);
    st.clock_reached = has_clock_ && (current_sim_ns_ + eps_ns >= snap.target_sim_ns);

    st.odom_ready = topicReady(
      odom_, snap.odom_start_seq, snap.target_sim_ns, snap.step_dt_ns,
      secondsToNs(cfg_.odom_max_lag_s), cfg_.require_odom);
    st.scan_ready = topicReady(
      scan_, snap.scan_start_seq, snap.target_sim_ns, snap.step_dt_ns,
      secondsToNs(cfg_.scan_max_lag_s), cfg_.require_scan);
    st.safety_ready = topicReady(
      safety_, snap.safety_start_seq, snap.target_sim_ns, snap.step_dt_ns,
      secondsToNs(cfg_.safety_max_lag_s), cfg_.require_safety);
    const auto map_max_lag_ns = secondsToNs(cfg_.map_max_lag_s);
    st.map_ready = cfg_.require_map && map_valid_ && map_epoch_ == reset_epoch_ &&
      map_.stamp_ns <= current_sim_ns_ &&
      topicReady(
        map_, snap.map_start_seq, snap.target_sim_ns, snap.step_dt_ns, map_max_lag_ns, true) &&
      mapCadenceReady(snap, map_max_lag_ns);

    if (!snap.wait_for_pipeline) {
      st.all_ready = st.clock_reached;
    } else {
      st.all_ready = st.clock_reached && st.odom_ready && st.scan_ready && st.safety_ready &&
        (!cfg_.require_map || st.map_ready);
    }
    return st;
  }

  double resolveTimeoutS(double requested_timeout_s) const
  {
    if (std::isfinite(requested_timeout_s) && requested_timeout_s > 0.0) {
      return requested_timeout_s;
    }
    return cfg_.default_wait_timeout_s;
  }

private:
  bool mapCadenceReady(const BarrierSnapshot & snap, std::int64_t max_lag_ns) const
  {
    constexpr std::int64_t kMapPeriodNs = 500'000'000;
    constexpr std::int64_t kControlPeriodNs = 100'000'000;
    if (max_lag_ns != 490'000'000 || snap.step_dt_ns != kControlPeriodNs) {return true;}

    // The strict 2 Hz profile assumes the publisher/step phases are aligned.
    // The first valid geometry stamp anchors this generation. A later early
    // stamp or self-only refresh cannot shift the boundary or satisfy it.
    const auto elapsed_ns = snap.target_sim_ns - map_cadence_anchor_ns_;
    if (elapsed_ns < kMapPeriodNs) {return true;}
    const auto boundary_ns = snap.target_sim_ns - elapsed_ns % kMapPeriodNs;
    return map_.stamp_ns >= boundary_ns;
  }

  void clearMap(std::int64_t floor_ns)
  {
    map_floor_ns_ = floor_ns;
    map_cadence_anchor_ns_ = -1;
    map_valid_ = false;
    map_.stamp_ns = -1;
  }

  void recordTopic(TopicCheckpoint & cp, std::int64_t stamp_ns)
  {
    ++cp.seq;
    if (stamp_ns > 0) {
      cp.stamp_ns = stamp_ns;
    } else if (has_clock_) {
      cp.stamp_ns = current_sim_ns_;
    }
  }

  static bool topicReady(
    const TopicCheckpoint & cp,
    std::uint64_t start_seq,
    std::int64_t target_sim_ns,
    std::int64_t step_dt_ns,
    std::int64_t max_lag_ns,
    bool required)
  {
    if (!required) {
      return true;
    }
    if (cp.seq == 0 || cp.stamp_ns < 0) {
      return false;
    }
    const bool stamp_fresh = (cp.stamp_ns + max_lag_ns >= target_sim_ns);
    if (!stamp_fresh) {
      return false;
    }
    // When the step window is at least as wide as the topic's max lag window, require
    // an actual post-step message rather than accepting a pre-step cached message.
    if (step_dt_ns >= max_lag_ns) {
      return cp.seq > start_seq;
    }
    return true;
  }

  StepControllerConfig cfg_;
  bool has_clock_{false};
  bool paused_{false};
  std::int64_t current_sim_ns_{0};
  std::uint64_t rollback_count_{0};
  TopicCheckpoint odom_;
  TopicCheckpoint scan_;
  TopicCheckpoint safety_;
  TopicCheckpoint map_;
  std::int32_t reset_epoch_{-1};
  std::int32_t map_epoch_{-1};
  std::int64_t map_floor_ns_{-1};
  std::int64_t map_cadence_anchor_ns_{-1};
  bool map_valid_{false};
};

}  // namespace agc_sim
