// agc_sim/cmd_deadman_core.hpp —— GZ 侧末端失效停车守门人纯核（零 ROS / Gazebo 依赖）。
// 所有超时与回退判定严格运行在 Gazebo 仿真时钟域（_info.simTime），彻底与宿主机墙钟解耦。

#pragma once

#include <chrono>
#include <cstdint>
#include <deque>

namespace agc_sim
{

template<typename TwistT>
struct DeadmanStepResult
{
  bool should_publish{false};
  bool forwarded{false};
  bool sim_time_reset{false};
  TwistT cmd{};
  std::chrono::nanoseconds intent_age{0};
  bool expired{false};
};

/// 仿真时钟域失效停车纯核：
/// - `onIntent` 只缓存意图并置位 `pending_rx_`，不读取任何墙钟；
/// - `step` 在 `PreUpdate` 中统一用 `_info.simTime` 盖接收时间戳并做超时判定；
/// - 可选 `delay_`（默认 0）在仿真时钟域模拟执行器传输滞后，世界复位时自动清空；
/// - `_info.paused` 为真时冻结状态且不发命令；
/// - `_info.simTime` 回退时自动复位看门狗并丢弃旧周期未刷新指令。
template<typename TwistT>
class CmdDeadmanCore
{
public:
  using Duration = std::chrono::nanoseconds;

  explicit CmdDeadmanCore(
    Duration timeout = std::chrono::milliseconds(300),
    Duration delay = Duration::zero())
  : timeout_(timeout),
    delay_(delay > Duration::zero() ? delay : Duration::zero())
  {
  }

  void setTimeout(Duration timeout) {timeout_ = timeout;}
  Duration timeout() const {return timeout_;}

  void setDelay(Duration delay)
  {
    delay_ = delay > Duration::zero() ? delay : Duration::zero();
    delay_queue_.clear();
    have_active_cmd_ = false;
  }
  Duration delay() const {return delay_;}

  void onIntent(const TwistT & cmd)
  {
    last_cmd_ = cmd;
    have_cmd_ = true;
    pending_rx_ = true;
  }

  DeadmanStepResult<TwistT> step(Duration sim_time, bool paused)
  {
    DeadmanStepResult<TwistT> res;
    if (paused) {
      return res;
    }

    if (has_last_step_ && sim_time < last_step_sim_) {
      res.sim_time_reset = true;
      // 仿真时钟回退（世界复位）：清空旧周期遗留意图与延迟队列，防止复位后继续执行旧速度。
      if (!pending_rx_) {
        have_cmd_ = false;
      }
      has_rx_sim_ = false;
      delay_queue_.clear();
      have_active_cmd_ = false;
    }
    last_step_sim_ = sim_time;
    has_last_step_ = true;

    if (pending_rx_) {
      last_rx_sim_ = sim_time;
      has_rx_sim_ = true;
      pending_rx_ = false;
      if (delay_ > Duration::zero()) {
        delay_queue_.push_back(DelayedCmd{sim_time + delay_, last_cmd_});
      }
    }

    if (delay_ > Duration::zero()) {
      while (!delay_queue_.empty() && delay_queue_.front().deliver_at <= sim_time) {
        active_cmd_ = delay_queue_.front().cmd;
        have_active_cmd_ = true;
        delay_queue_.pop_front();
      }
    }

    res.should_publish = true;
    if (have_cmd_ && has_rx_sim_) {
      const auto age = sim_time - last_rx_sim_;
      res.intent_age = age;
      res.expired = age >= timeout_;
      if (age >= Duration::zero() && !res.expired) {
        if (delay_ == Duration::zero()) {
          res.forwarded = true;
          res.cmd = last_cmd_;
          return res;
        }
        if (have_active_cmd_) {
          res.forwarded = true;
          res.cmd = active_cmd_;
          return res;
        }
        return res;
      }
    }
    // 否则返回默认零速（res.cmd 保持值初始化）；看门狗过期时同步清空滞后队列防陈旧重放。
    delay_queue_.clear();
    have_active_cmd_ = false;
    return res;
  }

private:
  struct DelayedCmd
  {
    Duration deliver_at{Duration::zero()};
    TwistT cmd{};
  };

  Duration timeout_{std::chrono::milliseconds(300)};
  Duration delay_{Duration::zero()};
  TwistT last_cmd_{};
  TwistT active_cmd_{};
  std::deque<DelayedCmd> delay_queue_;
  bool have_cmd_{false};
  bool have_active_cmd_{false};
  bool pending_rx_{false};
  bool has_rx_sim_{false};
  bool has_last_step_{false};
  Duration last_rx_sim_{Duration::zero()};
  Duration last_step_sim_{Duration::zero()};
};

}  // namespace agc_sim
