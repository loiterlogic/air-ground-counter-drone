// agc_control/sim_clock_guard.hpp —— 仿真时钟跳变防护与定时器/TF 自动复位工具。
// 统一监听 ROS 时钟激活（RCL_ROS_TIME_ACTIVATED）与时钟回退（delta < 0）：
// - 自动对已注册且未取消的 ROSTime 定时器执行 reset()，防止回退后挂起；
// - 自动清空已注册的 tf2 缓存（鸭子类型 clear()），避免 TF_OLD_DATA 污染；
// - 触发节点自定义的缓存/看门狗清理回调。

#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <exception>
#include <functional>
#include <memory>
#include <mutex>
#include <utility>
#include <vector>

#include <rcl/time.h>
#include <rclcpp/clock.hpp>
#include <rclcpp/logger.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/timer.hpp>

namespace agc_control
{

/// 时钟跳变事件摘要（由 rcl_time_jump_t 归一化，便于节点侧直接分流）。
struct ClockJumpEvent
{
  bool ros_time_activated{false};
  bool ros_time_deactivated{false};
  bool backward{false};
  std::int64_t delta_ns{0};

  /// 是否需要复位定时器、TF 缓存与观测/看门狗状态。
  bool needsReset() const noexcept {return ros_time_activated || backward;}
};

/// 统一的年龄新鲜度判据：过滤 NaN/Inf 以及时钟回退导致的负年龄。
inline bool isFreshAge(double age_s, double max_age_s) noexcept
{
  return std::isfinite(age_s) && std::isfinite(max_age_s) &&
         age_s >= 0.0 && age_s <= max_age_s;
}

/// 仿真时钟跳变守卫（适用于 rclcpp::Node 与 rclcpp_lifecycle::LifecycleNode）。
/// 注意：作为节点成员时请声明在依赖其回调状态的字段之后（或析构前显式调用 stop()），
/// 确保节点析构时先注销 jump callback 再销毁业务状态。
class SimClockGuard
{
public:
  using Callback = std::function<void(const ClockJumpEvent &)>;

  SimClockGuard() = default;

  SimClockGuard(rclcpp::Clock::SharedPtr clock, rclcpp::Logger logger)
  {
    attach(std::move(clock), logger);
  }

  ~SimClockGuard() {stop();}

  SimClockGuard(const SimClockGuard &) = delete;
  SimClockGuard & operator=(const SimClockGuard &) = delete;

  /// 绑定到节点时钟；幂等（重复调用先解绑旧句柄）。仅 RCL_ROS_TIME 支持 jump callback。
  void attach(rclcpp::Clock::SharedPtr clock, rclcpp::Logger logger)
  {
    stop();
    std::lock_guard<std::mutex> lock(mtx_);
    clock_ = std::move(clock);
    logger_ = logger;
    if (!clock_ || clock_->get_clock_type() != RCL_ROS_TIME) {
      return;
    }

    rcl_jump_threshold_t threshold{};
    threshold.on_clock_change = true;
    threshold.min_forward.nanoseconds = 0;
    // rcl 约定：min_backward 必须为负值以捕获任意幅度的时钟回退。
    threshold.min_backward.nanoseconds = -1;

    jump_handler_ = clock_->create_jump_callback(
      nullptr,
      [this](const rcl_time_jump_t & jump) noexcept {handlePostJump(jump);},
      threshold);
  }

  /// 主动注销跳变回调（可安全重复调用）。
  void stop() noexcept
  {
    rclcpp::JumpHandler::SharedPtr old_handler;
    {
      std::lock_guard<std::mutex> lock(mtx_);
      old_handler = std::move(jump_handler_);
    }
    old_handler.reset();
  }

  /// 注册受管 ROSTime 定时器（弱引用）：时钟激活或回退时自动对未取消的定时器调用 reset()。
  void trackTimer(const rclcpp::TimerBase::SharedPtr & timer)
  {
    if (!timer) {return;}
    std::lock_guard<std::mutex> lock(mtx_);
    pruneLocked();
    timers_.emplace_back(timer);
  }

  /// 注册受管 TF 缓存（鸭子类型，要求提供 clear()）：时钟激活或回退时自动清空。
  template<typename TfBufferT>
  void trackTfBuffer(const std::shared_ptr<TfBufferT> & buffer)
  {
    if (!buffer) {return;}
    std::weak_ptr<TfBufferT> weak(buffer);
    std::lock_guard<std::mutex> lock(mtx_);
    tf_clearers_.emplace_back([weak = std::move(weak)]() {
      if (auto locked = weak.lock()) {
        locked->clear();
        return true;
      }
      return false;
    });
  }

  /// 注册业务侧状态复位回调（回调须不抛异常；仅在时钟激活/回退/切回系统时钟时触发）。
  void onJump(Callback cb)
  {
    if (!cb) {return;}
    std::lock_guard<std::mutex> lock(mtx_);
    callbacks_.emplace_back(std::move(cb));
  }

  std::uint64_t backwardJumpCount() const noexcept
  {
    std::lock_guard<std::mutex> lock(mtx_);
    return backward_jumps_;
  }

  std::uint64_t activationCount() const noexcept
  {
    std::lock_guard<std::mutex> lock(mtx_);
    return activations_;
  }

private:
  void pruneLocked()
  {
    timers_.erase(
      std::remove_if(timers_.begin(), timers_.end(),
        [](const std::weak_ptr<rclcpp::TimerBase> & w) {return w.expired();}),
      timers_.end());
  }

  void handlePostJump(const rcl_time_jump_t & jump) noexcept
  {
    ClockJumpEvent ev;
    ev.ros_time_activated = (jump.clock_change == RCL_ROS_TIME_ACTIVATED);
    ev.ros_time_deactivated = (jump.clock_change == RCL_ROS_TIME_DEACTIVATED);
    ev.delta_ns = jump.delta.nanoseconds;
    ev.backward = (jump.delta.nanoseconds < 0);

    if (!ev.needsReset() && !ev.ros_time_deactivated) {
      return;
    }

    std::vector<rclcpp::TimerBase::SharedPtr> live_timers;
    std::vector<std::function<bool()>> tf_clearers;
    std::vector<Callback> callbacks;
    rclcpp::Logger logger = rclcpp::get_logger("sim_clock_guard");
    {
      std::lock_guard<std::mutex> lock(mtx_);
      if (ev.ros_time_activated) {++activations_;}
      if (ev.backward) {++backward_jumps_;}
      logger = logger_;
      pruneLocked();
      if (ev.needsReset()) {
        live_timers.reserve(timers_.size());
        for (const auto & w : timers_) {
          if (auto t = w.lock()) {live_timers.push_back(std::move(t));}
        }
        tf_clearers = tf_clearers_;
      }
      callbacks = callbacks_;
    }

    try {
      if (ev.backward) {
        RCLCPP_WARN(
          logger,
          "检测到仿真时钟回退（delta=%.3f s），自动复位 %zu 个定时器与本地状态缓存",
          static_cast<double>(ev.delta_ns) * 1e-9, live_timers.size());
      } else if (ev.ros_time_activated) {
        RCLCPP_INFO(
          logger,
          "仿真时钟已激活（RCL_ROS_TIME_ACTIVATED），同步复位 %zu 个定时器",
          live_timers.size());
      }

      if (ev.needsReset()) {
        for (const auto & t : live_timers) {
          // 仅复位运行中的定时器，避免误唤醒已被主动 cancel() 的定时器。
          if (!t->is_canceled()) {
            t->reset();
          }
        }
        for (const auto & clearer : tf_clearers) {
          (void)clearer();
        }
      }

      for (const auto & cb : callbacks) {
        cb(ev);
      }
    } catch (const std::exception & ex) {
      RCLCPP_ERROR(logger, "时钟跳变回调执行异常：%s", ex.what());
    } catch (...) {
      RCLCPP_ERROR(logger, "时钟跳变回调执行未知异常");
    }
  }

  mutable std::mutex mtx_;
  rclcpp::Clock::SharedPtr clock_;
  rclcpp::Logger logger_{rclcpp::get_logger("sim_clock_guard")};
  rclcpp::JumpHandler::SharedPtr jump_handler_;
  std::vector<std::weak_ptr<rclcpp::TimerBase>> timers_;
  std::vector<std::function<bool()>> tf_clearers_;
  std::vector<Callback> callbacks_;
  std::uint64_t backward_jumps_{0};
  std::uint64_t activations_{0};
};

}  // namespace agc_control
