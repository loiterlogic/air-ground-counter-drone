// agc_air/agc_lifecycle_node.hpp —— 生命周期节点薄基类（复用 lifecycle managed node 形态，ADR-0038）。
// - 四段语义：`on_configure / on_activate / on_deactivate / on_cleanup`，骨架统一转发。

#pragma once

#include <algorithm>
#include <atomic>
#include <chrono>
#include <memory>
#include <mutex>
#include <string>

#include <bond/msg/constants.hpp>
#include <bondcpp/bond.hpp>
#include <lifecycle_msgs/msg/transition.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

#include "agc_control/qos_profiles.hpp"
#include "agc_control/sim_clock_guard.hpp"

namespace agc_air
{

class AgcLifecycleNode : public rclcpp_lifecycle::LifecycleNode
{
public:
  using CallbackReturn =
    rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

  explicit AgcLifecycleNode(
    const std::string & name,
    const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : rclcpp_lifecycle::LifecycleNode(name, options)
  {
    // bond 心跳周期（0 = 禁用 bond）；由 launch 单一设置（契约 [参数入口]）。
    // **不**置 `bond_disable_heartbeat_timeout`（留给 bondcpp 默认 false）→ 节点侧亦检测
    // manager 失联（与 nav2_util 默认「server 侧不超时」不同，为空中失效停机语义，见 ADR-0038）。
    if (!has_parameter("bond_heartbeat_period")) {
      declare_parameter("bond_heartbeat_period", 0.1);
    }
    bond_heartbeat_period_ = get_parameter("bond_heartbeat_period").as_double();

    if (!has_parameter("bond_heartbeat_timeout")) {
      declare_parameter("bond_heartbeat_timeout", 4.0);
    }
    bond_heartbeat_timeout_ = std::max(1.0, get_parameter("bond_heartbeat_timeout").as_double());
    if (bond_heartbeat_period_ > 0.0) {
      const std::weak_ptr<BondState> weak_state = bond_state_;
      pre_shutdown_ = get_node_base_interface()->get_context()->add_pre_shutdown_callback(
        [weak_state]() {
          if (const auto state = weak_state.lock()) {
            std::lock_guard<std::mutex> lock(state->mutex);
            state->shutting_down = true;
            // Jazzy bondcpp creates a timer on its first break. Do this before
            // rcl invalidates the context; keep object destruction on the node thread.
            if (state->bond) {state->bond->breakBond();}
          }
        });
    }

    qos_monitor_.setLogger(get_logger());

    clock_guard_.attach(get_clock(), get_logger());
    clock_guard_.onJump([this](const agc_control::ClockJumpEvent & ev) {
      on_clock_jump(ev);
    });
  }

  ~AgcLifecycleNode() override
  {
    get_node_base_interface()->get_context()->remove_pre_shutdown_callback(pre_shutdown_);
    qos_monitor_.stop();
    clock_guard_.stop();
    destroyBond();
  }

  /// **幂等**参数声明：已声明则直接读取（对齐 Nav2 `declare_parameter_if_not_declared`；
  /// 使 `cleanup→configure` 二轮**不**抛重复声明异常）。
  /// 注：rclcpp 的**静态类型参数**（以默认值声明）**不可 undeclare**（会抛
  /// `cannot undeclare a statically typed parameter`），故重复配置的幂等性由 `has_parameter`
  /// 守卫承载（Nav2 惯例），cleanup 以**释放资源**（订阅 / 发布器 / 定时器 / 服务）为「注销」。
  template<typename T>
  T declare_param_idempotent(const std::string & name, const T & default_value)
  {
    if (!has_parameter(name)) {
      declare_parameter(name, default_value);
    }
    return get_parameter(name).get_value<T>();
  }

protected:
  /// configure：声明 / 读取参数，创建订阅与（未激活的）发布器
  virtual CallbackReturn on_configure_impl() {return CallbackReturn::SUCCESS;}
  /// activate：建定时器、激活发布器、开始生产数据
  virtual CallbackReturn on_activate_impl() {return CallbackReturn::SUCCESS;}
  /// deactivate：停定时器、停发（**失效停机**）
  virtual CallbackReturn on_deactivate_impl() {return CallbackReturn::SUCCESS;}
  /// cleanup：释放全部资源
  virtual CallbackReturn on_cleanup_impl() {return CallbackReturn::SUCCESS;}
  /// shutdown：**完整清理**（默认复用 cleanup 语义；被管节点可覆写）
  virtual CallbackReturn on_shutdown_impl() {return on_cleanup_impl();}
  /// error：**完整清理**（默认复用 cleanup 语义；被管节点可覆写）
  virtual CallbackReturn on_error_impl() {return on_cleanup_impl();}
  /// bond 断开（manager 失联）→ **失效停机**：默认走真实 lifecycle 转移（deactivate→cleanup）。
  virtual void on_bond_broken()
  {
    RCLCPP_ERROR(get_logger(),
      "与 lifecycle_manager 的 bond 断开 → 失效停机（停止产出控制数据，完整清理）");
    trigger_transition(lifecycle_msgs::msg::Transition::TRANSITION_DEACTIVATE);
    trigger_transition(lifecycle_msgs::msg::Transition::TRANSITION_CLEANUP);
  }

  /// 时钟跳变钩子（仿真时钟激活或回退时由 SimClockGuard 触发；子类按需清理陈旧缓存/看门狗）。
  virtual void on_clock_jump(const agc_control::ClockJumpEvent &) {}

  /// 注册受管 ROSTime 定时器，发生时钟激活/回退时自动复位防挂起。
  void trackSimTimer(const rclcpp::TimerBase::SharedPtr & timer)
  {
    clock_guard_.trackTimer(timer);
  }

  /// 为发布者挂载统一 QoS 错配/类型错配/活性回调。
  rclcpp::PublisherOptions makePubOptions(
    const std::string & topic,
    rclcpp::PublisherOptions base = rclcpp::PublisherOptions{},
    agc_control::PubEventHooks hooks = {}) const
  {
    return qos_monitor_.pubOptions(topic, std::move(base), std::move(hooks));
  }

  /// 为订阅者挂载统一 QoS 错配/类型错配/活性回调。
  rclcpp::SubscriptionOptions makeSubOptions(
    const std::string & topic,
    rclcpp::SubscriptionOptions base = rclcpp::SubscriptionOptions{},
    agc_control::SubEventHooks hooks = {}) const
  {
    return qos_monitor_.subOptions(topic, std::move(base), std::move(hooks));
  }

  agc_control::QosEventMonitor & qosMonitor() noexcept {return qos_monitor_;}
  const agc_control::QosEventMonitor & qosMonitor() const noexcept {return qos_monitor_;}

  /// 创建到 lifecycle_manager 的 bond（对齐 `nav2_util::LifecycleNode::createBond`）。
  void createBond()
  {
    std::lock_guard<std::mutex> lock(bond_state_->mutex);
    if (bond_heartbeat_period_ <= 0.0 || bond_state_->bond || bond_state_->shutting_down) {return;}
    bond_formed_ = false;
    auto & bond = bond_state_->bond;
    bond = std::make_shared<bond::Bond>(
      std::string("bond"), get_name(), shared_from_this(),
      nullptr,  // 失联由看门狗判定，且仅在 bond 曾建立后触发（ADR-0038）。
      [this]() {
        bond_formed_ = true;
        RCLCPP_INFO(get_logger(), "已与 lifecycle_manager 建立 bond（bond formed）");
      });
    bond->setHeartbeatPeriod(bond_heartbeat_period_);
    bond->setHeartbeatTimeout(bond_heartbeat_timeout_);
    bond->start();
  }

  /// 销毁 bond（幂等）
  void destroyBond()
  {
    std::lock_guard<std::mutex> lock(bond_state_->mutex);
    bond_state_->bond.reset();
    bond_formed_ = false;
  }

private:
  CallbackReturn on_configure(const rclcpp_lifecycle::State &) final
  {
    // ADR-0038：bond **不**在 configure 创建——Nav2 manager 只在 activate 时才建立其侧 bond；
    // 在 configure 开始计时会在"配置→激活"间隔 > 4 s 时误触发 broken → 失效停机。
    return on_configure_impl();
  }
  CallbackReturn on_activate(const rclcpp_lifecycle::State &) final
  {
    const CallbackReturn r = on_activate_impl();
    if (r == CallbackReturn::SUCCESS) {
      createBond();   // 与 manager 的 activate 侧 bond 同拍建立
      startBondWatchdog();
    }
    return r;
  }
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) final
  {
    stopBondWatchdog();
    return on_deactivate_impl();
  }
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State &) final
  {
    stopBondWatchdog();
    const CallbackReturn r = on_cleanup_impl();
    destroyBond();
    return r;
  }
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State &) final
  {
    RCLCPP_WARN(get_logger(), "shutdown：完整清理（失效停机，停止产出控制数据）");
    stopBondWatchdog();
    const CallbackReturn r = on_shutdown_impl();
    destroyBond();
    return r;
  }
  CallbackReturn on_error(const rclcpp_lifecycle::State &) final
  {
    RCLCPP_ERROR(get_logger(), "error：完整清理（失效停机，停止产出控制数据）");
    stopBondWatchdog();
    const CallbackReturn r = on_error_impl();
    destroyBond();
    return r;
  }

  void startBondWatchdog()
  {
    std::lock_guard<std::mutex> lock(bond_state_->mutex);
    if (!bond_state_->bond || bond_state_->shutting_down || bond_watchdog_timer_) {return;}
    // wall_clock_ok: 进程级活性探活（bond 心跳走稳态墙钟，仿真暂停期间不误杀，仅检出 manager 进程崩溃）
    bond_watchdog_timer_ = create_wall_timer(
      std::chrono::milliseconds(250), [this]() {checkBondHealth();});
  }
  void stopBondWatchdog()
  {
    if (bond_watchdog_timer_) {
      bond_watchdog_timer_->cancel();
      bond_watchdog_timer_.reset();
    }
  }
  /// 看门狗：**曾建立过**的 bond 断开（manager 死亡）→ 失效停机。
  /// （未建立过即 bond_formed_ 恒 false → 无 manager 的独立运行**不**被误停。）
  void checkBondHealth()
  {
    {
      std::lock_guard<std::mutex> lock(bond_state_->mutex);
      if (!bond_state_->bond || bond_state_->shutting_down ||
        !bond_formed_ || !bond_state_->bond->isBroken())
      {
        return;
      }
    }
    stopBondWatchdog();
    on_bond_broken();
  }
  double bond_heartbeat_period_{0.1};
  double bond_heartbeat_timeout_{4.0};
  struct BondState
  {
    std::mutex mutex;
    std::shared_ptr<bond::Bond> bond;
    bool shutting_down{false};
  };
  std::shared_ptr<BondState> bond_state_{std::make_shared<BondState>()};
  rclcpp::PreShutdownCallbackHandle pre_shutdown_;
  std::atomic<bool> bond_formed_{false};
  rclcpp::TimerBase::SharedPtr bond_watchdog_timer_;
  agc_control::QosEventMonitor qos_monitor_;
  agc_control::SimClockGuard clock_guard_;
};

}  // namespace agc_air
