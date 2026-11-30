// ground_drive_relay —— 地面执行中继。
// 契约唯一命令口 /agc/ground/cmd_vel（TwistStamped，车体系）→ GZ /model/agc_car/cmd_vel。

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>

#include "agc_control/qos_profiles.hpp"
#include "agc_control/sim_clock_guard.hpp"

class GroundDriveRelay : public rclcpp::Node
{
public:
  GroundDriveRelay()
  : Node("ground_drive_relay"),
    qos_monitor_(get_logger())
  {
    in_topic_ = declare_parameter<std::string>("in_topic", "/agc/ground/cmd_vel");
    out_topic_ = declare_parameter<std::string>("out_topic", "/model/agc_car/cmd_vel");
    watchdog_s_ = declare_parameter<double>("watchdog_s", 0.3);
    // 可选 DDS Deadline（ms）；仿真模式下默认 0（避免低 RTF / 暂停误触发），真机可按需开启。
    cmd_deadline_ms_ = std::max<int64_t>(0, declare_parameter<int64_t>("cmd_deadline_ms", 0));
    // —— 新增（默认保守值；由 launch/config 单一注入，ADR-0020 的 #params）——
    expected_frame_id_ = declare_parameter<std::string>("expected_frame_id", "car/base_link");
    max_sample_age_s_ = declare_parameter<double>("max_sample_age_s", 0.5);
    frame_id_tolerance_ = declare_parameter<double>("frame_id_tolerance", 0.05);
    max_linear_velocity_ = declare_parameter<double>("max_linear_velocity", 1.5);
    max_angular_velocity_ = declare_parameter<double>("max_angular_velocity", 2.0);

    pub_ = create_publisher<geometry_msgs::msg::Twist>(
      out_topic_, agc_control::controlCmdQoS(), qos_monitor_.pubOptions(out_topic_));

    agc_control::SubEventHooks cmd_hooks;
    cmd_hooks.on_upstream_lost = [this]() {
      have_ = false;
      pub_->publish(geometry_msgs::msg::Twist{});
    };
    if (cmd_deadline_ms_ > 0) {
      cmd_hooks.on_deadline_missed = [this](const rclcpp::QOSDeadlineRequestedInfo &) {
        have_ = false;
        pub_->publish(geometry_msgs::msg::Twist{});
      };
    }
    sub_ = create_subscription<geometry_msgs::msg::TwistStamped>(
      in_topic_,
      agc_control::controlCmdQoS(std::chrono::milliseconds(cmd_deadline_ms_)),
      [this](geometry_msgs::msg::TwistStamped::SharedPtr m) {on_command(*m);},
      qos_monitor_.subOptions(in_topic_, rclcpp::SubscriptionOptions{}, std::move(cmd_hooks)));
    timer_ = create_timer(
      std::chrono::milliseconds(50), std::bind(&GroundDriveRelay::tick, this));

    clock_guard_.attach(get_clock(), get_logger());
    clock_guard_.trackTimer(timer_);
    clock_guard_.onJump([this](const agc_control::ClockJumpEvent & ev) {
      if (!ev.backward) {return;}
      // 仿真复位时钟回退：清空旧周期指令缓存与 max_stamp_，防止复位后合法新指令被误判为重放。
      have_ = false;
      have_stamp_ = false;
      max_stamp_ = 0.0;
      last_rx_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
    });
  }

private:
  void on_command(const geometry_msgs::msg::TwistStamped & m)
  {
    // (b-1) frame_id 必须为期望车体系（默认 car/base_link，ADR-0020 的 #namespace）；错帧判为链路异常。
    if (m.header.frame_id != expected_frame_id_) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), throttle_clock_, 1000, "reject: unexpected frame_id='%s'",
        m.header.frame_id.c_str());
      return;
    }

    // (b-2) 采样年龄（ROS 钟）：防「上游给出陈旧采样」（延迟/积压）。
    // 注意：ROS 时钟冻结 / 回拨时 (now - stamp) 恒为 0，本规则单独**不足以防时钟异常**，
    // 故须与下面的「stamp 倒退」规则并用。
    const double age = (now() - rclcpp::Time(m.header.stamp)).seconds();
    if (age > max_sample_age_s_) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), throttle_clock_, 1000, "reject: sample age %.3f s > %.3f s",
        age, max_sample_age_s_);
      return;
    }

    // (b-3) stamp 倒退（与时钟无关）：防「时钟冻结/回拨时旧命令重放」（ROS 年龄规则失效的场景）。
    // 维护已接受的最大 stamp；新 stamp 明显小于之（超过容差）即视为旧命令重放 → 拒收。
    const double stamp = rclcpp::Time(m.header.stamp).seconds();
    if (have_stamp_ && stamp < max_stamp_ - frame_id_tolerance_) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), throttle_clock_, 1000, "reject: stamp %.3f s behind max %.3f s (replay?)",
        stamp, max_stamp_);
      return;
    }

    // (c) 有限性：任一分量 NaN/±inf → 上游链路异常，整体拒收。
    const auto & t = m.twist;
    if (!std::isfinite(t.linear.x) || !std::isfinite(t.linear.y) || !std::isfinite(t.linear.z) ||
      !std::isfinite(t.angular.x) || !std::isfinite(t.angular.y) || !std::isfinite(t.angular.z))
    {
      RCLCPP_WARN_THROTTLE(get_logger(), throttle_clock_, 1000, "reject: non-finite twist");
      return;
    }

    // holonomic=false（差速车）：本车只消费 linear.x / angular.z。linear.y≠0 意味着上游用错
    // 模型（holonomic 规划）→ 判为链路异常并**拒收**（保守；若改为清零须在此注明理由）。
    if (std::fabs(t.linear.y) > 1e-6) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), throttle_clock_, 1000, "reject: linear.y=%.3f on holonomic=false car",
        t.linear.y);
      return;
    }

    // (d) 按模型上限限幅（v_max / ω_max 与 agc_sim/config/car.yaml 共享同一事实）。
    const double v = std::clamp(t.linear.x, -max_linear_velocity_, max_linear_velocity_);
    const double w = std::clamp(t.angular.z, -max_angular_velocity_, max_angular_velocity_);
    if (v != t.linear.x || w != t.angular.z) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), throttle_clock_, 1000, "clamp: v %.3f->%.3f, w %.3f->%.3f",
        t.linear.x, v, t.angular.z, w);
    }

    // 接受：仅保留被消费分量（差速车 linear.x / angular.z），其余置零。
    last_.linear.x = v;
    last_.angular.z = w;
    last_.linear.y = last_.linear.z = 0.0;
    last_.angular.x = last_.angular.y = 0.0;
    have_ = true;
    have_stamp_ = true;
    max_stamp_ = std::max(max_stamp_, stamp);
    last_rx_ = now();
    // Zero must reach the sole actuator relay even if the ROS timer's clock is frozen.
    if (v == 0.0 && w == 0.0) {pub_->publish(last_);}
  }

  void tick()
  {
    // 看门狗：在 ROS 仿真时钟域判接收年龄 → 低 RTF / 暂停时不误急停，超时或负年龄即发零速。
    geometry_msgs::msg::Twist out;
    if (have_) {
      const double age_s = (now() - last_rx_).seconds();
      if (age_s >= 0.0 && age_s < watchdog_s_) {
        out = last_;
      }
    }
    pub_->publish(out);
  }

  std::string in_topic_, out_topic_, expected_frame_id_;
  // wall_clock_ok: 日志节流钟（不参与任何控制/超时决策）
  rclcpp::Clock throttle_clock_{RCL_STEADY_TIME};
  double watchdog_s_{0.3};
  int64_t cmd_deadline_ms_{0};
  double max_sample_age_s_{0.5};
  double frame_id_tolerance_{0.05};
  double max_linear_velocity_{1.5};
  double max_angular_velocity_{2.0};
  bool have_{false};
  bool have_stamp_{false};
  double max_stamp_{0.0};
  rclcpp::Time last_rx_{0, 0, RCL_ROS_TIME};
  geometry_msgs::msg::Twist last_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  agc_control::QosEventMonitor qos_monitor_;
  agc_control::SimClockGuard clock_guard_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<GroundDriveRelay>());
  rclcpp::shutdown();
  return 0;
}
