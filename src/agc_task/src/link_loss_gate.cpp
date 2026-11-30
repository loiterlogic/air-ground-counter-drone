// link_loss_gate —— 链路中断作用包络（ADR-0015 的行为级距离门）。
// 只发布 `/agc/task/envelope_link_loss`：高度带 ∧ 水平距离门。不发布命令、不算任何裁决。
// 输入失效时不发布（保持「包络停发即失效」的语义）。

#include <algorithm>
#include <cmath>
#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/bool.hpp>
#include <agc_msgs/msg/target_track_array.hpp>

#include "agc_control/qos_profiles.hpp"
#include "agc_control/sim_clock_guard.hpp"

class LinkLossGateNode : public rclcpp::Node
{
public:
  LinkLossGateNode()
  : Node("link_loss_gate"),
    qos_monitor_(get_logger())
  {
    const auto odom_topic = declare_parameter<std::string>("ground_odom_topic", "/agc/ground/odom");
    const auto target_topic = declare_parameter<std::string>("target_topic", "/agc/targets");
    const auto env_topic =
      declare_parameter<std::string>("link_loss_envelope_topic", "/agc/task/envelope_link_loss");
    model_id_ = declare_parameter<std::string>("link_loss_model_id", "behavioral_range_gate");
    min_alt_ = declare_parameter<double>("link_loss_envelope_min_alt_m", 0.0);
    max_alt_ = declare_parameter<double>("link_loss_envelope_max_alt_m", 2.0);
    max_range_ = declare_parameter<double>("link_loss_envelope_max_range_m", 1.0);
    car_max_age_s_ = declare_parameter<double>("car_max_age_s", 0.5);
    target_max_age_s_ = declare_parameter<double>("target_max_age_s", 0.5);
    confidence_min_ = declare_parameter<double>("confidence_min", 0.5);
    rate_hz_ = declare_parameter<double>("rate_hz", 20.0);

    env_pub_ = create_publisher<std_msgs::msg::Bool>(
      env_topic, agc_control::controlCmdQoS(), qos_monitor_.pubOptions(env_topic));

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      odom_topic, agc_control::sensorStreamQoS(), [this](nav_msgs::msg::Odometry::SharedPtr m) {
        car_[0] = m->pose.pose.position.x;
        car_[1] = m->pose.pose.position.y;
        car_[2] = m->pose.pose.position.z;
        car_valid_ = true;
        car_rx_ = now();
      },
      qos_monitor_.subOptions(odom_topic));
    target_sub_ = create_subscription<agc_msgs::msg::TargetTrackArray>(
      target_topic, agc_control::controlCmdQoS(),
      [this](agc_msgs::msg::TargetTrackArray::SharedPtr m) {
        // 空数组 = 本拍无新观测（ADR-0009），保持上一有效航迹，由年龄判失效。
        if (m->tracks.empty()) {return;}
        const auto & p = m->tracks.front().pose.pose.position;
        target_[0] = p.x;
        target_[1] = p.y;
        target_[2] = p.z;
        target_conf_ = m->tracks.front().confidence;
        target_valid_ = true;
        target_rx_ = now();
      },
      qos_monitor_.subOptions(target_topic));

    timer_ = create_timer(
      std::chrono::duration<double>(1.0 / std::max(rate_hz_, 1e-3)), [this]() {tick();});

    clock_guard_.attach(get_clock(), get_logger());
    clock_guard_.trackTimer(timer_);
    clock_guard_.onJump([this](const agc_control::ClockJumpEvent & ev) {
      if (!ev.backward) {return;}
      car_valid_ = false;
      target_valid_ = false;
      car_rx_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
      target_rx_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
    });

    RCLCPP_INFO(get_logger(),
      "link_loss_gate 就绪：model_id=%s 高度=[%.3f, %.3f] m 水平≤%.3f m rate=%.1f Hz",
      model_id_.c_str(), min_alt_, max_alt_, max_range_, rate_hz_);
  }

private:
  void tick()
  {
    const auto t = now();
    const bool car_fresh =
      car_valid_ && agc_control::isFreshAge((t - car_rx_).seconds(), car_max_age_s_);
    const bool target_fresh =
      target_valid_ && agc_control::isFreshAge((t - target_rx_).seconds(), target_max_age_s_) &&
      target_conf_ >= confidence_min_;
    if (!car_fresh || !target_fresh) {return;}   // 停发即失效

    const double h = target_[2] - car_[2];
    const double dist = std::hypot(target_[0] - car_[0], target_[1] - car_[1]);
    std_msgs::msg::Bool b;
    b.data = (h >= min_alt_ && h <= max_alt_ && dist <= max_range_);
    env_pub_->publish(b);
  }

  std::string model_id_;
  double min_alt_{0.0}, max_alt_{2.0}, max_range_{1.0};
  double car_max_age_s_{0.5}, target_max_age_s_{0.5}, confidence_min_{0.5}, rate_hz_{20.0};
  double car_[3]{0.0, 0.0, 0.0};
  double target_[3]{0.0, 0.0, 0.0};
  double target_conf_{0.0};
  bool car_valid_{false}, target_valid_{false};
  rclcpp::Time car_rx_{0, 0, RCL_ROS_TIME};
  rclcpp::Time target_rx_{0, 0, RCL_ROS_TIME};
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr env_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<agc_msgs::msg::TargetTrackArray>::SharedPtr target_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  agc_control::QosEventMonitor qos_monitor_;
  agc_control::SimClockGuard clock_guard_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LinkLossGateNode>());
  rclcpp::shutdown();
  return 0;
}
