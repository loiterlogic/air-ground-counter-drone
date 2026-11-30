#include "agc_air/kinematic_backend.hpp"

#include <algorithm>
#include <cmath>
#include <utility>
#include <Eigen/Geometry>

namespace agc_air
{

KinematicBackend::KinematicBackend(
  rclcpp_lifecycle::LifecycleNode & node, agc_control::QosEventMonitor & qos_monitor,
  std::string odom_topic, std::string status_topic, std::string world_frame,
  std::string base_frame, const Eigen::Vector3d & origin, double yaw)
: node_(node), qos_monitor_(qos_monitor), odom_topic_(std::move(odom_topic)),
  status_topic_(std::move(status_topic)), position_(origin), yaw_(yaw)
{
  odom_.header.frame_id = std::move(world_frame);
  odom_.child_frame_id = std::move(base_frame);
}

void KinematicBackend::configure()
{
  odom_pub_ = node_.create_publisher<nav_msgs::msg::Odometry>(
    odom_topic_, agc_control::sensorStreamQoS(), qos_monitor_.pubOptions(odom_topic_));
  status_pub_ = node_.create_publisher<agc_msgs::msg::AirVehicleStatus>(
    status_topic_, agc_control::controlCmdQoS(), qos_monitor_.pubOptions(status_topic_));
  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(node_);
}

void KinematicBackend::activate()
{
  odom_pub_->on_activate();
  status_pub_->on_activate();
  active_ = true;
  onClockJump();
}

void KinematicBackend::deactivate()
{
  active_ = armed_ = offboard_ = false;
  odom_pub_->on_deactivate();
  status_pub_->on_deactivate();
}

void KinematicBackend::onClockJump()
{
  last_sample_ = node_.now();
  if (active_) {publishTelemetry();}
}

void KinematicBackend::publishSetpoint(
  const Eigen::Vector3d & target, const Eigen::Vector3d &, const Eigen::Vector3d &, double yaw)
{
  if (!active_) {return;}
  const auto time = node_.now();
  // A bounded first-order position loop; never integrate a paused/jumped clock as one long step.
  const double dt = std::clamp((time - last_sample_).seconds(), 0.0, 0.05);
  const Eigen::Vector3d previous = position_;
  const double previous_yaw = yaw_;
  if (armed_ && offboard_) {
    position_ += (1.0 - std::exp(-3.0 * dt)) * (target - position_);
    const double error = std::remainder(yaw - yaw_, 2.0 * M_PI);
    yaw_ = std::remainder(yaw_ + std::clamp(error, -2.0 * dt, 2.0 * dt), 2.0 * M_PI);
  }
  Eigen::Vector3d body_velocity = Eigen::Vector3d::Zero();
  double yaw_rate = 0.0;
  if (dt > 0.0) {
    const Eigen::AngleAxisd inverse_yaw(-yaw_, Eigen::Vector3d::UnitZ());
    body_velocity = inverse_yaw * ((position_ - previous) / dt);
    yaw_rate = std::remainder(yaw_ - previous_yaw, 2.0 * M_PI) / dt;
  }
  publishTelemetry(body_velocity, yaw_rate);
}

void KinematicBackend::publishTelemetry(const Eigen::Vector3d & body_velocity, double yaw_rate)
{
  if (!active_) {return;}
  last_sample_ = node_.now();
  odom_.header.stamp = last_sample_;
  odom_.pose.pose.position.x = position_.x();
  odom_.pose.pose.position.y = position_.y();
  odom_.pose.pose.position.z = position_.z();
  odom_.pose.pose.orientation.z = std::sin(yaw_ / 2.0);
  odom_.pose.pose.orientation.w = std::cos(yaw_ / 2.0);
  odom_.twist.twist.linear.x = body_velocity.x();
  odom_.twist.twist.linear.y = body_velocity.y();
  odom_.twist.twist.linear.z = body_velocity.z();
  odom_.twist.twist.angular.z = yaw_rate;
  odom_pub_->publish(odom_);

  geometry_msgs::msg::TransformStamped tf;
  tf.header = odom_.header;
  tf.child_frame_id = odom_.child_frame_id;
  tf.transform.translation.x = position_.x();
  tf.transform.translation.y = position_.y();
  tf.transform.translation.z = position_.z();
  tf.transform.rotation = odom_.pose.pose.orientation;
  tf_broadcaster_->sendTransform(tf);

  agc_msgs::msg::AirVehicleStatus status;
  status.header = odom_.header;
  status.schema_version = status.VERSION;
  status.armed = armed_;
  status.offboard = offboard_;
  status.preflight_pass = true;
  status.ekf_valid = true;
  status.backend_mode = "kinematic_uav";
  status.failsafe = false;
  status.nav_state = offboard_ ? status.NAV_OFFBOARD : status.NAV_OTHER;
  status.arming_state = armed_ ? status.ARM_ARMED : status.ARM_DISARMED;
  status_pub_->publish(status);
}

}  // namespace agc_air
