#pragma once

#include <memory>
#include <string>

#include <agc_msgs/msg/air_vehicle_status.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <tf2_ros/transform_broadcaster.hpp>

#include "agc_air/air_actuator_backend.hpp"
#include "agc_control/qos_profiles.hpp"

namespace agc_air
{

class KinematicBackend final : public IAirActuatorBackend
{
public:
  KinematicBackend(
    rclcpp_lifecycle::LifecycleNode & node, agc_control::QosEventMonitor & qos_monitor,
    std::string odom_topic, std::string status_topic, std::string world_frame,
    std::string base_frame, const Eigen::Vector3d & origin, double yaw);

  void configure() override;
  void activate() override;
  void deactivate() override;
  void onClockJump() override;
  bool odomValid() const override {return active_;}
  const nav_msgs::msg::Odometry & odom() const override {return odom_;}
  AirBackendStatus status() const override {return {active_, active_, active_, armed_, offboard_};}
  void arm() override {armed_ = active_;}
  void enterOffboard() override {offboard_ = active_ && armed_;}
  void publishSetpoint(
    const Eigen::Vector3d & position, const Eigen::Vector3d & velocity,
    const Eigen::Vector3d & acceleration, double yaw) override;

private:
  void publishTelemetry(
    const Eigen::Vector3d & body_velocity = Eigen::Vector3d::Zero(), double yaw_rate = 0.0);

  rclcpp_lifecycle::LifecycleNode & node_;
  agc_control::QosEventMonitor & qos_monitor_;
  std::string odom_topic_, status_topic_;
  Eigen::Vector3d position_;
  double yaw_;
  bool active_{false};
  bool armed_{false};
  bool offboard_{false};
  rclcpp::Time last_sample_{0, 0, RCL_ROS_TIME};
  nav_msgs::msg::Odometry odom_;
  rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp_lifecycle::LifecyclePublisher<agc_msgs::msg::AirVehicleStatus>::SharedPtr status_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
};

}  // namespace agc_air
