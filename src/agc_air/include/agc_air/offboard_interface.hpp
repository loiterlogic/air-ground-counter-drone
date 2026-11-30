// PX4 command transport + normalized telemetry consumer (ADR-0005).
#pragma once

#include <cstdint>
#include <string>

#include <agc_msgs/msg/air_vehicle_status.hpp>
#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/trajectory_setpoint.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <rclcpp_lifecycle/lifecycle_publisher.hpp>

#include "agc_air/air_actuator_backend.hpp"
#include "agc_air/px4_conversions.hpp"
#include "agc_control/qos_profiles.hpp"

namespace agc_air
{

struct OffboardParams
{
  std::string odom_topic{"/agc/air/odom"};
  std::string status_topic{"/agc/air/status"};
  std::string world_frame{"agc_world"};
  std::string ocm_topic{"/fmu/in/offboard_control_mode"};
  std::string setpoint_topic{"/fmu/in/trajectory_setpoint"};
  std::string command_topic{"/fmu/in/vehicle_command"};
  double setpoint_dt{0.02};
  double odom_timeout_s{0.5};
  double status_timeout_s{1.0};
  std::uint8_t target_system{1};
  std::uint8_t source_system{1};
  std::uint8_t source_component{1};
};

class OffboardInterface final : public IAirActuatorBackend
{
public:
  OffboardInterface(
    rclcpp_lifecycle::LifecycleNode & node, const OffboardParams & params,
    agc_control::QosEventMonitor & qos_monitor);

  void configure() override;
  void activate() override;
  void deactivate() override;
  void onClockJump() override;
  bool odomValid() const override;
  const nav_msgs::msg::Odometry & odom() const override {return odom_;}
  AirBackendStatus status() const override;
  void arm() override;
  void enterOffboard() override;
  void publishSetpoint(
    const Vector3 & pos_enu, const Vector3 & vel_enu, const Vector3 & acc_cmd_enu,
    double yaw_enu) override;
  OutputDiagnostics outputDiagnostics() const override;

private:
  bool statusValid() const;
  void publishControlMode();
  void sendSetpointNed(
    const Vector3 & pos_ned, const Vector3 & vel_ned, const Vector3 & acc_ned, double yaw_ned);
  void sendCommand(std::uint32_t command, float param1 = 0.0F, float param2 = 0.0F);
  std::uint64_t nowMicros() const;

  rclcpp_lifecycle::LifecycleNode & node_;
  OffboardParams params_;
  agc_control::QosEventMonitor & qos_monitor_;
  Vector3 origin_enu_{Vector3::Zero()};

  nav_msgs::msg::Odometry odom_;
  rclcpp::Time odom_stamp_{0, 0, RCL_ROS_TIME};
  bool have_odom_{false};
  agc_msgs::msg::AirVehicleStatus status_;
  bool have_status_{false};
  rclcpp::Time status_rx_{0, 0, RCL_ROS_TIME};
  rclcpp::Time status_stamp_{0, 0, RCL_ROS_TIME};

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<agc_msgs::msg::AirVehicleStatus>::SharedPtr status_sub_;
  rclcpp_lifecycle::LifecyclePublisher<px4_msgs::msg::OffboardControlMode>::SharedPtr ocm_pub_;
  rclcpp_lifecycle::LifecyclePublisher<px4_msgs::msg::TrajectorySetpoint>::SharedPtr sp_pub_;
  rclcpp_lifecycle::LifecyclePublisher<px4_msgs::msg::VehicleCommand>::SharedPtr cmd_pub_;

  std::uint64_t setpoint_write_count_{0};
  rclcpp::Time first_setpoint_write_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_setpoint_write_{0, 0, RCL_ROS_TIME};
};

}  // namespace agc_air
