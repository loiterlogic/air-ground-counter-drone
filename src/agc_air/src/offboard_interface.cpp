// agc_air/offboard_interface.cpp

#include "agc_air/offboard_interface.hpp"

#include <chrono>
#include <limits>
#include <vector>

namespace agc_air
{

namespace
{
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
}

OffboardInterface::OffboardInterface(
  rclcpp_lifecycle::LifecycleNode & node,
  const OffboardParams & params,
  agc_control::QosEventMonitor & qos_monitor)
: node_(node), params_(params), qos_monitor_(qos_monitor)
{
  // 局部原点：PX4 `TrajectorySetpoint.position` 在**局部 NED**（相对 EKF 原点），
  // 而本接口对外收发的都是世界 ENU；发布前须减去该原点。取值与 px4_adapter 同源（launch 注入 spawn 位姿）。
  // **幂等**声明（先 has_parameter）→ `cleanup→configure` 二轮不抛重复声明异常。
  const auto origin_xyz = node_.has_parameter("origin_xyz_m") ?
    node_.get_parameter("origin_xyz_m").as_double_array() :
    node_.declare_parameter<std::vector<double>>("origin_xyz_m", {0.0, 0.0, 0.0});
  origin_enu_ = enuOriginFromXyz(origin_xyz);
}

void OffboardInterface::configure()
{
  // 归一化话题：odom 走 SensorStreamQoS；状态由 px4_adapter 以最新覆盖可靠档发布
  agc_control::SubEventHooks odom_hooks;
  odom_hooks.on_upstream_lost = [this]() {
    have_odom_ = false;
  };
  odom_sub_ = node_.create_subscription<nav_msgs::msg::Odometry>(
    params_.odom_topic, agc_control::sensorStreamQoS(),
    [this](nav_msgs::msg::Odometry::SharedPtr msg) {
      odom_ = *msg;
      odom_stamp_ = node_.now();
      have_odom_ = true;
    },
    qos_monitor_.subOptions(params_.odom_topic, rclcpp::SubscriptionOptions{},
      std::move(odom_hooks)));

  agc_control::SubEventHooks status_hooks;
  status_hooks.on_upstream_lost = [this]() {have_status_ = false;};
  status_sub_ = node_.create_subscription<agc_msgs::msg::AirVehicleStatus>(
    params_.status_topic, agc_control::controlCmdQoS(),
    [this](agc_msgs::msg::AirVehicleStatus::ConstSharedPtr msg) {
      const bool known_nav = msg->nav_state == msg->NAV_OFFBOARD ||
        msg->nav_state == msg->NAV_OTHER;
      const bool known_arming = msg->arming_state == msg->ARM_ARMED ||
        msg->arming_state == msg->ARM_DISARMED;
      if (msg->schema_version != msg->VERSION || msg->backend_mode != "px4_uxrce" ||
        msg->header.frame_id != params_.world_frame || msg->header.stamp.sec < 0 ||
        msg->header.stamp.nanosec >= 1000000000U || !known_nav || !known_arming ||
        msg->armed != (msg->arming_state == msg->ARM_ARMED) ||
        msg->offboard != (!msg->failsafe && msg->nav_state == msg->NAV_OFFBOARD) ||
        (msg->failsafe && msg->preflight_pass))
      {
        have_status_ = false;
        return;
      }
      status_ = *msg;
      status_rx_ = node_.now();
      status_stamp_ = rclcpp::Time(msg->header.stamp, status_rx_.get_clock_type());
      have_status_ = true;
    },
    qos_monitor_.subOptions(params_.status_topic, rclcpp::SubscriptionOptions{},
      std::move(status_hooks)));
}

bool OffboardInterface::odomValid() const
{
  if (!have_odom_) {return false;}
  const double age = (node_.now() - odom_stamp_).seconds();
  return age >= 0.0 && age < params_.odom_timeout_s;
}

bool OffboardInterface::statusValid() const
{
  if (!have_status_) {return false;}
  const auto now = node_.now();
  const double rx_age = (now - status_rx_).seconds();
  const double source_age = (now - status_stamp_).seconds();
  return rx_age >= 0.0 && rx_age < params_.status_timeout_s &&
         source_age >= 0.0 && source_age < params_.status_timeout_s;
}

AirBackendStatus OffboardInterface::status() const
{
  if (!statusValid()) {return {};}
  return {true, status_.preflight_pass, status_.ekf_valid, status_.armed, status_.offboard,
    status_.failsafe};
}

void OffboardInterface::activate()
{
  onClockJump();
  const auto px4_in = agc_control::px4InQoS();
  ocm_pub_ = node_.create_publisher<px4_msgs::msg::OffboardControlMode>(
    params_.ocm_topic, px4_in, qos_monitor_.pubOptions(params_.ocm_topic));
  sp_pub_ = node_.create_publisher<px4_msgs::msg::TrajectorySetpoint>(
    params_.setpoint_topic, px4_in, qos_monitor_.pubOptions(params_.setpoint_topic));
  cmd_pub_ = node_.create_publisher<px4_msgs::msg::VehicleCommand>(
    params_.command_topic, px4_in, qos_monitor_.pubOptions(params_.command_topic));
  ocm_pub_->on_activate();
  sp_pub_->on_activate();
  cmd_pub_->on_activate();
}

void OffboardInterface::deactivate()
{
  if (ocm_pub_) {ocm_pub_->on_deactivate();}
  if (sp_pub_) {sp_pub_->on_deactivate();}
  if (cmd_pub_) {cmd_pub_->on_deactivate();}
}

void OffboardInterface::onClockJump()
{
  have_odom_ = false;
  have_status_ = false;
  odom_stamp_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
  setpoint_write_count_ = 0;
  first_setpoint_write_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
  last_setpoint_write_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
}

std::uint64_t OffboardInterface::nowMicros() const
{
  return static_cast<std::uint64_t>(node_.now().nanoseconds() / 1000);
}

void OffboardInterface::publishControlMode()
{
  if (!ocm_pub_ || !ocm_pub_->is_activated()) {return;}
  px4_msgs::msg::OffboardControlMode m{};
  m.timestamp = nowMicros();
  m.position = true;          // 位置 + 加速度前馈通道
  m.velocity = false;
  m.acceleration = true;
  ocm_pub_->publish(m);
}

void OffboardInterface::sendSetpointNed(
  const Vector3 & pos_ned, const Vector3 & vel_ned,
  const Vector3 & acc_ned, double yaw_ned)
{
  if (!sp_pub_ || !sp_pub_->is_activated()) {return;}
  px4_msgs::msg::TrajectorySetpoint m{};
  m.timestamp = nowMicros();
  m.position = {static_cast<float>(pos_ned.x()), static_cast<float>(pos_ned.y()),
    static_cast<float>(pos_ned.z())};
  m.velocity = {static_cast<float>(vel_ned.x()), static_cast<float>(vel_ned.y()),
    static_cast<float>(vel_ned.z())};
  m.acceleration = {static_cast<float>(acc_ned.x()), static_cast<float>(acc_ned.y()),
    static_cast<float>(acc_ned.z())};
  m.jerk = {kNaN, kNaN, kNaN};
  m.yaw = static_cast<float>(yaw_ned);
  m.yawspeed = kNaN;
  sp_pub_->publish(m);
  // setpoint 写入记账（诊断）——首次写记录起点，末次写记录终点。
  const auto t_write = node_.now();
  if (setpoint_write_count_ == 0) {first_setpoint_write_ = t_write;}
  last_setpoint_write_ = t_write;
  ++setpoint_write_count_;
}

void OffboardInterface::publishSetpoint(
  const Vector3 & pos_enu, const Vector3 & vel_enu,
  const Vector3 & acc_cmd_enu, double yaw_enu)
{
  publishControlMode();
  // 位置项含 0.5·a·dt² 前馈；
  // 世界 ENU → 局部 ENU（减 EKF 局部原点）→ PX4 NED。速度/加速度是与原点无关的自由矢量。
  const Vector3 pos_local_enu = pos_enu - origin_enu_;
  const Vector3 pos_local_ff =
    pos_local_enu + 0.5 * acc_cmd_enu * params_.setpoint_dt * params_.setpoint_dt;

  const auto enuToNed = [](const Vector3 & v) {return Vector3(v.y(), v.x(), -v.z());};
  sendSetpointNed(enuToNed(pos_local_ff), enuToNed(vel_enu), enuToNed(acc_cmd_enu),
    enuYawToPx4(yaw_enu));
}

void OffboardInterface::arm()
{
  sendCommand(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0F);
}

void OffboardInterface::enterOffboard()
{
  // PX4 custom main mode 6 with MAV_MODE_FLAG_CUSTOM_MODE_ENABLED.
  sendCommand(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 1.0F, 6.0F);
}

void OffboardInterface::sendCommand(std::uint32_t command, float param1, float param2)
{
  if (!cmd_pub_ || !cmd_pub_->is_activated()) {return;}
  px4_msgs::msg::VehicleCommand c{};
  c.timestamp = nowMicros();
  c.command = command;
  c.param1 = param1;
  c.param2 = param2;
  c.target_system = params_.target_system;
  c.target_component = 1;
  c.source_system = params_.source_system;
  c.source_component = params_.source_component;
  c.from_external = true;
  cmd_pub_->publish(c);
}

OutputDiagnostics OffboardInterface::outputDiagnostics() const
{
  // DDS discovery is diagnostic only; it never grants control authority.
  const double span = (last_setpoint_write_ - first_setpoint_write_).seconds();
  return {node_.count_publishers(params_.setpoint_topic),
    span > 0.0 ? static_cast<double>(setpoint_write_count_) / span : 0.0};
}

}  // namespace agc_air
