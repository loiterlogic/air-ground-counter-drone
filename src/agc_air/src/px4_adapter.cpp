// px4_adapter —— PX4 uORB → 契约口径 的归一化适配（ADR-0005）。
// 唯一直接消费 `/fmu/out/*` 的节点：集中完成微秒时间戳→ROS 时间、NED/FRD↔ENU/FLU、。

#include <cmath>
#include <memory>
#include <string>

#include <agc_msgs/msg/air_vehicle_status.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/qos.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <tf2_ros/transform_broadcaster.hpp>

#include <px4_msgs/msg/vehicle_odometry.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>

#include "agc_air/agc_lifecycle_node.hpp"
#include "agc_air/px4_conversions.hpp"

using agc_air::AgcLifecycleNode;

namespace
{
const char * kOdomOut = "/agc/air/odom";
const char * kStatusOut = "/agc/air/status";
}  // namespace

namespace agc_air
{

class Px4Adapter : public AgcLifecycleNode
{
public:
  explicit Px4Adapter(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : AgcLifecycleNode("px4_adapter", rclcpp::NodeOptions(options).use_clock_thread(false))
  {
  }

protected:
  CallbackReturn on_configure_impl() override
  {
    odom_in_ = declare_param_idempotent<std::string>("odom_in_topic", "/fmu/out/vehicle_odometry");
    status_in_ = declare_param_idempotent<std::string>("status_in_topic",
      "/fmu/out/vehicle_status");
    odom_out_ = declare_param_idempotent<std::string>("odom_out_topic", kOdomOut);
    status_out_ = declare_param_idempotent<std::string>("status_out_topic", kStatusOut);
    world_frame_ = declare_param_idempotent<std::string>("world_frame", "agc_world");
    base_frame_ = declare_param_idempotent<std::string>("base_frame", "drone/base_link");
    time_alpha_ = declare_param_idempotent<double>("time_offset_alpha", 0.05);
    // 取证：PX4→ROS 时间映射的**合理性界**（s）——映射结果与 `now` 的偏差超过它即判
    // 不可信（拒发该帧 + 重锚）。默认 5.0 s：远大于正常帧龄（≤ 数十 ms），又能拦住尺度跳变。
    stamp_max_skew_s_ = declare_param_idempotent<double>("stamp_max_skew_s", 5.0);
    // 局部原点：PX4 odom 的 position 相对 EKF 全局原点，非 gz 世界坐标。
    // 该原点 = 首次定位时刻的机体位置（SITL 下即 spawn 位），由 launch 以 spawn 位姿单一注入。
    origin_enu_ = enuOriginFromXyz(
      declare_param_idempotent<std::vector<double>>("origin_xyz_m", {0.0, 0.0, 0.0}));

    mapper_ = agc_air::Px4TimeMapper(time_alpha_);

    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>(
      odom_out_, agc_control::sensorStreamQoS(), makePubOptions(odom_out_));
    status_pub_ = create_publisher<agc_msgs::msg::AirVehicleStatus>(
      status_out_, agc_control::controlCmdQoS(), makePubOptions(status_out_));
    ekf_timeout_s_ = declare_param_idempotent<double>("ekf_timeout_s", 0.5);
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    // PX4 uXRCE-DDS 的 `/fmu/out/*` writer 为 BEST_EFFORT + TRANSIENT_LOCAL，统一走 px4OutQoS()
    odom_sub_ = create_subscription<px4_msgs::msg::VehicleOdometry>(
      odom_in_, agc_control::px4OutQoS(),
      [this](px4_msgs::msg::VehicleOdometry::SharedPtr m) {onOdom(*m);},
      makeSubOptions(odom_in_));

    status_sub_ = create_subscription<px4_msgs::msg::VehicleStatus>(
      status_in_, agc_control::px4OutQoS(),
      [this](px4_msgs::msg::VehicleStatus::ConstSharedPtr m) {onStatus(*m);},
      makeSubOptions(status_in_));

    RCLCPP_INFO(get_logger(), "px4_adapter 就绪：%s → %s", odom_in_.c_str(), odom_out_.c_str());
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_activate_impl() override
  {
    odom_accepted_ = false;
    odom_pub_->on_activate();
    status_pub_->on_activate();
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_deactivate_impl() override
  {
    odom_pub_->on_deactivate();
    status_pub_->on_deactivate();
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_cleanup_impl() override
  {
    odom_sub_.reset();
    status_sub_.reset();
    odom_pub_.reset();
    status_pub_.reset();
    tf_broadcaster_.reset();
    return CallbackReturn::SUCCESS;
  }

  void on_clock_jump(const agc_control::ClockJumpEvent & ev) override
  {
    if (!ev.needsReset()) {return;}
    mapper_.reset();
    odom_accepted_ = false;
    warned_bad_stamp_ = false;
  }

private:
  void onStatus(const px4_msgs::msg::VehicleStatus & m)
  {
    if (!status_pub_->is_activated()) {return;}
    using Px4Status = px4_msgs::msg::VehicleStatus;
    const auto stamp = now();
    const double odom_age = (stamp - last_valid_odom_rx_).seconds();
    agc_msgs::msg::AirVehicleStatus status;
    status.header.stamp = stamp;
    status.header.frame_id = world_frame_;
    status.schema_version = status.VERSION;
    status.backend_mode = "px4_uxrce";
    status.armed = m.arming_state == Px4Status::ARMING_STATE_ARMED;
    status.arming_state = status.armed ? status.ARM_ARMED :
      (m.arming_state == Px4Status::ARMING_STATE_DISARMED ? status.ARM_DISARMED :
      status.ARM_UNKNOWN);
    if (m.nav_state == Px4Status::NAVIGATION_STATE_OFFBOARD) {
      status.nav_state = status.NAV_OFFBOARD;
    } else if (m.nav_state < Px4Status::NAVIGATION_STATE_MAX &&
      m.nav_state != Px4Status::NAVIGATION_STATE_FREE1 &&
      m.nav_state != Px4Status::NAVIGATION_STATE_FREE2 &&
      m.nav_state != Px4Status::NAVIGATION_STATE_FREE3 &&
      m.nav_state != Px4Status::NAVIGATION_STATE_FREE4 &&
      m.nav_state != Px4Status::NAVIGATION_STATE_FREE5)
    {
      status.nav_state = status.NAV_OTHER;
    } else {
      status.nav_state = status.NAV_UNKNOWN;
    }
    status.failsafe = m.failsafe || status.nav_state == status.NAV_UNKNOWN ||
      status.arming_state == status.ARM_UNKNOWN;
    status.offboard = !status.failsafe && status.nav_state == status.NAV_OFFBOARD;
    status.preflight_pass = !status.failsafe && m.pre_flight_checks_pass;
    status.ekf_valid = odom_accepted_ && odom_age >= 0.0 && odom_age < ekf_timeout_s_;
    if (status.failsafe || (!status.armed && !status.preflight_pass)) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "PX4 readiness: have_status=1 pre_flight_checks_pass=%d arming_state=%u "
        "nav_state=%u failsafe=%d ekf_valid=%d",
        m.pre_flight_checks_pass, static_cast<unsigned>(m.arming_state),
        static_cast<unsigned>(m.nav_state), m.failsafe, status.ekf_valid);
    }
    status_pub_->publish(status);
  }

  void onOdom(const px4_msgs::msg::VehicleOdometry & m)
  {
    odom_accepted_ = false;
    // 帧校验：按输入自报的 pose_frame / velocity_frame 处理，不默认按 NED。
    // PX4 EKF2 恒发 POSE_FRAME_NED + VELOCITY_FRAME_NED（源码确认）；其它帧（mocap/视觉里程计等）
    // 不得静默当 NED 使用 —— 本适配层暂不支持，丢弃该帧并节流告警。
    if (m.pose_frame != px4_msgs::msg::VehicleOdometry::POSE_FRAME_NED ||
      m.velocity_frame != px4_msgs::msg::VehicleOdometry::VELOCITY_FRAME_NED)
    {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "vehicle_odometry 帧不符（pose_frame=%u, velocity_frame=%u）：仅支持 NED，已丢弃（ADR-0007）",
        m.pose_frame, m.velocity_frame);
      return;
    }

    const std::uint64_t px4_us = m.timestamp;
    // EKF 复位检测：reset_counter 变化意味着局部原点/姿态可能跳变，世界坐标须重新标定。
    // 取证：EKF 复位同时**丢弃时间锚定**（局部原点与时间基准同源，都会随之跳变）。
    if (m.reset_counter != reset_counter_) {
      RCLCPP_WARN(
        get_logger(), "EKF 复位计数 %u → %u：局部原点可能跳变，世界坐标需重新标定（ADR-0007）；"
        "同时重锚 PX4→ROS 时间映射", reset_counter_, m.reset_counter);
      reset_counter_ = m.reset_counter;
      mapper_.reset();
    }

    // 取证（整链 full）：先用**当前**估计映射并做**合理性校验**——非负且与 `now` 的偏差
    // 在 `stamp_max_skew_s` 内。 uXRCE-DDS 桥时间同步与仿真 `/clock` 打架时，会产出
    // `sec≈−1.7e9` / `+8.5e7` 的脏 stamp，令下游 `rclcpp::Time(stamp)` 抛
    // "cannot store a negative time point"（**整节点崩溃**）与年龄门失效。
    // 处置：**拒发该帧** + 一次性如实告警 + **重锚**（丢弃被污染的偏移，下一帧自愈）——
    // **不**静默替换为其它时刻（源采样时刻语义不许伪装）。
    const std::int64_t now_ns = now().nanoseconds();
    if (mapper_.valid()) {
      const std::int64_t ros_ns = mapper_.toRosNanoseconds(px4_us);
      const double skew_s =
        std::fabs(static_cast<double>(ros_ns - now_ns)) * 1e-9;
      if (ros_ns < 0 || skew_s > stamp_max_skew_s_) {
        if (!warned_bad_stamp_) {
          warned_bad_stamp_ = true;
          RCLCPP_WARN(
            get_logger(),
            "PX4 odom 时间映射不可信（px4_us=%llu → ros=%.3f s，与 now 偏差 %.3f s > %.1f s）"
            "→ 拒发该帧并重锚时间映射（时间源尺度可能跳变；不静默替换，ADR-0016）",
            static_cast<unsigned long long>(px4_us), ros_ns * 1e-9, skew_s, stamp_max_skew_s_);
        }
        mapper_.reset();
        return;
      }
    }
    mapper_.observe(px4_us, now_ns / 1000);
    if (!mapper_.valid()) {return;}

    const agc_air::Vector3 pos_ned(m.position[0], m.position[1], m.position[2]);
    const agc_air::Vector3 vel_ned(m.velocity[0], m.velocity[1], m.velocity[2]);
    const agc_air::Vector3 ang_frd(m.angular_velocity[0], m.angular_velocity[1],
      m.angular_velocity[2]);
    // 无效估计按 NaN 上报（PX4 约定），不得当有效位姿/速度发布
    if (!pos_ned.allFinite() || !vel_ned.allFinite()) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "vehicle_odometry 位置/速度为 NaN：已丢弃该帧");
      return;
    }
    const auto q_enu = agc_air::px4AttitudeToEnu(m.q);
    if (!q_enu.coeffs().allFinite() || q_enu.squaredNorm() < 0.99) {return;}

    auto out_ptr = std::make_unique<nav_msgs::msg::Odometry>();
    auto & out = *out_ptr;
    // rclcpp::Time(单整数) 按纳秒解释 → 必须用 toRosNanoseconds（误用 toRosMicros 会缩小 1000 倍）
    out.header.stamp = rclcpp::Time(mapper_.toRosNanoseconds(px4_us), RCL_ROS_TIME);
    out.header.frame_id = world_frame_;
    out.child_frame_id = base_frame_;
    // 位置：局部 NED → 世界 ENU（含 EKF 原点平移）
    const agc_air::Vector3 p = agc_air::localNedToWorldEnu(pos_ned, origin_enu_);
    out.pose.pose.position.x = p.x();
    out.pose.pose.position.y = p.y();
    out.pose.pose.position.z = p.z();
    out.pose.pose.orientation.x = q_enu.x();
    out.pose.pose.orientation.y = q_enu.y();
    out.pose.pose.orientation.z = q_enu.z();
    out.pose.pose.orientation.w = q_enu.w();

    // 速度：世界 ENU → **机体系 FLU**（nav_msgs Odometry 约定：twist 在 child_frame_id，
    // 与 frame_id 的世界位姿区分；消费端用 px4_conversions 的 bodyFluToEnu 还原世界速度）
    const agc_air::Vector3 v_flu = agc_air::enuToBodyFlu(q_enu, agc_air::nedToEnu(vel_ned));
    out.twist.twist.linear.x = v_flu.x();
    out.twist.twist.linear.y = v_flu.y();
    out.twist.twist.linear.z = v_flu.z();

    // 角速度：PX4 为 body-fixed FRD → 机体系 FLU（本就在 child frame，无需换基到世界）
    const agc_air::Vector3 w = agc_air::frdToFlu(ang_frd);
    out.twist.twist.angular.x = w.x();
    out.twist.twist.angular.y = w.y();
    out.twist.twist.angular.z = w.z();

    if (odom_pub_->is_activated()) {
      odom_accepted_ = true;
      last_valid_odom_rx_ = now();
      geometry_msgs::msg::TransformStamped tf;
      tf.header = out.header;
      tf.child_frame_id = out.child_frame_id;
      tf.transform.translation.x = p.x();
      tf.transform.translation.y = p.y();
      tf.transform.translation.z = p.z();
      tf.transform.rotation = out.pose.pose.orientation;
      tf_broadcaster_->sendTransform(tf);
    }
    odom_pub_->publish(std::move(out_ptr));
  }

  std::string odom_in_, status_in_, odom_out_, status_out_, world_frame_, base_frame_;
  double time_alpha_{0.05};
  double stamp_max_skew_s_{5.0};
  bool warned_bad_stamp_{false};
  agc_air::Vector3 origin_enu_{agc_air::Vector3::Zero()};
  double ekf_timeout_s_{0.5};
  bool odom_accepted_{false};
  rclcpp::Time last_valid_odom_rx_{0, 0, RCL_ROS_TIME};
  std::uint8_t reset_counter_{0};
  agc_air::Px4TimeMapper mapper_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  rclcpp::Subscription<px4_msgs::msg::VehicleOdometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleStatus>::SharedPtr status_sub_;
  rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp_lifecycle::LifecyclePublisher<agc_msgs::msg::AirVehicleStatus>::SharedPtr status_pub_;
};

}  // namespace agc_air

RCLCPP_COMPONENTS_REGISTER_NODE(agc_air::Px4Adapter)
