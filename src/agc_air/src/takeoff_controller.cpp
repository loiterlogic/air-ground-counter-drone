// takeoff_controller —— 己方 PX4 输出口，串行执行起飞、悬停和跟踪原语。
// 见 ADR-0005、ADR-0038。

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <rclcpp/qos.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <agc_msgs/msg/air_control_permit.hpp>
#include <agc_msgs/msg/air_trajectory_command.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "agc_air/agc_lifecycle_node.hpp"
#include "agc_air/kinematic_backend.hpp"
#include "agc_air/offboard_interface.hpp"

namespace agc_air
{

class TakeoffController : public AgcLifecycleNode
{
  using Permit = agc_msgs::msg::AirControlPermit;
  using Command = agc_msgs::msg::AirTrajectoryCommand;

public:
  explicit TakeoffController(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : AgcLifecycleNode("takeoff_controller", rclcpp::NodeOptions(options).use_clock_thread(false))
  {
  }

protected:
  CallbackReturn on_configure_impl() override
  {
    takeoff_altitude_m_ = declare_param_idempotent<double>("takeoff_altitude_m", 2.5);
    hover_tolerance_m_ = declare_param_idempotent<double>("hover_tolerance_m", 0.25);
    release_at_hover_ = declare_param_idempotent<bool>("release_at_hover", false);
    rate_hz_ = declare_param_idempotent<double>("setpoint_rate_hz", 50.0);
    odom_timeout_s_ = declare_param_idempotent<double>("odom_timeout_s", 0.5);
    arm_after_n_ = declare_param_idempotent<int>("arm_after_setpoints", 50);
    offboard_after_n_ = declare_param_idempotent<int>("offboard_after_setpoints", 60);
    arm_retry_ticks_ = declare_param_idempotent<int>("arm_retry_ticks", 100);
    active_controller_topic_ =
      declare_param_idempotent<std::string>("active_controller_topic",
      "/agc/air/active_controller");
    release_service_ =
      declare_param_idempotent<std::string>("release_service", "/agc/air/release_control");
    const auto permit_topic = declare_param_idempotent<std::string>(
      "control_permit_topic", "/agc/air/control_permit");
    const auto command_topic = declare_param_idempotent<std::string>(
      "tracking_command_topic", "/agc/air/tracking_command");
    tracker_name_ = declare_param_idempotent<std::string>(
      "tracking_controller_name", "trajectory_tracker");
    world_frame_ = declare_param_idempotent<std::string>("world_frame", "agc_world");

    const auto mode = declare_param_idempotent<std::string>("air_backend", "px4_uxrce");
    observation_only_ = declare_param_idempotent<bool>("observation_only", false);
    OffboardParams p;
    p.odom_topic = declare_param_idempotent<std::string>(
      "odom_topic", observation_only_ ? "odom" : "/agc/air/odom");
    p.status_topic = declare_param_idempotent<std::string>(
      "status_topic", observation_only_ ? "status" : "/agc/air/status");
    p.status_timeout_s = declare_param_idempotent<double>("status_timeout_s", 2.0);
    if (!std::isfinite(rate_hz_) || rate_hz_ <= 0.0 ||
      !std::isfinite(odom_timeout_s_) || odom_timeout_s_ <= 0.0 ||
      !std::isfinite(p.status_timeout_s) || p.status_timeout_s <= 0.0 ||
      arm_after_n_ < 1 || offboard_after_n_ < 0 || arm_retry_ticks_ < 1 ||
      (observation_only_ && (mode != "kinematic_uav" || std::string(get_namespace()) == "/" ||
      p.odom_topic != "odom" || p.status_topic != "status")))
    {
      RCLCPP_ERROR(get_logger(), "Invalid air backend, observation topics or timing configuration");
      return CallbackReturn::FAILURE;
    }
    if (mode == "px4_uxrce") {
      p.setpoint_dt = 1.0 / rate_hz_;
      p.odom_timeout_s = odom_timeout_s_;
      p.world_frame = world_frame_;
      backend_ = std::make_unique<OffboardInterface>(*this, p, qosMonitor());
    } else if (mode == "kinematic_uav") {
      const auto origin = enuOriginFromXyz(declare_param_idempotent<std::vector<double>>(
        "origin_xyz_m", {0.0, 0.0, 0.0}));
      const auto yaw = declare_param_idempotent<double>("origin_yaw_rad", 0.0);
      const auto base_frame = declare_param_idempotent<std::string>("base_frame", "drone/base_link");
      if (!std::isfinite(yaw) || world_frame_ != "agc_world" ||
        base_frame.size() <= 10 || base_frame.front() == '/' ||
        base_frame.compare(base_frame.size() - 10, 10, "/base_link") != 0 ||
        (observation_only_ && base_frame == "drone/base_link"))
      {
        RCLCPP_ERROR(get_logger(), "Invalid kinematic pose/frame configuration");
        return CallbackReturn::FAILURE;
      }
      backend_ = std::make_unique<KinematicBackend>(
        *this, qosMonitor(), p.odom_topic, p.status_topic, world_frame_, base_frame, origin, yaw);
    } else {
      RCLCPP_ERROR(get_logger(), "Unsupported air_backend=%s", mode.c_str());
      return CallbackReturn::FAILURE;
    }
    backend_->configure();
    if (observation_only_) {return CallbackReturn::SUCCESS;}

    // 供任务状态镜像的锁存遥测。
    active_pub_ = create_publisher<std_msgs::msg::String>(
      active_controller_topic_, agc_control::stateLatchedQoS(),
      makePubOptions(active_controller_topic_));
    permit_pub_ = create_publisher<Permit>(
      permit_topic, agc_control::stateLatchedQoS(), makePubOptions(permit_topic));
    const auto hover_ready_topic = declare_param_idempotent<std::string>(
      "hover_ready_epoch_topic", "/agc/air/hover_ready_epoch");
    hover_ready_pub_ = create_publisher<std_msgs::msg::Int32>(
      hover_ready_topic, agc_control::stateLatchedQoS(), makePubOptions(hover_ready_topic));
    command_sub_ = create_subscription<Command>(
      command_topic, agc_control::controlCmdQoS(),
      [this](Command::ConstSharedPtr msg) {acceptCommand(*msg);}, makeSubOptions(command_topic));
    const auto reset_topic = declare_param_idempotent<std::string>(
      "reset_epoch_topic", "/agc/scenario/reset_epoch");
    reset_sub_ = create_subscription<std_msgs::msg::Int32>(
      reset_topic, agc_control::stateLatchedQoS(),
      [this](std_msgs::msg::Int32::ConstSharedPtr msg) {
        if (msg->data < 0 || (reset_epoch_ && msg->data <= *reset_epoch_)) {return;}
        const bool advanced = reset_epoch_.has_value();
        reset_epoch_ = msg->data;
        if (!permit_pub_->is_activated()) {return;}
        if (tracking() || (advanced && state_ == State::kHover)) {
          reclaimHover(true);
        } else if (advanced) {
          // Do not rebase a climb or jump from streaming to an in-air hover.
          if (state_ == State::kStream) {resetStream();}
          advanceEpoch();
        }
        publishHoverReady();
      }, makeSubOptions(reset_topic));

    release_srv_ = create_service<std_srvs::srv::Trigger>(
      release_service_,
      [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
      std::shared_ptr<std_srvs::srv::Trigger::Response> res) {onRelease(res);});

    RCLCPP_INFO(get_logger(), "takeoff_controller 就绪（起飞高度 %.1f m）", takeoff_altitude_m_);
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_activate_impl() override
  {
    backend_->activate();
    if (!observation_only_) {
      active_pub_->on_activate();
      permit_pub_->on_activate();
      hover_ready_pub_->on_activate();
      state_ = State::kWaitOdom;
      resetStream();
      advanceEpoch();
      publishActive("takeoff_controller");
      publishHoverReady();
    }

    timer_ = create_timer(
      std::chrono::duration<double>(1.0 / rate_hz_), [this]() {tick();});
    trackSimTimer(timer_);
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_deactivate_impl() override
  {
    if (timer_) {timer_->cancel();}
    timer_.reset();
    state_ = State::kWaitOdom;
    advanceEpoch();
    backend_->deactivate();
    if (hover_ready_pub_) {
      publishHoverReady();
      hover_ready_pub_->on_deactivate();
    }
    if (active_pub_) {active_pub_->on_deactivate();}
    if (permit_pub_) {permit_pub_->on_deactivate();}
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_cleanup_impl() override
  {
    timer_.reset();
    release_srv_.reset();
    active_pub_.reset();
    permit_pub_.reset();
    hover_ready_pub_.reset();
    command_sub_.reset();
    reset_sub_.reset();
    reset_epoch_.reset();
    backend_.reset();
    return CallbackReturn::SUCCESS;
  }

  void on_clock_jump(const agc_control::ClockJumpEvent & ev) override
  {
    if (!ev.needsReset()) {return;}
    if (backend_) {backend_->onClockJump();}
    resetStream();
    if (!observation_only_) {
      advanceEpoch();
      publishHoverReady();
    }
  }

private:
  enum class State {kWaitOdom, kStream, kClimb, kHover, kStartingTracking, kTracking};

  bool tracking() const
  {
    return state_ == State::kStartingTracking || state_ == State::kTracking;
  }

  void onRelease(const std::shared_ptr<std_srvs::srv::Trigger::Response> & res)
  {
    if (!permit_pub_->is_activated() || !backend_->odomValid() ||
      !backend_->status().canControl() || (!tracking() && !hoverReady()))
    {
      res->success = false;
      res->message = "正在等待起飞和有效里程计";
      return;
    }
    if (!tracking()) {releaseControl();}
    res->success = true;
    res->message = "已允许轨迹跟踪";
  }

  void releaseControl()
  {
    state_ = State::kStartingTracking;
    advanceEpoch();
    publishHoverReady();
    publishActive(tracker_name_);
  }

  bool hoverReady() const
  {
    return state_ == State::kHover && !capture_hover_ && backend_->odomValid() &&
           backend_->status().canControl() &&
           (!reset_hover_floor_ ||
           backend_->odom().pose.pose.position.z >= *reset_hover_floor_ - hover_tolerance_m_);
  }

  void publishHoverReady()
  {
    if (!hover_ready_pub_ || !hover_ready_pub_->is_activated()) {return;}
    std_msgs::msg::Int32 msg;
    msg.data = hoverReady() ? reset_epoch_.value_or(-1) : -1;
    const auto stamp = now();
    const auto age = (stamp - last_hover_ready_stamp_).seconds();
    if (msg.data != last_hover_ready_epoch_ || age < 0.0 || age >= 0.25) {
      hover_ready_pub_->publish(msg);
      last_hover_ready_epoch_ = msg.data;
      last_hover_ready_stamp_ = stamp;
    }
  }

  void advanceEpoch()
  {
    ++epoch_;
    command_instance_.clear();
    epoch_stamp_ = now();
    publishPermit();
  }

  void publishPermit()
  {
    if (!permit_pub_ || !permit_pub_->is_activated()) {return;}
    Permit permit;
    permit.header.frame_id = world_frame_;
    const auto stamp = now();
    permit.header.stamp = stamp;
    permit.epoch_id = epoch_;
    permit.schema_version = Permit::VERSION;
    permit.mode = tracking() ? Permit::TRACK : Permit::HOLD;
    permit.controller = tracker_name_;
    permit.allowed = tracking();
    const auto output = backend_->outputDiagnostics();
    permit.writers = output.writers;
    permit.setpoint_rate_hz = output.rate_hz;
    permit_pub_->publish(permit);
    last_permit_stamp_ = stamp;
  }

  void acceptCommand(const Command & msg)
  {
    if (!tracking() || !permit_pub_->is_activated() || !backend_->odomValid() ||
      !backend_->status().canControl() ||
      msg.schema_version != Command::VERSION ||
      msg.epoch_id != epoch_ || msg.header.frame_id != world_frame_ || msg.instance_id.empty())
    {
      return;
    }
    const auto stamp = rclcpp::Time(msg.header.stamp, get_clock()->get_clock_type());
    const double age = (now() - stamp).seconds();
    if (stamp < epoch_stamp_ || age < 0.0 || age > kCommandTimeoutS ||
      (!command_instance_.empty() && stamp <= last_command_stamp_))
    {
      return;
    }
    if (!command_instance_.empty() && msg.instance_id != command_instance_ &&
      (now() - last_command_stamp_).seconds() <= kCommandTimeoutS)
    {
      return;
    }
    if (!vector(msg.position).allFinite() || !vector(msg.velocity).allFinite() ||
      !vector(msg.acceleration).allFinite() || !std::isfinite(msg.yaw))
    {
      return;
    }
    command_instance_ = msg.instance_id;
    last_command_stamp_ = stamp;
    state_ = State::kTracking;
    backend_->publishSetpoint(
      vector(msg.position), vector(msg.velocity), vector(msg.acceleration), msg.yaw);
  }

  template<typename MessageVector>
  static Vector3 vector(const MessageVector & value)
  {
    return {value.x, value.y, value.z};
  }

  void resetStream()
  {
    counter_ = 0;
    arm_retry_ = {};
    mode_retry_ = {};
  }

  void reclaimHover(bool after_reset = false)
  {
    state_ = State::kHover;
    capture_hover_ = true;
    reset_hover_floor_.reset();
    if (after_reset) {reset_hover_floor_ = launch_point_.z() + takeoff_altitude_m_;}
    if (backend_->odomValid() && backend_->status().canControl()) {captureHoverPose();}
    publishActive("takeoff_controller");
    advanceEpoch();
  }

  void captureHoverPose()
  {
    // Keep the current XY and heading. A scenario reset can restore height in flight.
    const auto & pose = backend_->odom().pose.pose;
    hover_point_ = vector(pose.position);
    if (reset_hover_floor_) {hover_point_.z() = std::max(hover_point_.z(), *reset_hover_floor_);}
    const auto & q = pose.orientation;
    hover_yaw_ = yawFromQuaternion(Quaternion(q.w, q.x, q.y, q.z));
    capture_hover_ = false;
  }

  void tick()
  {
    if (observation_only_) {
      // Observation stays disarmed; it uses the simulation output path only.
      backend_->publishSetpoint(Vector3::Zero(), Vector3::Zero(), Vector3::Zero(), 0.0);
      return;
    }
    const auto status = backend_->status();
    const bool odom_valid = backend_->odomValid();
    if ((state_ == State::kStream || state_ == State::kClimb) &&
      (!odom_valid || !status.canStream() || !status.preflight_pass || !status.ekf_valid ||
      (state_ == State::kClimb && !status.canControl())))
    {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "Air readiness: have_status=%d pre_flight_checks_pass=%d armed=%d offboard=%d "
        "ekf_valid=%d odom_valid=%d",
        status.fresh, status.preflight_pass, status.armed, status.offboard, status.ekf_valid,
        odom_valid);
    }
    if (tracking() && (!odom_valid || !status.canControl())) {reclaimHover();}
    publishHoverReady();
    if ((now() - last_permit_stamp_).seconds() >= 1.0) {publishPermit();}
    if (!odom_valid || !status.canStream()) {
      if (state_ == State::kStream) {resetStream();}
      return;
    }

    const auto & pose = backend_->odom().pose.pose;
    const Vector3 pos = vector(pose.position);
    if (state_ == State::kWaitOdom) {
      launch_point_ = pos;
      hover_point_ = launch_point_ + Vector3(0.0, 0.0, takeoff_altitude_m_);
      hover_yaw_ = 0.0;
      capture_hover_ = false;
      reset_hover_floor_.reset();
      state_ = State::kStream;
    }
    if (state_ == State::kStream) {
      backend_->publishSetpoint(launch_point_, Vector3::Zero(), Vector3::Zero(), 0.0);
      ++counter_;
      if (status.canControl()) {
        state_ = State::kClimb;
      } else if (status.preflightReady()) {
        const auto first_arm = static_cast<std::uint64_t>(arm_after_n_);
        if (!status.armed && arm_retry_.due(counter_, first_arm, arm_retry_ticks_)) {
          backend_->arm();
        }
        if (status.armed && !status.offboard &&
          mode_retry_.due(counter_, first_arm + offboard_after_n_, arm_retry_ticks_))
        {
          backend_->enterOffboard();
        }
      }
      return;
    }
    if (!status.canControl() || state_ == State::kTracking ||
      (state_ == State::kStartingTracking && (now() - epoch_stamp_).seconds() > odom_timeout_s_))
    {
      return;
    }
    if (capture_hover_) {captureHoverPose();}
    backend_->publishSetpoint(hover_point_, Vector3::Zero(), Vector3::Zero(), hover_yaw_);
    if (state_ == State::kClimb && std::abs(pos.z() - hover_point_.z()) < hover_tolerance_m_) {
      state_ = State::kHover;
      RCLCPP_INFO(get_logger(), "起飞完成，悬停（相对地面 %.2f m）", pos.z() - launch_point_.z());
      if (release_at_hover_) {releaseControl();}
    }
    publishHoverReady();
  }

  void publishActive(const std::string & name)
  {
    if (!active_pub_ || !active_pub_->is_activated()) {return;}
    auto msg = std::make_unique<std_msgs::msg::String>();
    msg->data = name;
    active_pub_->publish(std::move(msg));
  }

  double takeoff_altitude_m_{2.5};
  double hover_tolerance_m_{0.25};
  bool release_at_hover_{false};
  double rate_hz_{50.0};
  double odom_timeout_s_{0.5};
  int arm_after_n_{50};
  int offboard_after_n_{60};
  int arm_retry_ticks_{100};
  std::string active_controller_topic_, release_service_;
  std::string tracker_name_, world_frame_;

  static constexpr double kCommandTimeoutS = 0.1;
  uint64_t epoch_{static_cast<uint64_t>(
    // wall_clock_ok: 只分配跨生命周期实例的世代号，控制时效采用 ROS 时钟。
    std::chrono::steady_clock::now().time_since_epoch().count())};
  rclcpp::Time epoch_stamp_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_command_stamp_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_permit_stamp_{0, 0, RCL_ROS_TIME};
  std::string command_instance_;
  std::unique_ptr<IAirActuatorBackend> backend_;
  bool observation_only_{false};
  rclcpp_lifecycle::LifecyclePublisher<Permit>::SharedPtr permit_pub_;
  rclcpp::Subscription<Command>::SharedPtr command_sub_;
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr reset_sub_;
  std::optional<int32_t> reset_epoch_;
  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::Int32>::SharedPtr hover_ready_pub_;
  int32_t last_hover_ready_epoch_{-2};
  rclcpp::Time last_hover_ready_stamp_{0, 0, RCL_ROS_TIME};
  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::String>::SharedPtr active_pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr release_srv_;
  rclcpp::TimerBase::SharedPtr timer_;

  State state_{State::kWaitOdom};
  agc_air::Vector3 launch_point_{agc_air::Vector3::Zero()};
  Vector3 hover_point_{Vector3::Zero()};
  double hover_yaw_{0.0};
  bool capture_hover_{false};
  std::optional<double> reset_hover_floor_;
  std::uint64_t counter_{0};
  CommandRetry arm_retry_, mode_retry_;
};

}  // namespace agc_air

RCLCPP_COMPONENTS_REGISTER_NODE(agc_air::TakeoffController)
