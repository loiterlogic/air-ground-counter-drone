// local_controller_node —— 20 Hz C++ 确定性局部避障控制器宿主节点（ADR-0065）。
// 链路位置：/agc/ground/path + /agc/map/navigation + /agc/car_lidar/points + /agc/ground/odom_state
//        → local_controller_node → /agc/ground/cmd_vel_raw → ground_safety_filter → /agc/ground/cmd_vel
// 严禁直接写 /agc/ground/cmd_vel；不链接 nav2_*；纯逻辑核在 local_dwa_se2.hpp / local_recovery_fsm.hpp。

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <deque>
#include <iomanip>
#include <memory>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/create_timer_ros.hpp>
#include <tf2_ros/transform_listener.hpp>

#include <agc_msgs/msg/agc_task_state.hpp>
#include <agc_msgs/msg/ground_navigation_map.hpp>
#include <agc_msgs/msg/ground_odom_state.hpp>
#include <agc_msgs/msg/ground_safety_status.hpp>

#include "agc_control/qos_profiles.hpp"
#include "agc_control/sim_clock_guard.hpp"
#include "agc_ground/ground_map_snapshot.hpp"
#include "agc_ground/lidar_safety_filter.hpp"
#include "agc_ground/local_dwa_se2.hpp"
#include "agc_ground/local_recovery_fsm.hpp"

class LocalControllerNode : public rclcpp::Node
{
  using Navigation = agc_msgs::msg::GroundNavigationMap;
  using GroundOdomState = agc_msgs::msg::GroundOdomState;
  using SafetyStatus = agc_msgs::msg::GroundSafetyStatus;
  using GroundSnapshot = agc_ground::GroundMapSnapshotView::Snapshot;

public:
  LocalControllerNode()
  : Node("local_controller_node"),
    qos_monitor_(get_logger())
  {
    const auto cmd_raw_topic = declare_parameter<std::string>(
      "cmd_raw_topic", "/agc/ground/cmd_vel_raw");
    const auto path_topic = declare_parameter<std::string>("path_topic", "/agc/ground/path");
    const auto map_topic = declare_parameter<std::string>("map_topic", "/agc/map");
    const auto odom_topic = declare_parameter<std::string>(
      "odom_state_topic", "/agc/ground/odom_state");
    const auto state_topic = declare_parameter<std::string>("state_topic", "/agc/task/state");
    const auto safety_status_topic = declare_parameter<std::string>(
      "safety_status_topic", "/agc/ground/safety_status");
    const auto replan_request_topic = declare_parameter<std::string>(
      "replan_request_topic", "/agc/ground/replan_request");
    const auto recovery_status_topic = declare_parameter<std::string>(
      "recovery_status_topic", "/agc/ground/recovery_status");
    const auto lidar_topic = declare_parameter<std::string>(
      "lidar_topic", "/agc/car_lidar/points");

    world_frame_ = declare_parameter<std::string>("world_frame", "agc_world");
    cmd_frame_ = declare_parameter<std::string>("cmd_frame", "car/base_link");
    lidar_frame_ = declare_parameter<std::string>("lidar_frame", "agc_car/car/lidar_link/lidar3d");
    lidar_body_frame_ = declare_parameter<std::string>("lidar_body_frame", "car/base_link");
    for (const auto & frame : {world_frame_, cmd_frame_, lidar_frame_, lidar_body_frame_}) {
      if (frame.empty() || frame.front() == '/' || frame == "base_link") {
        throw std::invalid_argument("invalid local_controller_node frame: " + frame);
      }
    }

    rate_hz_ = declare_parameter<double>("rate_hz", 20.0);
    recovery_status_rate_hz_ = declare_parameter<double>("recovery_status_rate_hz", 5.0);
    odom_timeout_s_ = declare_parameter<double>("odom_timeout_s", 0.5);
    map_timeout_s_ = declare_parameter<double>("map_timeout_s", 2.0);
    path_max_age_s_ = declare_parameter<double>("path_max_age_s", 9.0);
    state_timeout_s_ = declare_parameter<double>("state_timeout_s", 3.0);
    lidar_max_age_s_ = declare_parameter<double>("lidar_max_age_s", 0.35);
    lidar_voxel_size_m_ = declare_parameter<double>("lidar_voxel_size_m", 0.05);
    lidar_max_points_ = declare_parameter<int>("lidar_max_points", 5760);
    lidar_params_.h_min_m = declare_parameter<double>("lidar_h_min_m", 0.15);
    lidar_params_.h_top_m = declare_parameter<double>("lidar_h_top_m", 0.623);

    const auto permit_states = declare_parameter<std::vector<int64_t>>("permit_states", {3, 4});
    for (auto s : permit_states) {permit_states_.push_back(static_cast<int>(s));}

    // Load LocalDwaParams.
    agc_ground::LocalDwaParams dp;
    dp.v_max = declare_parameter<double>("v_max", dp.v_max);
    dp.v_min = declare_parameter<double>("v_min", dp.v_min);
    dp.w_max = declare_parameter<double>("w_max", dp.w_max);
    dp.a_acc_max = declare_parameter<double>("a_acc_max", dp.a_acc_max);
    dp.a_dec_max = declare_parameter<double>("a_dec_max", dp.a_dec_max);
    dp.w_acc_max = declare_parameter<double>("w_acc_max", dp.w_acc_max);
    dp.window_dt_s = declare_parameter<double>("window_dt_s", dp.window_dt_s);
    dp.eta_omega = declare_parameter<double>("eta_omega", dp.eta_omega);
    dp.horizon_s = declare_parameter<double>("horizon_s", dp.horizon_s);
    dp.sim_dt_s = declare_parameter<double>("sim_dt_s", dp.sim_dt_s);
    dp.v_samples = declare_parameter<int>("v_samples", dp.v_samples);
    dp.w_samples = declare_parameter<int>("w_samples", dp.w_samples);
    dp.half_length = declare_parameter<double>("footprint_half_length", dp.half_length);
    dp.half_width = declare_parameter<double>("footprint_half_width", dp.half_width);
    dp.cell_epsilon = declare_parameter<double>("cell_epsilon", dp.cell_epsilon);
    dp.lidar_margin_m = declare_parameter<double>("lidar_margin_m", dp.lidar_margin_m);
    dp.a_brake = declare_parameter<double>("a_brake", dp.a_brake);
    dp.t_react = declare_parameter<double>("t_react", dp.t_react);
    dp.a_comfort = declare_parameter<double>("a_comfort", dp.a_comfort);
    dp.d_margin_m = declare_parameter<double>("d_margin_m", dp.d_margin_m);
    dp.v_min_ref = declare_parameter<double>("v_min_ref", dp.v_min_ref);
    dp.ttc_min_s = declare_parameter<double>("ttc_min_s", dp.ttc_min_s);
    dp.clearance_influence_m = declare_parameter<double>(
      "clearance_influence_m", dp.clearance_influence_m);
    dp.lookahead_min_m = declare_parameter<double>("lookahead_min_m", dp.lookahead_min_m);
    dp.lookahead_max_m = declare_parameter<double>("lookahead_max_m", dp.lookahead_max_m);
    dp.lookahead_time_s = declare_parameter<double>("lookahead_time_s", dp.lookahead_time_s);
    dp.goal_tolerance_m = declare_parameter<double>("goal_tolerance_m", dp.goal_tolerance_m);
    dp.goal_slowdown_dist_m = declare_parameter<double>(
      "goal_slowdown_dist_m", dp.goal_slowdown_dist_m);
    dp.w_path = declare_parameter<double>("w_path", dp.w_path);
    dp.w_heading = declare_parameter<double>("w_heading", dp.w_heading);
    dp.w_clearance = declare_parameter<double>("w_clearance", dp.w_clearance);
    dp.w_corridor = declare_parameter<double>("w_corridor", dp.w_corridor);
    dp.w_vel = declare_parameter<double>("w_vel", dp.w_vel);
    dp.w_smooth = declare_parameter<double>("w_smooth", dp.w_smooth);
    dp.w_cost = declare_parameter<double>("w_cost", dp.w_cost);
    dp.w_reverse = declare_parameter<double>("w_reverse", dp.w_reverse);
    dp.d_emergency_guard_m = declare_parameter<double>(
      "d_emergency_guard_m", dp.d_emergency_guard_m);
    dp.d_emergency = declare_parameter<double>("d_emergency", dp.d_emergency);
    dp.d_collision = declare_parameter<double>("d_collision", dp.d_collision);
    dp.d_stop_margin = declare_parameter<double>("d_stop_margin", dp.d_stop_margin);
    dp.dynamic_stop_distance = declare_parameter<bool>(
      "dynamic_stop_distance", dp.dynamic_stop_distance);
    dp.min_rotate_rad = declare_parameter<double>("min_rotate_rad", dp.min_rotate_rad);
    dp.reverse_enabled = declare_parameter<bool>("reverse_enabled", dp.reverse_enabled);
    dp.reverse_v_min = declare_parameter<double>("reverse_v_min", dp.reverse_v_min);
    dp.reverse_v_max = declare_parameter<double>("reverse_v_max", dp.reverse_v_max);
    dp.reverse_w_max = declare_parameter<double>("reverse_w_max", dp.reverse_w_max);
    dp.reverse_max_distance_m = declare_parameter<double>(
      "reverse_max_distance_m", dp.reverse_max_distance_m);
    dp.reverse_target_distance_m = declare_parameter<double>(
      "reverse_target_distance_m", dp.reverse_target_distance_m);
    dp.reverse_timeout_s = declare_parameter<double>("reverse_timeout_s", dp.reverse_timeout_s);
    dp.reverse_cooldown_s = declare_parameter<double>("reverse_cooldown_s", dp.reverse_cooldown_s);
    dp.reverse_trigger_clearance_m = declare_parameter<double>(
      "reverse_trigger_clearance_m", dp.reverse_trigger_clearance_m);
    dp.reverse_release_gain_m = declare_parameter<double>(
      "reverse_release_gain_m", dp.reverse_release_gain_m);

    lidar_params_.half_length_m = dp.half_length;
    lidar_params_.half_width_m = dp.half_width;

    controller_.setParams(dp);
    if (!controller_.paramsError().empty()) {
      throw std::runtime_error("local_controller_node: " + controller_.paramsError());
    }

    // Load ADR-0054 recovery parameters (shared 6 criteria parity).
    agc_ground::LocalRecoveryParams rp;
    rp.monitor.window_s = declare_parameter<double>("recovery.window_s", rp.monitor.window_s);
    rp.monitor.progress_translation_m = declare_parameter<double>(
      "recovery.progress_translation_m", rp.monitor.progress_translation_m);
    rp.monitor.progress_rotation_rad = declare_parameter<double>(
      "recovery.progress_rotation_rad", rp.monitor.progress_rotation_rad);
    rp.monitor.cmd_v_eps = declare_parameter<double>("recovery.cmd_v_eps", rp.monitor.cmd_v_eps);
    rp.monitor.cmd_w_eps = declare_parameter<double>("recovery.cmd_w_eps", rp.monitor.cmd_w_eps);
    rp.monitor.yaw_flip_rad = declare_parameter<double>(
      "recovery.yaw_flip_rad", rp.monitor.yaw_flip_rad);
    rp.replan_wait_s = declare_parameter<double>("recovery.replan_wait_s", rp.replan_wait_s);
    rp.verify_s = declare_parameter<double>("recovery.verify_s", rp.verify_s);
    rp.cooldown_s = declare_parameter<double>("recovery.cooldown_s", rp.cooldown_s);
    rp.max_attempts = declare_parameter<int>("recovery.max_attempts", rp.max_attempts);
    rp.total_budget_s = declare_parameter<double>("recovery.total_budget_s", rp.total_budget_s);
    safety_enforce_ = declare_parameter<bool>("recovery.safety_enforce", true);
    recovery_ = agc_ground::LocalRecoveryFsm(rp);

    const auto step_mode = declare_parameter<std::string>("step_mode", "realtime");
    (void)step_mode;
    const auto tracker_algorithm = declare_parameter<std::string>(
      "tracker_algorithm", "local_dwa_se2");
    tracker_algorithm_ = tracker_algorithm.empty() ? "local_dwa_se2" : tracker_algorithm;

    // TF2 buffer for LiDAR point cloud -> agc_world transform.
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_buffer_->setCreateTimerInterface(
      std::make_shared<tf2_ros::CreateTimerROS>(
        get_node_base_interface(), get_node_timers_interface()));
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_, this, false);

    const auto cmd_deadline_ms = std::max<int64_t>(
      100, static_cast<int64_t>(std::ceil(3000.0 / std::max(1.0, rate_hz_))));
    cmd_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>(
      cmd_raw_topic, agc_control::controlCmdQoS(std::chrono::milliseconds(cmd_deadline_ms)),
      qos_monitor_.pubOptions(cmd_raw_topic));
    replan_pub_ = create_publisher<std_msgs::msg::String>(
      replan_request_topic, agc_control::controlCmdQoS(),
      qos_monitor_.pubOptions(replan_request_topic));
    recovery_status_pub_ = create_publisher<std_msgs::msg::String>(
      recovery_status_topic, agc_control::stateLatchedQoS(),
      qos_monitor_.pubOptions(recovery_status_topic));

    sub_path_ = create_subscription<nav_msgs::msg::Path>(
      path_topic, agc_control::controlCmdQoS(),
      [this](nav_msgs::msg::Path::ConstSharedPtr msg) {onPath(*msg);},
      qos_monitor_.subOptions(path_topic));

    const auto nav_topic = map_topic + "/navigation";
    sub_map_ = create_subscription<Navigation>(
      nav_topic, agc_control::stateLatchedQoS(),
      [this](Navigation::ConstSharedPtr msg) {onNavigationMap(msg);},
      qos_monitor_.subOptions(nav_topic));

    sub_odom_ = create_subscription<GroundOdomState>(
      odom_topic, agc_control::controlCmdQoS(),
      [this](GroundOdomState::ConstSharedPtr msg) {onOdomState(*msg);},
      qos_monitor_.subOptions(odom_topic));

    sub_state_ = create_subscription<agc_msgs::msg::AgcTaskState>(
      state_topic, agc_control::stateLatchedQoS(),
      [this](agc_msgs::msg::AgcTaskState::ConstSharedPtr msg) {onTaskState(*msg);},
      qos_monitor_.subOptions(state_topic));

    if (safety_enforce_) {
      sub_safety_ = create_subscription<SafetyStatus>(
        safety_status_topic, agc_control::stateLatchedQoS(),
        [this](SafetyStatus::ConstSharedPtr msg) {onSafetyStatus(*msg);},
        qos_monitor_.subOptions(safety_status_topic));
    }

    sub_lidar_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      lidar_topic, agc_control::sensorStreamQoS(),
      [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {onLidar(*msg);},
      qos_monitor_.subOptions(lidar_topic));

    sub_reset_epoch_ = create_subscription<std_msgs::msg::Int32>(
      "/agc/scenario/reset_epoch", agc_control::stateLatchedQoS(),
      [this](std_msgs::msg::Int32::ConstSharedPtr msg) {
        if (msg->data < 0 || (reset_epoch_ && msg->data <= *reset_epoch_)) {return;}
        if (reset_epoch_) {
          episode_changed_ = true;
          resetRuntimeState();
        }
        reset_epoch_ = msg->data;
      },
      qos_monitor_.subOptions("/agc/scenario/reset_epoch"));

    const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(1.0 / std::max(1.0, rate_hz_)));
    timer_ = rclcpp::create_timer(this, get_clock(), period, [this]() {tick();});
    clock_guard_.attach(get_clock(), get_logger());
    clock_guard_.trackTimer(timer_);
    clock_guard_.onJump([this](const agc_control::ClockJumpEvent & ev) {
      if (!ev.needsReset()) {return;}
      episode_changed_ = true;
      resetRuntimeState();
    });

    RCLCPP_INFO(
      get_logger(),
      "local_controller_node started (tracker=%s, rate=%.1f Hz, reverse=%s, safety_enforce=%s)",
      tracker_algorithm_.c_str(), rate_hz_,
      dp.reverse_enabled ? "true" : "false",
      safety_enforce_ ? "true" : "false");
  }

private:
  static bool validStamp(const builtin_interfaces::msg::Time & t)
  {
    return t.sec >= 0 && t.nanosec < 1000000000u;
  }

  void resetRuntimeState()
  {
    controller_.reset();
    recovery_.reset();
    path_.clear();
    path_id_.clear();
    have_path_ = false;
    progress_s_ = 0.0;
    have_map_ = false;
    map_valid_ = false;
    map_.reset();
    ground_snapshot_.reset();
    have_odom_ = false;
    odom_valid_ = false;
    odom_finite_ = false;
    lidar_points_.clear();
    last_lidar_stamp_s_ = -1.0;
    prev_cmd_v_ = 0.0;
    prev_cmd_w_ = 0.0;
    safety_non_driving_ = false;
    degraded_perception_ = false;
  }

  void onPath(const nav_msgs::msg::Path & msg)
  {
    if (msg.header.frame_id != world_frame_ || msg.poses.size() < 2) {
      have_path_ = false;
      path_.clear();
      return;
    }
    std::vector<agc_ground::LocalPathPoint> pts;
    pts.reserve(msg.poses.size());
    double s = 0.0;
    for (size_t i = 0; i < msg.poses.size(); ++i) {
      const auto & p = msg.poses[i].pose;
      if (!std::isfinite(p.position.x) || !std::isfinite(p.position.y)) {
        have_path_ = false;
        path_.clear();
        return;
      }
      if (i > 0) {
        s += std::hypot(p.position.x - pts.back().x, p.position.y - pts.back().y);
      }
      const double yaw = agc_ground::validGroundOrientation(p.orientation) ?
        agc_ground::groundYaw(p.orientation) : 0.0;
      pts.push_back({p.position.x, p.position.y, yaw, s});
    }
    // Fill path tangent yaw when poses carry unit identity quaternion.
    for (size_t i = 0; i + 1 < pts.size(); ++i) {
      const double dx = pts[i + 1].x - pts[i].x;
      const double dy = pts[i + 1].y - pts[i].y;
      if (std::hypot(dx, dy) > 1e-4) {
        pts[i].yaw = std::atan2(dy, dx);
      }
    }
    if (pts.size() >= 2) {pts.back().yaw = pts[pts.size() - 2].yaw;}

    path_ = std::move(pts);
    have_path_ = true;
    path_stamp_s_ = validStamp(msg.header.stamp) ?
      rclcpp::Time(msg.header.stamp).seconds() : now().seconds();
    ++path_seq_;
    path_id_ = std::to_string(path_seq_) + "@" + std::to_string(
      static_cast<int64_t>(path_stamp_s_ * 1000.0));
    progress_s_ = 0.0;
  }

  void onNavigationMap(const Navigation::ConstSharedPtr & msg)
  {
    if (msg->schema_version != Navigation::VERSION) {
      have_map_ = false;
      map_valid_ = false;
      map_.reset();
      ground_snapshot_.reset();
      return;
    }
    if (reset_epoch_ && msg->epoch_id != *reset_epoch_) {return;}
    const auto & grid = msg->risk.map;
    map_valid_ = msg->valid && validStamp(grid.header.stamp) &&
      grid.header.frame_id == world_frame_ && !grid.data.empty();
    have_map_ = map_valid_;
    if (!have_map_) {
      map_.reset();
      ground_snapshot_.reset();
      return;
    }
    map_ = nav_msgs::msg::OccupancyGrid::ConstSharedPtr(msg, &grid);
    map_stamp_s_ = rclcpp::Time(grid.header.stamp).seconds();
    ground_snapshot_ = GroundSnapshot::ConstSharedPtr(msg, &msg->risk);
  }

  void onOdomState(const GroundOdomState & state)
  {
    const bool known = state.schema_version == GroundOdomState::VERSION;
    if (known && reset_epoch_ && state.epoch_id != *reset_epoch_) {return;}
    if (!known || !state.valid) {
      odom_valid_ = false;
      odom_finite_ = false;
      return;
    }
    const auto & m = state.odom;
    odom_ = m;
    odom_valid_ = true;
    have_odom_ = true;
    odom_stamp_s_ = validStamp(m.header.stamp) ? rclcpp::Time(m.header.stamp).seconds() : -1.0;
    odom_finite_ = odom_stamp_s_ > 0.0 &&
      m.header.frame_id == world_frame_ &&
      m.child_frame_id == cmd_frame_ &&
      agc_ground::validGroundOrientation(m.pose.pose.orientation) &&
      std::isfinite(m.pose.pose.position.x) &&
      std::isfinite(m.pose.pose.position.y) &&
      std::isfinite(m.twist.twist.linear.x) &&
      std::isfinite(m.twist.twist.angular.z);
  }

  void onTaskState(const agc_msgs::msg::AgcTaskState & msg)
  {
    task_state_ = msg.state;
    have_task_state_ = true;
    task_stamp_s_ = validStamp(msg.header.stamp) ?
      rclcpp::Time(msg.header.stamp).seconds() : now().seconds();
  }

  void onSafetyStatus(const SafetyStatus & msg)
  {
    const std::string & s = msg.state;
    safety_non_driving_ = (s != "PASS" && s != "SLOW");
    degraded_perception_ = msg.lidar_stale || msg.cam_degraded;
  }

  void onLidar(const sensor_msgs::msg::PointCloud2 & msg)
  {
    if (!odom_valid_ || !have_odom_ || !odom_finite_ ||
      msg.is_bigendian || msg.width == 0 || msg.height == 0 ||
      static_cast<uint64_t>(msg.width) * msg.height > static_cast<uint64_t>(lidar_max_points_) ||
      msg.point_step < 3 * sizeof(float) || msg.point_step > 128 ||
      static_cast<uint64_t>(msg.point_step) * msg.width > msg.row_step ||
      static_cast<uint64_t>(msg.row_step) * msg.height != msg.data.size())
    {
      return;
    }
    std::array<uint32_t, 3> offsets{};
    const std::array<std::string, 3> names{"x", "y", "z"};
    for (size_t i = 0; i < 3; ++i) {
      const auto f = std::find_if(msg.fields.begin(), msg.fields.end(),
        [&](const auto & field) {return field.name == names[i];});
      if (f == msg.fields.end() || f->datatype != sensor_msgs::msg::PointField::FLOAT32 ||
        f->count != 1 || f->offset > msg.point_step - sizeof(float) ||
        f->offset % sizeof(float) != 0)
      {
        return;
      }
      offsets[i] = f->offset;
    }
    if (offsets[0] == offsets[1] || offsets[0] == offsets[2] || offsets[1] == offsets[2]) {return;}

    const rclcpp::Time time(msg.header.stamp);
    const double stamp = time.seconds();
    const double age = now().seconds() - stamp;
    if (stamp <= last_lidar_stamp_s_ || !(age >= 0.0 && age <= lidar_max_age_s_)) {return;}

    tf2::Transform world_from_lidar, body_from_lidar;
    try {
      const auto body_tf = tf_buffer_->lookupTransform(world_frame_, lidar_body_frame_, time);
      const double z = body_tf.transform.translation.z;
      if (!(z >= 0.0 && z <= 0.25)) {return;}
      tf2::fromMsg(
        tf_buffer_->lookupTransform(world_frame_, msg.header.frame_id, time).transform,
        world_from_lidar);
      tf2::fromMsg(
        tf_buffer_->lookupTransform(lidar_body_frame_, msg.header.frame_id, time).transform,
        body_from_lidar);
    } catch (const tf2::TransformException &) {
      return;
    }

    agc_ground::LidarWorldFrame frame{stamp, {}};
    for (uint32_t row = 0; row < msg.height; ++row) {
      for (uint32_t col = 0; col < msg.width; ++col) {
        const auto * data = msg.data.data() + static_cast<size_t>(row) * msg.row_step +
          static_cast<size_t>(col) * msg.point_step;
        std::array<float, 3> xyz{};
        for (size_t i = 0; i < 3; ++i) {std::memcpy(&xyz[i], data + offsets[i], sizeof(float));}
        const double range = std::hypot(xyz[0], xyz[1], xyz[2]);
        if (!(range >= 0.2 && range <= 20.0)) {continue;}
        const tf2::Vector3 local(xyz[0], xyz[1], xyz[2]);
        const auto body = body_from_lidar * local;
        const auto world = world_from_lidar * local;
        if (!agc_ground::lidarPointBlocks(body.x(), body.y(), world.z(), lidar_params_)) {continue;}
        frame.points.push_back({world.x(), world.y()});
      }
    }
    agc_ground::deduplicateLidarWorldFrame(frame, lidar_voxel_size_m_, lidar_dedup_ws_);
    lidar_points_ = std::move(frame.points);
    lidar_voxel_radius_m_ = frame.voxel_radius_m;
    last_lidar_stamp_s_ = stamp;
  }

  bool isAuthorized() const
  {
    if (!have_task_state_) {return false;}
    return std::find(permit_states_.begin(), permit_states_.end(), task_state_) !=
           permit_states_.end();
  }

  void publishCmd(const rclcpp::Time & stamp, double v, double w)
  {
    geometry_msgs::msg::TwistStamped msg;
    msg.header.stamp = stamp;
    msg.header.frame_id = cmd_frame_;
    msg.twist.linear.x = std::isfinite(v) ? v : 0.0;
    msg.twist.angular.z = std::isfinite(w) ? w : 0.0;
    cmd_pub_->publish(msg);
    prev_cmd_v_ = msg.twist.linear.x;
    prev_cmd_w_ = msg.twist.angular.z;
  }

  void publishReplanRequest(
    const std::string & reason, const agc_ground::LocalRecoveryDecision & dec, double now_s)
  {
    std::ostringstream os;
    os << std::fixed << std::setprecision(3)
       << "{\"reason\":\"" << reason << "\""
       << ",\"state\":\"" << dec.state << "\""
       << ",\"classification\":\"" << dec.classification << "\""
       << ",\"attempts\":" << dec.attempts
       << ",\"state_s\":" << now_s << "}";
    std_msgs::msg::String msg;
    msg.data = os.str();
    replan_pub_->publish(msg);
  }

  void publishRecoveryStatus(
    const agc_ground::LocalRecoveryDecision & dec,
    const agc_ground::LocalDwaOutput & dwa,
    double compute_ms, double now_s)
  {
    const bool state_changed = (dec.state != last_status_state_) || (dwa.mode != last_status_mode_);
    if (!state_changed && (now_s - last_status_pub_s_) < 1.0 / std::max(0.1, recovery_status_rate_hz_)) {
      return;
    }
    last_status_state_ = dec.state;
    last_status_mode_ = dwa.mode;
    last_status_pub_s_ = now_s;

    std::ostringstream os;
    os << std::fixed << std::setprecision(4)
       << "{\"arm\":\"rl\",\"recovery_capable\":true"
       << ",\"tracker_algorithm\":\"" << tracker_algorithm_ << "\""
       << ",\"state\":\"" << dec.state << "\""
       << ",\"classification\":\"" << dec.classification << "\""
       << ",\"action\":\"" << dec.action << "\""
       << ",\"mode\":\"" << dwa.mode << "\""
       << ",\"reverse_active\":" << (dwa.reverse_active ? "true" : "false")
       << ",\"attempts\":" << dec.attempts
       << ",\"max_attempts\":" << dec.max_attempts
       << ",\"replan_requests\":" << dec.replan_requests
       << ",\"latched\":" << (dec.latched ? "true" : "false")
       << ",\"safety_stop\":" << (dec.safety_stop ? "true" : "false")
       << ",\"stalled_s\":" << dec.stalled_s
       << ",\"progress_m\":" << dec.progress_m
       << ",\"progress_rad\":" << dec.progress_rad
       << ",\"forward_clearance_m\":" << dwa.forward_clearance_m
       << ",\"min_clearance_m\":" << dwa.min_clearance_m
       << ",\"v_ref_mps\":" << dwa.v_ref_mps
       << ",\"feasible_candidates\":" << dwa.feasible_candidates
       << ",\"compute_ms\":" << compute_ms
       << ",\"reason\":\"" << dec.reason << "\"}";
    std_msgs::msg::String msg;
    msg.data = os.str();
    recovery_status_pub_->publish(msg);
  }

  void tick()
  {
    const auto t_wall_start = std::chrono::steady_clock::now();
    const rclcpp::Time t_now = now();
    const double now_s = t_now.seconds();

    const bool odom_fresh = have_odom_ && odom_valid_ && odom_finite_ &&
      (now_s - odom_stamp_s_ <= odom_timeout_s_) && (now_s >= odom_stamp_s_ - 0.05);
    const bool map_fresh = have_map_ && map_valid_ && map_ &&
      (now_s - map_stamp_s_ <= map_timeout_s_) && (now_s >= map_stamp_s_ - 0.05);
    const bool path_fresh = have_path_ && path_.size() >= 2 &&
      (now_s - path_stamp_s_ <= path_max_age_s_);
    const bool state_fresh = have_task_state_ && (now_s - task_stamp_s_ <= state_timeout_s_);
    const bool authorized = state_fresh && isAuthorized();
    const bool inputs_trusted = odom_fresh && map_fresh && path_fresh;

    agc_ground::LocalDwaOutput dwa;
    double x = 0.0, y = 0.0, yaw = 0.0, cur_v = 0.0, cur_w = 0.0;
    if (odom_fresh) {
      x = odom_.pose.pose.position.x;
      y = odom_.pose.pose.position.y;
      yaw = agc_ground::groundYaw(odom_.pose.pose.orientation);
      cur_v = odom_.twist.twist.linear.x;
      cur_w = odom_.twist.twist.angular.z;
    }

    if (inputs_trusted && authorized) {
      // Apply ADR-0063 GroundMapSnapshot self-occlusion exemption before planning.
      agc_ground::GroundMapFootprint fp{
        x, y, yaw, controller_.params().half_length, controller_.params().half_width,
        odom_.header.stamp, odom_.header.frame_id};
      const int8_t * cells = snapshot_view_.cells(
        *map_, ground_snapshot_.get(), fp, t_now.nanoseconds());

      agc_ground::LocalDwaInput in;
      in.now_s = now_s;
      in.x = x;
      in.y = y;
      in.yaw = yaw;
      in.cur_v = cur_v;
      in.cur_w = cur_w;
      in.prev_cmd_v = prev_cmd_v_;
      in.prev_cmd_w = prev_cmd_w_;
      in.map.data = cells;
      in.map.width = static_cast<int>(map_->info.width);
      in.map.height = static_cast<int>(map_->info.height);
      in.map.resolution = map_->info.resolution;
      in.map.origin_x = map_->info.origin.position.x;
      in.map.origin_y = map_->info.origin.position.y;
      in.map.frame_ok = true;
      in.map.stamp_s = map_stamp_s_;
      in.map_valid = true;

      const bool lidar_fresh = last_lidar_stamp_s_ > 0.0 &&
        (now_s - last_lidar_stamp_s_ <= lidar_max_age_s_);
      if (lidar_fresh && !lidar_points_.empty()) {
        in.lidar_points = &lidar_points_;
        in.lidar_voxel_radius_m = lidar_voxel_radius_m_;
      }
      in.path = &path_;
      in.progress_s_hint = progress_s_;
      in.recovery_suspected =
        (recovery_.state() == "SUSPECTED" || recovery_.state() == "VERIFY" ||
        (safety_enforce_ && safety_non_driving_));
      in.allow_reverse = true;

      dwa = controller_.compute(in);
      if (dwa.valid) {
        progress_s_ = std::max(progress_s_, dwa.progress_s);
      }
    }

    // Step ADR-0054 recovery FSM.
    agc_ground::LocalRecoveryInput rin;
    rin.now_s = now_s;
    rin.authorized = authorized;
    rin.inputs_trusted = inputs_trusted;
    rin.at_goal = dwa.finished;
    rin.cmd_v = dwa.valid ? dwa.v : 0.0;
    rin.cmd_w = dwa.valid ? dwa.w : 0.0;
    rin.x = x;
    rin.y = y;
    rin.yaw = yaw;
    rin.safety_non_driving = safety_enforce_ && safety_non_driving_;
    rin.path_id = path_id_;
    rin.episode_changed = episode_changed_;
    rin.degraded_perception = degraded_perception_;
    rin.reverse_active = dwa.reverse_active;
    episode_changed_ = false;

    const auto rdec = recovery_.step(rin);

    double out_v = 0.0, out_w = 0.0;
    if (rdec.action == "track" && dwa.valid && !dwa.finished) {
      out_v = dwa.v;
      out_w = dwa.w;
    }

    if (rdec.replan_request) {
      publishReplanRequest("recovery_requested", rdec, now_s);
    } else if (dwa.request_replan) {
      publishReplanRequest("reverse_escape_complete", rdec, now_s);
    }

    publishCmd(t_now, out_v, out_w);

    const double compute_ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - t_wall_start).count();
    publishRecoveryStatus(rdec, dwa, compute_ms, now_s);
  }

  agc_control::SimClockGuard clock_guard_;
  agc_control::QosEventMonitor qos_monitor_;
  agc_ground::LocalDwaController controller_;
  agc_ground::LocalRecoveryFsm recovery_;
  agc_ground::GroundMapSnapshotView snapshot_view_;
  agc_ground::LidarSafetyParams lidar_params_;
  agc_ground::LidarVoxelDedupWorkspace lidar_dedup_ws_;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;

  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr replan_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr recovery_status_pub_;

  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr sub_path_;
  rclcpp::Subscription<Navigation>::SharedPtr sub_map_;
  rclcpp::Subscription<GroundOdomState>::SharedPtr sub_odom_;
  rclcpp::Subscription<agc_msgs::msg::AgcTaskState>::SharedPtr sub_state_;
  rclcpp::Subscription<SafetyStatus>::SharedPtr sub_safety_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_lidar_;
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr sub_reset_epoch_;
  rclcpp::TimerBase::SharedPtr timer_;

  std::string world_frame_, cmd_frame_, lidar_frame_, lidar_body_frame_, tracker_algorithm_;
  double rate_hz_{20.0}, recovery_status_rate_hz_{5.0};
  double odom_timeout_s_{0.5}, map_timeout_s_{2.0}, path_max_age_s_{9.0}, state_timeout_s_{3.0};
  double lidar_max_age_s_{0.35}, lidar_voxel_size_m_{0.05};
  int lidar_max_points_{5760};
  bool safety_enforce_{true};
  std::vector<int> permit_states_;

  std::optional<int32_t> reset_epoch_;
  std::vector<agc_ground::LocalPathPoint> path_;
  bool have_path_{false};
  double path_stamp_s_{-1.0};
  uint64_t path_seq_{0};
  std::string path_id_;
  double progress_s_{0.0};

  nav_msgs::msg::OccupancyGrid::ConstSharedPtr map_;
  GroundSnapshot::ConstSharedPtr ground_snapshot_;
  bool have_map_{false}, map_valid_{false};
  double map_stamp_s_{-1.0};

  nav_msgs::msg::Odometry odom_;
  bool have_odom_{false}, odom_valid_{false}, odom_finite_{false};
  double odom_stamp_s_{-1.0};

  bool have_task_state_{false}, episode_changed_{false};
  int task_state_{0};
  double task_stamp_s_{-1.0};

  bool safety_non_driving_{false}, degraded_perception_{false};

  std::vector<std::array<double, 2>> lidar_points_;
  double lidar_voxel_radius_m_{0.0};
  double last_lidar_stamp_s_{-1.0};

  double prev_cmd_v_{0.0}, prev_cmd_w_{0.0};
  std::string last_status_state_, last_status_mode_;
  double last_status_pub_s_{-1e9};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LocalControllerNode>());
  rclcpp::shutdown();
  return 0;
}
