// ground_safety_filter —— 地面安全层（自研，ADR-0045）。
// 唯一职责：把 `/agc/ground/cmd_vel_raw` 的**速度意图**按可停性判据裁剪或归零。

#include <algorithm>
#include <array>
#include <chrono>
#include <deque>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <agc_msgs/msg/map_source_status.hpp>
#include "agc_ground/lidar_safety_filter.hpp"
#include <cmath>
#include <cstring>
#include <iterator>
#include <sstream>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>

#include <agc_msgs/msg/agc_task_state.hpp>

#include "agc_ground/ground_map_snapshot.hpp"
#include "agc_ground/safety_policy.hpp"

class GroundSafetyFilter : public rclcpp::Node
{
  using GroundSnapshot = agc_ground::GroundMapSnapshotView::Snapshot;

public:
  GroundSafetyFilter()
  : Node("ground_safety_filter")
  {
    const auto in_topic = declare_parameter<std::string>(
      "cmd_in_topic", "/agc/ground/cmd_vel_raw");
    const auto out_topic = declare_parameter<std::string>(
      "cmd_out_topic", "/agc/ground/cmd_vel");
    const auto map_topic = declare_parameter<std::string>("map_topic", "/agc/map");
    const auto map_valid_topic = declare_parameter<std::string>(
      "map_valid_topic", "/agc/map/valid");
    const auto odom_topic = declare_parameter<std::string>(
      "odom_topic", "/agc/ground/odom");
    const auto odom_valid_topic = declare_parameter<std::string>(
      "odom_valid_topic", "/agc/ground/odom_valid");
    const auto state_topic = declare_parameter<std::string>(
      "state_topic", "/agc/task/state");
    const auto status_topic = declare_parameter<std::string>(
      "status_topic", "/agc/ground/safety_status");
    expected_cmd_frame_ = declare_parameter<std::string>(
      "expected_cmd_frame", "car/base_link");
    expected_map_frame_ = declare_parameter<std::string>(
      "expected_map_frame", "world");
    rate_hz_ = declare_parameter<double>("rate_hz", 20.0);
    budget_ms_ = declare_parameter<double>("budget_ms", 20.0);
    // 步进式"整拍预算"：实际测量耗时会写进诊断；超过 budget_ms 记 BUDGET_EXCEEDED。
    // 这样"超预算"是一条**显式状态**，不是静默变慢。

    agc_ground::SafetyParams p;
    p.d_emergency = declare_parameter<double>("d_emergency", p.d_emergency);
    p.d_collision = declare_parameter<double>("d_collision", p.d_collision);
    p.d_safety = declare_parameter<double>("d_safety", p.d_safety);
    p.d_recover_slow = declare_parameter<double>("d_recover_slow", p.d_collision);
    p.d_recover_pass = declare_parameter<double>("d_recover_pass", p.d_safety + 0.5);
    p.recover_ticks = declare_parameter<int>("recover_ticks", p.recover_ticks);
    p.t_cmd_timeout = declare_parameter<double>("t_cmd_timeout", p.t_cmd_timeout);
    p.t_body_timeout = declare_parameter<double>("t_body_timeout", p.t_body_timeout);
    p.t_map_timeout = declare_parameter<double>("t_map_timeout", p.t_map_timeout);
    p.t_permit_timeout = declare_parameter<double>("t_permit_timeout", p.t_permit_timeout);
    p.v_cap = declare_parameter<double>("v_cap", p.v_cap);
    p.w_cap = declare_parameter<double>("w_cap", p.w_cap);
    p.footprint_half_length = declare_parameter<double>(
      "footprint_half_length", p.footprint_half_length);
    p.footprint_half_width = declare_parameter<double>(
      "footprint_half_width", p.footprint_half_width);
    p.a_brake = declare_parameter<double>("a_brake", p.a_brake);
    p.t_react = declare_parameter<double>("t_react", p.t_react);
    p.cell_epsilon = declare_parameter<double>("cell_epsilon", p.cell_epsilon);
    p.slow_min_ratio = declare_parameter<double>("slow_min_ratio", p.slow_min_ratio);
    p.unknown_ratio_limit = declare_parameter<double>(
      "unknown_ratio_limit", p.unknown_ratio_limit);
    p.sweep_cell_limit = declare_parameter<int>("sweep_cell_limit", p.sweep_cell_limit);
    p.sweep_pose_samples = declare_parameter<int>(
      "sweep_pose_samples", p.sweep_pose_samples);
    p.enforce = declare_parameter<bool>("enforce", p.enforce);
    p.permit_require = declare_parameter<bool>("permit_require", p.permit_require);
    const auto permit_states = declare_parameter<std::vector<int64_t>>(
      "permit_states", {3, 4});   // GROUND_APPROACH / TRACKING_SUCCESS
    p.permit_states.clear();
    for (auto s : permit_states) {p.permit_states.push_back(static_cast<int>(s));}

    lidar_params_.half_length_m = p.footprint_half_length;
    lidar_params_.half_width_m = p.footprint_half_width;
    lidar_params_.h_min_m = declare_parameter<double>("lidar_h_min_m", 0.15);
    lidar_params_.h_top_m = declare_parameter<double>("lidar_h_top_m", 0.623);
    lidar_mount_z_ = declare_parameter<double>("lidar_mount_z_m", 0.48);
    lidar_max_age_ = declare_parameter<double>("lidar_max_age_s", 0.3);
    lidar_memory_s_ = declare_parameter<double>("lidar_memory_s", 2.0);
    lidar_stale_cap_ = declare_parameter<double>("v_max_lidar_degraded", 0.8);
    camera_stale_cap_ = declare_parameter<double>("v_max_cam_degraded", 1.0);
    lidar_sweep_margin_ = declare_parameter<double>("lidar_sweep_margin_m", 0.10);
    if (!(lidar_max_age_ > 0.0 && lidar_max_age_ <= lidar_memory_s_ && lidar_memory_s_ <= 2.0 &&
      lidar_mount_z_ > 0.0 && lidar_mount_z_ <= 1.0 && lidar_params_.h_min_m > 0.0 &&
      lidar_params_.h_min_m < lidar_params_.h_top_m && lidar_params_.h_top_m <= 1.0 &&
      lidar_stale_cap_ > 0.0 &&
      lidar_stale_cap_ <= p.v_cap && camera_stale_cap_ > 0.0 && camera_stale_cap_ <= p.v_cap &&
      lidar_sweep_margin_ >= 0.0 && lidar_sweep_margin_ <= p.cell_epsilon))
    {throw std::invalid_argument("invalid lidar safety parameter");}
    policy_.setParams(p);
    // **启动期拒绝非法参数**：静默夹到合法区间会让"配置意图"与"实际行为"脱节。
    if (!policy_.paramsError().empty()) {
      RCLCPP_ERROR(
        get_logger(), "参数非法，拒绝启动：%s（ADR-0045）", policy_.paramsError().c_str());
      throw std::runtime_error("ground_safety_filter: " + policy_.paramsError());
    }

    // 输出用**非 latched、非 transient_local**：这是持续的实时命令流，不是状态快照。
    pub_ = create_publisher<geometry_msgs::msg::TwistStamped>(out_topic, 10);
    // 诊断 latched（transient_local）：任何时刻都能读到最近一次判定（非 ABI、非命令者）。
    status_pub_ = create_publisher<std_msgs::msg::String>(
      status_topic, rclcpp::QoS(1).transient_local());

    sub_cmd_ = create_subscription<geometry_msgs::msg::TwistStamped>(
      in_topic, 10,
      [this](geometry_msgs::msg::TwistStamped::SharedPtr m) {onCommand(*m);});
    // 地图是 latched + reliable（map_adapter 的发布 QoS），订阅端必须匹配 durability，
    // 否则晚启动的安全层会一直等不到第一帧（"话题存在 ≠ 有数据"）。
    sub_map_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      map_topic, rclcpp::QoS(1).transient_local().reliable(),
      [this](nav_msgs::msg::OccupancyGrid::SharedPtr m) {onMap(*m);});
    sub_lidar_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      "/agc/car_lidar/points", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {onLidar(*msg);});
    sub_source_ = create_subscription<agc_msgs::msg::MapSourceStatus>(
      map_topic + "/source_status", rclcpp::QoS(2).transient_local().reliable(),
      [this](agc_msgs::msg::MapSourceStatus::ConstSharedPtr m) {
        sources_.push_back(std::move(m));
        if (sources_.size() > 3) {sources_.pop_front();}
      });
    sub_ground_snapshot_ = create_subscription<GroundSnapshot>(
      map_topic + "/ground_snapshot", rclcpp::QoS(1).transient_local().reliable(),
      [this](GroundSnapshot::ConstSharedPtr m) {ground_snapshot_ = m;});
    sub_map_valid_ = create_subscription<std_msgs::msg::Bool>(
      map_valid_topic, rclcpp::QoS(1).transient_local().reliable(),
      [this](std_msgs::msg::Bool::SharedPtr m) {map_valid_ = m->data; have_map_valid_ = true;});
    sub_odom_ = create_subscription<nav_msgs::msg::Odometry>(
      odom_topic, 20,
      [this](nav_msgs::msg::Odometry::SharedPtr m) {onOdom(*m);});
    sub_odom_valid_ = create_subscription<std_msgs::msg::Bool>(
      odom_valid_topic, 10,
      [this](std_msgs::msg::Bool::SharedPtr m) {
        odom_valid_ = m->data;
        have_odom_valid_ = true;
        if (!odom_valid_) {
          ground_snapshot_.reset();
          lidar_poses_.clear(); lidar_frames_.clear(); last_lidar_stamp_ = -1.0;
        }
      });
    sub_goal_ = create_subscription<std_msgs::msg::String>(
      "/agc/ground/goal_info", rclcpp::QoS(1).transient_local().reliable(),
      [this](std_msgs::msg::String::ConstSharedPtr msg) {
        goal_valid_ = false;
        std::istringstream fields(msg->data);
        for (std::string value; std::getline(fields, value, ';'); ) {
          if (value == "valid=1") {goal_valid_ = true; break;}
        }
        goal_update_s_ = now().seconds();
      });
    sub_state_ = create_subscription<agc_msgs::msg::AgcTaskState>(
      state_topic, 10,
      [this](agc_msgs::msg::AgcTaskState::SharedPtr m) {onState(*m);});

    const double hz = (std::isfinite(rate_hz_) && rate_hz_ > 1.0) ? rate_hz_ : 20.0;
    const auto period = std::chrono::duration<double>(1.0 / hz);
    timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(period),
      std::bind(&GroundSafetyFilter::tick, this));

    RCLCPP_INFO(
      get_logger(),
      "地面安全层启动：%s → %s；放行地图 %s，车载激光独立否决；%.1f Hz；预算 %.1f ms",
      in_topic.c_str(), out_topic.c_str(), map_topic.c_str(), hz, budget_ms_);
    // 执行开关必须在启动日志里可见：关闭时输出是全透传（含不做的限幅与零速），
    // 谁看到这条日志都不该把它当成"安全层在工作"。
    if (!policy_.params().enforce) {
      RCLCPP_WARN(
        get_logger(),
        "执行开关关闭（enforce=false）：只判定不执行——state/reason/净空照常发布，"
        "%s 直接透传 %s 原值（不 clamp、不 SLOW 裁剪、不停车）。仅供算法评估，不可部署。",
        out_topic.c_str(), in_topic.c_str());
    }
  }

private:
  void onCommand(const geometry_msgs::msg::TwistStamped & m)
  {
    cmd_ = m;
    have_cmd_ = true;
    cmd_rx_mono_ = std::chrono::steady_clock::now();
  }

  void onMap(const nav_msgs::msg::OccupancyGrid & m)
  {
    map_ = m;
    have_map_ = true;
    map_stamp_s_ = rclcpp::Time(m.header.stamp).seconds();
    map_frame_ok_ = (m.header.frame_id == expected_map_frame_);
  }

  void onOdom(const nav_msgs::msg::Odometry & m)
  {
    odom_ = m;
    have_odom_ = true;
    if (m.header.stamp.sec < 0 || m.header.stamp.nanosec >= 1000000000u) {
      odom_finite_ = false;
      lidar_poses_.clear();
      return;
    }
    odom_stamp_s_ = rclcpp::Time(m.header.stamp).seconds();
    odom_finite_ = agc_ground::validGroundOrientation(m.pose.pose.orientation) &&
      m.header.frame_id == expected_map_frame_ && std::isfinite(m.pose.pose.position.x) &&
      std::isfinite(m.pose.pose.position.y) && std::isfinite(m.pose.pose.position.z);
    if (!odom_finite_) {lidar_poses_.clear(); return;}
    const auto & pos = m.pose.pose.position;
    if (!lidar_poses_.empty() && (odom_stamp_s_ < lidar_poses_.back().stamp ||
      std::hypot(pos.x - lidar_poses_.back().x, pos.y - lidar_poses_.back().y) > 0.5))
    {
      lidar_poses_.clear(); lidar_frames_.clear(); last_lidar_stamp_ = -1.0;
    }
    lidar_poses_.push_back({odom_stamp_s_, pos.x, pos.y,
      agc_ground::groundYaw(m.pose.pose.orientation), pos.z});
    if (lidar_poses_.size() > 96) {lidar_poses_.pop_front();}
  }

  void onState(const agc_msgs::msg::AgcTaskState & m)
  {
    task_state_ = m.state;
    have_permit_ = true;
    permit_stamp_s_ = rclcpp::Time(m.header.stamp).seconds();
  }

  void onLidar(const sensor_msgs::msg::PointCloud2 & msg)
  {
    if (msg.header.frame_id != "agc_car/car/lidar_link/lidar3d" ||
      msg.header.stamp.sec < 0 || msg.header.stamp.nanosec >= 1000000000u || lidar_poses_.empty() ||
      msg.is_bigendian || msg.width == 0 || msg.height == 0 ||
      static_cast<uint64_t>(msg.width) * msg.height > 5760 ||
      msg.point_step < 3 * sizeof(float) || msg.point_step > 128 ||
      static_cast<uint64_t>(msg.point_step) * msg.width > msg.row_step ||
      static_cast<uint64_t>(msg.row_step) * msg.height != msg.data.size()) {return;}
    std::array<uint32_t, 3> offsets{};
    const std::array<std::string, 3> names{"x", "y", "z"};
    for (size_t i = 0; i < 3; ++i) {
      const auto f = std::find_if(msg.fields.begin(), msg.fields.end(),
        [&](const auto & field) {return field.name == names[i];});
      if (f == msg.fields.end() || f->datatype != sensor_msgs::msg::PointField::FLOAT32 ||
        f->count != 1 || f->offset > msg.point_step - sizeof(float) ||
        f->offset % sizeof(float) != 0) {return;}
      offsets[i] = f->offset;
    }
    if (offsets[0] == offsets[1] || offsets[0] == offsets[2] || offsets[1] == offsets[2]) {return;}
    const double stamp = rclcpp::Time(msg.header.stamp).seconds();
    const double age = now().seconds() - stamp;
    if (stamp <= last_lidar_stamp_ || !(age >= 0.0 && age <= lidar_max_age_)) {return;}
    const auto hi = std::lower_bound(lidar_poses_.begin(), lidar_poses_.end(), stamp,
      [](const LidarPose & pose, double time) {return pose.stamp < time;});
    const auto & b = hi == lidar_poses_.end() ? lidar_poses_.back() : *hi;
    const auto & a = (hi == lidar_poses_.begin() || hi == lidar_poses_.end() || b.stamp == stamp)
      ? b : *std::prev(hi);
    if (std::max(std::abs(a.stamp - stamp), std::abs(b.stamp - stamp)) > 0.10) {return;}
    const double f = b.stamp > a.stamp ? (stamp - a.stamp) / (b.stamp - a.stamp) : 0.0;
    const double x = a.x + f * (b.x - a.x), y = a.y + f * (b.y - a.y);
    const double z = a.z + f * (b.z - a.z);
    if (!(z >= 0.0 && z <= 0.25)) {return;}
    const double yaw = a.yaw + f * std::remainder(b.yaw - a.yaw, 2.0 * std::acos(-1.0));
    const double c = std::cos(yaw), sn = std::sin(yaw);
    LidarFrame frame{stamp, {}};
    bool have_return = false;
    for (uint32_t row = 0; row < msg.height; ++row) {
      for (uint32_t col = 0; col < msg.width; ++col) {
        const auto * data = msg.data.data() + static_cast<size_t>(row) * msg.row_step +
          static_cast<size_t>(col) * msg.point_step;
        std::array<float, 3> xyz{};
        for (size_t i = 0; i < 3; ++i) {std::memcpy(&xyz[i], data + offsets[i], sizeof(float));}
        const double range = std::hypot(xyz[0], xyz[1], xyz[2]);
        if (!(range >= 0.2 && range <= 20.0)) {continue;}
        have_return = true;
        if (!agc_ground::lidarPointBlocks(xyz[0], xyz[1], xyz[2] + lidar_mount_z_ + z,
          lidar_params_)) {continue;}
        frame.points.push_back({x + c * xyz[0] - sn * xyz[1], y + sn * xyz[0] + c * xyz[1]});
      }
    }
    if (!have_return) {return;}
    last_lidar_stamp_ = stamp;
    last_lidar_rx_ = std::chrono::steady_clock::now();
    lidar_frames_.push_back(std::move(frame));
    if (lidar_frames_.size() > 24) {lidar_frames_.pop_front();}
  }

  void applyLidar(const agc_ground::SafetyInputs & in, agc_ground::SafetyDecision & decision)
  {
    const auto & p = policy_.params();
    const double age = in.now_s - last_lidar_stamp_;
    lidar_stale_ = last_lidar_stamp_ < 0.0 || !(age >= 0.0 && age <= lidar_max_age_) ||
      std::chrono::duration<double>(std::chrono::steady_clock::now() - last_lidar_rx_).count() > lidar_max_age_;
    while (!lidar_frames_.empty() && (in.now_s < lidar_frames_.front().stamp ||
      in.now_s - lidar_frames_.front().stamp > lidar_memory_s_)) {lidar_frames_.pop_front();}
    const auto source = std::find_if(sources_.rbegin(), sources_.rend(), [&](const auto & status) {
      return status->header.stamp == map_.header.stamp && status->header.frame_id == expected_map_frame_;
    });
    using Status = agc_msgs::msg::MapSourceStatus;
    uint8_t mode = Status::INVALID;
    if (source != sources_.rend()) {
      const auto & status = **source;
      const double elapsed = in.now_s - in.map.stamp_s;
      const bool cam = status.cam_valid && status.cam_age_s >= 0.0 &&
        status.cam_age_s + elapsed <= 1.0;
      const bool lidar = status.lidar_valid && status.lidar_age_s >= 0.0 &&
        status.lidar_age_s + elapsed <= 0.5;
      // Do not re-interpret a FULL snapshot as laser-only before map policy has rebuilt it.
      if (status.mode == Status::FULL && cam) {mode = lidar ? Status::FULL : Status::CAM_ONLY;}
      if (status.mode == Status::CAM_ONLY && cam) {mode = Status::CAM_ONLY;}
      if (status.mode == Status::LIDAR_ONLY && lidar) {mode = Status::LIDAR_ONLY;}
    }
    cam_degraded_ = mode == Status::LIDAR_ONLY;
    if (!agc_ground::isDrivingState(decision.state)) {return;}
    const auto stop = [&](const char * reason) {
      decision.state = agc_ground::SafetyState::kStopCollision;
      decision.reason = reason;
      if (p.enforce) {decision.out_v = 0.0; decision.out_w = 0.0;}
    };
    if (!(goal_valid_ && in.now_s >= goal_update_s_ && in.now_s - goal_update_s_ <= 3.0)) {
      stop("goal_invalid");
      return;
    }
    if (mode == Status::INVALID || (lidar_stale_ && cam_degraded_)) {
      stop("lidar_or_source_status_missing");
      return;
    }
    const double v = std::clamp(in.command.v, -p.v_cap, p.v_cap);
    const double w = std::clamp(in.command.w, -p.w_cap, p.w_cap);
    const double distance = policy_.brakingDistance(v) + std::abs(v) * lidar_max_age_;
    const double stop_time = p.t_react + std::abs(v) / p.a_brake + lidar_max_age_;
    const double c = std::cos(in.body.yaw), sn = std::sin(in.body.yaw);
    for (const auto & frame : lidar_frames_) {
      for (const auto & q : frame.points) {
        const double dx = q[0] - in.body.x, dy = q[1] - in.body.y;
        if (agc_ground::lidarSweptPoint(c * dx + sn * dy, -sn * dx + c * dy,
          v, w, distance, stop_time, p.footprint_half_length, p.footprint_half_width,
          lidar_sweep_margin_, p.sweep_pose_samples))
        {
          stop("lidar_braking_sweep");
          return;
        }
      }
    }
    double cap = p.v_cap;
    if (cam_degraded_) {cap = camera_stale_cap_;}
    if (lidar_stale_ || mode == Status::CAM_ONLY) {cap = std::min(cap, lidar_stale_cap_);}
    if (cap < std::abs(decision.out_v)) {
      decision.reason = cam_degraded_ ? "camera_degraded_speed_cap" : "lidar_degraded_speed_cap";
      if (p.enforce) {
        decision.out_w *= cap / std::abs(decision.out_v);
        decision.out_v = std::copysign(cap, decision.out_v);
      }
    }
  }

  void tick()
  {
    const auto t0 = std::chrono::steady_clock::now();
    const auto tick_stamp = now();

    agc_ground::SafetyInputs in;
    in.now_s = tick_stamp.seconds();

    in.has_command = have_cmd_;
    if (have_cmd_) {
      in.command.v = cmd_.twist.linear.x;
      in.command.w = cmd_.twist.angular.z;
      in.command.frame_ok = (cmd_.header.frame_id == expected_cmd_frame_);
      in.command.finite =
        std::isfinite(cmd_.twist.linear.x) && std::isfinite(cmd_.twist.linear.y) &&
        std::isfinite(cmd_.twist.linear.z) && std::isfinite(cmd_.twist.angular.x) &&
        std::isfinite(cmd_.twist.angular.y) && std::isfinite(cmd_.twist.angular.z);
      in.command.holonomic_ok = std::fabs(cmd_.twist.linear.y) <= 1e-6;
      // 命令年龄用**单调钟**量（与 ROS 时钟解耦）：时钟冻结/回拨时 ROS 年龄恒为 0，
      // 会静默把极旧命令当新鲜。stamp 只用于"未来时间戳"这一条显式异常。
      const double mono_age = std::chrono::duration<double>(
        std::chrono::steady_clock::now() - cmd_rx_mono_).count();
      in.command.stamp_s = in.now_s - mono_age;
    }

    in.has_body = have_odom_;
    if (have_odom_) {
      in.body.x = odom_.pose.pose.position.x;
      in.body.y = odom_.pose.pose.position.y;
      in.body.yaw = agc_ground::groundYaw(odom_.pose.pose.orientation);
      // ADR-0045：`odom_valid` 是必需输入。**未收到前按无效**（fail-closed）：
      // "odom 时间戳仍新"证明不了定位有效；有效标志是独立事实，生产者 30 Hz 发布，
      // 真值链正常时首个样本在 33 ms 内到达，不会因此永久停车。
      in.body.valid = have_odom_valid_ ? odom_valid_ : false;
      in.body.finite = odom_finite_;
      in.body.stamp_s = odom_stamp_s_;
    }

    in.has_map = have_map_;
    if (have_map_) {
      in.map.data = map_.data.empty() ? nullptr : map_.data.data();
      in.map.width = static_cast<int>(map_.info.width);
      in.map.height = static_cast<int>(map_.info.height);
      in.map.resolution = map_.info.resolution;
      in.map.origin_x = map_.info.origin.position.x;
      in.map.origin_y = map_.info.origin.position.y;
      in.map.frame_ok = map_frame_ok_;
      in.map.stamp_s = map_stamp_s_;
      // 尺寸自洽：`data.size` 必须等于 `width*height`，否则逐格读取会越界。
      const size_t expect = static_cast<size_t>(in.map.width) *
        static_cast<size_t>(in.map.height);
      if (in.map.data == nullptr || map_.data.size() != expect ||
        in.map.width <= 0 || in.map.height <= 0)
      {
        in.map.data = nullptr;
      }
      if (in.map.data && in.map.frame_ok && in.has_body && in.body.valid && in.body.finite) {
        const auto & params = policy_.params();
        const agc_ground::GroundMapFootprint body{
          in.body.x, in.body.y, in.body.yaw, params.footprint_half_length,
          params.footprint_half_width, odom_.header.stamp, odom_.header.frame_id};
        in.map.data = ground_map_view_.cells(
          map_, ground_snapshot_.get(), body, tick_stamp.nanoseconds());
      }
    }
    // `/agc/map/valid=false` 才是"知识不新鲜"的权威判据；没收到过就按 null 处理（缺省 true），
    // 因为地图自身的时间戳超时已由 t_map_timeout 兜住。
    in.map_valid_flag = have_map_valid_ && map_valid_;

    in.has_permit = have_permit_;
    if (have_permit_) {
      in.permit.state = static_cast<int>(task_state_);
      in.permit.stamp_s = permit_stamp_s_;
    }

    auto decision = policy_.step(in);
    applyLidar(in, decision);

    const double elapsed_ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - t0).count();
    decision.diag.budget_ms = elapsed_ms;
    // 超预算是一条**显式状态**：算慢了这个事实必须能进判定结论，否则只会表现为掉帧。
    // 但执行开关关闭时**不得**因此零速——否则"机器算得慢"会被记成"算法被安全层限制"，
    // 把算法性能评估污染成算力评估。诊断仍照记（budget_ms 与 state 都保留）。
    if (policy_.params().enforce && elapsed_ms > budget_ms_ &&
      agc_ground::isDrivingState(decision.state)) {
      decision.state = agc_ground::SafetyState::kBudgetExceeded;
      decision.out_v = 0.0;
      decision.out_w = 0.0;
      decision.reason = "budget " + std::to_string(elapsed_ms) + " ms > " +
        std::to_string(budget_ms_) + " ms";
    }

    publishCommand(decision);
    publishStatus(decision);
  }

  void publishCommand(const agc_ground::SafetyDecision & d)
  {
    geometry_msgs::msg::TwistStamped out;
    out.header.stamp = now();
    out.header.frame_id = expected_cmd_frame_;
    out.twist.linear.x = d.out_v;
    out.twist.angular.z = d.out_w;
    pub_->publish(out);
    // 状态变化时打一条（节流）：稳态不刷屏，但转变必须可见。
    if (d.state != last_logged_state_) {
      if (agc_ground::isDrivingState(d.state)) {
        RCLCPP_INFO(
          get_logger(), "安全层 %s → %s（%s）v=%.3f w=%.3f",
          agc_ground::toString(last_logged_state_), agc_ground::toString(d.state),
          d.reason.c_str(), d.out_v, d.out_w);
      } else {
        RCLCPP_WARN(
          get_logger(), "安全层 %s → %s（%s）零速",
          agc_ground::toString(last_logged_state_), agc_ground::toString(d.state),
          d.reason.c_str());
      }
      last_logged_state_ = d.state;
    }
  }

  void publishStatus(const agc_ground::SafetyDecision & d)
  {
    std_msgs::msg::String m;
    m.data = agc_ground::SafetyPolicy::toJson(d, policy_.params());
    m.data.pop_back();
    m.data += std::string(",\"lidar_stale\":") + (lidar_stale_ ? "true" : "false") +
      ",\"cam_degraded\":" + (cam_degraded_ ? "true" : "false") + "}";
    status_pub_->publish(m);
  }

  struct LidarPose {double stamp, x, y, yaw, z;};
  struct LidarFrame {double stamp; std::vector<std::array<double, 2>> points;};
  agc_ground::LidarSafetyParams lidar_params_;
  std::deque<LidarPose> lidar_poses_;
  std::deque<LidarFrame> lidar_frames_;
  std::deque<agc_msgs::msg::MapSourceStatus::ConstSharedPtr> sources_;
  rclcpp::Subscription<agc_msgs::msg::MapSourceStatus>::SharedPtr sub_source_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_lidar_;
  std::chrono::steady_clock::time_point last_lidar_rx_{};
  double last_lidar_stamp_{-1.0}, lidar_mount_z_{0.48}, lidar_max_age_{0.3}, lidar_memory_s_{2.0};
  double lidar_stale_cap_{0.8}, camera_stale_cap_{1.0}, lidar_sweep_margin_{0.10};
  bool lidar_stale_{true}, cam_degraded_{false}, goal_valid_{false};
  double goal_update_s_{-1.0};
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_goal_;

  std::string expected_cmd_frame_, expected_map_frame_;
  double rate_hz_{20.0}, budget_ms_{20.0};

  agc_ground::SafetyPolicy policy_;
  agc_ground::SafetyState last_logged_state_{agc_ground::SafetyState::kStartup};

  geometry_msgs::msg::TwistStamped cmd_;
  bool have_cmd_{false};
  std::chrono::steady_clock::time_point cmd_rx_mono_{};

  nav_msgs::msg::OccupancyGrid map_;
  GroundSnapshot::ConstSharedPtr ground_snapshot_;
  agc_ground::GroundMapSnapshotView ground_map_view_;
  bool have_map_{false}, map_frame_ok_{false};
  double map_stamp_s_{0.0};

  bool map_valid_{true}, have_map_valid_{false};

  nav_msgs::msg::Odometry odom_;
  bool have_odom_{false}, odom_finite_{true};
  double odom_stamp_s_{0.0};
  bool odom_valid_{true}, have_odom_valid_{false};

  uint8_t task_state_{0};
  bool have_permit_{false};
  double permit_stamp_s_{0.0};

  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr sub_cmd_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr sub_map_;
  rclcpp::Subscription<GroundSnapshot>::SharedPtr sub_ground_snapshot_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sub_map_valid_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sub_odom_valid_;
  rclcpp::Subscription<agc_msgs::msg::AgcTaskState>::SharedPtr sub_state_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<GroundSafetyFilter>());
  rclcpp::shutdown();
  return 0;
}
