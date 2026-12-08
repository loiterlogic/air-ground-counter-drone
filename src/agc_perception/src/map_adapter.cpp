// map_adapter —— 感知地图 ROS 2 薄收发壳：参数加载、话题适配与发布编排。
// 纯算法核（证据融合 / 实例跟踪 / 双源时效）已抽离至
// include/agc_perception/map_adapter_core.hpp（零 ROS 依赖，ADR-0035 / ADR-0064）。

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <rclcpp/create_timer.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>

#include "agc_control/qos_profiles.hpp"
#include "agc_control/sim_clock_guard.hpp"
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/create_timer_ros.hpp>
#include <tf2_ros/message_filter.hpp>
#include <tf2_ros/transform_listener.hpp>

#include <agc_msgs/msg/map_evidence_snapshot.hpp>
#include <agc_msgs/msg/map_source_status.hpp>
#include <agc_msgs/msg/obstacle_footprint_array.hpp>
#include <agc_msgs/msg/perception_cell_meta.hpp>

#include "agc_perception/map_adapter_core.hpp"

namespace agc_perception
{

class MapAdapter : public rclcpp::Node
{
  using Footprints = agc_msgs::msg::ObstacleFootprintArray;
  using Cloud = sensor_msgs::msg::PointCloud2;
  using Evidence = agc_msgs::msg::MapEvidenceSnapshot;

public:
  explicit MapAdapter(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node("map_adapter", rclcpp::NodeOptions(options).use_clock_thread(false)),
    qos_monitor_(get_logger())
  {
    agc_perception::MapAdapterConfig cfg;
    cfg.obstacle_sources = declare_parameter<std::vector<std::string>>(
      "obstacle_sources", cfg.obstacle_sources);
    cfg.camera_max_points = declare_parameter<int>("camera_max_points", cfg.camera_max_points);
    camera_frame_ = declare_parameter<std::string>("camera_frame", "drone/nadir_camera");
    body_frame_ = declare_parameter<std::string>("body_frame", "car/base_link");
    lidar_frame_ = declare_parameter<std::string>("lidar_frame", "agc_car/car/lidar_link/lidar3d");
    for (const auto & frame : {camera_frame_, body_frame_, lidar_frame_}) {
      if (frame.empty() || frame.front() == '/' || frame == "base_link") {
        throw std::invalid_argument("invalid map sensor frame: " + frame);
      }
    }
    cfg.world_frame = declare_parameter<std::string>("world_frame", cfg.world_frame);
    map_file_ = declare_parameter<std::string>("map_file", "");
    cfg.obstacle_source = declare_parameter<std::string>("obstacles_source", cfg.obstacle_source);
    cfg.obstacle_source = cfg.resolvedObstacleSourceTag();
    rate_hz_ = declare_parameter<double>("rate_hz", 10.0);
    const auto geometry_topic = declare_parameter<std::string>(
      "geometry_snapshot_topic", "/agc/perception/map_snapshot");
    evidence_topic_ = declare_parameter<std::string>("evidence_map_topic", "/agc/map/evidence");
    cell_meta_topic_ = declare_parameter<std::string>("cell_meta_topic", "/agc/map/cell_meta");
    always_publish_diagnostics_ = declare_parameter<bool>("always_publish_diagnostics", false);
    cfg.scenario_version = declare_parameter<std::string>("scenario_version", cfg.scenario_version);
    cfg.source_max_age_s = declare_parameter<double>("source_max_age_s", cfg.source_max_age_s);

    const auto latched = agc_control::stateLatchedQoS();
    geometry_pub_ = create_publisher<Evidence>(
      geometry_topic, latched, qos_monitor_.pubOptions(geometry_topic));
    evidence_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>(
      evidence_topic_, latched, qos_monitor_.pubOptions(evidence_topic_));
    cell_meta_pub_ = create_publisher<agc_msgs::msg::PerceptionCellMeta>(
      cell_meta_topic_, latched, qos_monitor_.pubOptions(cell_meta_topic_));

    cfg.perception_resolution = declare_parameter<double>(
      "perception_resolution", cfg.perception_resolution);
    cfg.instances_enabled = declare_parameter<bool>("instances_enabled", cfg.instances_enabled);
    cfg.instance_confirm_hits = declare_parameter<int>(
      "instance_confirm_hits", cfg.instance_confirm_hits);
    cfg.instance_expire_misses = declare_parameter<int>(
      "instance_expire_misses", cfg.instance_expire_misses);
    cfg.instance_associate_gate_m = declare_parameter<double>(
      "instance_associate_gate_m", cfg.instance_associate_gate_m);
    cfg.instance_track_points = declare_parameter<int>(
      "instance_track_points", cfg.instance_track_points);

    cfg.sigma_reject_ratio = declare_parameter<double>(
      "sigma_reject_ratio", cfg.sigma_reject_ratio);

    cfg.self_filter_enabled = declare_parameter<bool>(
      "self_filter_enabled", cfg.self_filter_enabled);
    self_filter_odom_topic_ = declare_parameter<std::string>(
      "self_filter_odom_topic", "/agc/ground/odom");
    cfg.self_filter_half_length_m = declare_parameter<double>(
      "self_filter_half_length_m", cfg.self_filter_half_length_m);
    cfg.self_filter_half_width_m = declare_parameter<double>(
      "self_filter_half_width_m", cfg.self_filter_half_width_m);
    cfg.self_filter_margin_m = declare_parameter<double>(
      "self_filter_margin_m", cfg.self_filter_margin_m);
    cfg.self_filter_odom_max_age_s = declare_parameter<double>(
      "self_filter_odom_max_age_s", cfg.self_filter_odom_max_age_s);

    loadMapGeometry(cfg);

    cfg.log_odds_p_hit = declare_parameter<double>("log_odds_p_hit", cfg.log_odds_p_hit);
    cfg.log_odds_p_miss = declare_parameter<double>("log_odds_p_miss", cfg.log_odds_p_miss);
    cfg.log_odds_occ_thr = declare_parameter<double>(
      "log_odds_occupied_threshold", cfg.log_odds_occ_thr);
    cfg.log_odds_p_decay = declare_parameter<double>("log_odds_p_decay", cfg.log_odds_p_decay);
    cfg.publish_deadband = declare_parameter<int>("publish_deadband", cfg.publish_deadband);
    cfg.decay_inside_footprint_only = declare_parameter<bool>(
      "decay_inside_footprint_only", cfg.decay_inside_footprint_only);
    cfg.stale_after_s = declare_parameter<double>("stale_after_s", cfg.stale_after_s);
    cfg.occupied_expire_s = declare_parameter<double>("occupied_expire_s", cfg.occupied_expire_s);
    cfg.unknown_floor_p = declare_parameter<double>("unknown_floor_p", cfg.unknown_floor_p);
    cfg.min_hit_area_m2 = declare_parameter<double>("min_hit_area_m2", cfg.min_hit_area_m2);
    cfg.max_hit_z_spread_m = declare_parameter<double>(
      "max_hit_z_spread_m", cfg.max_hit_z_spread_m);
    cfg.depth_mad_k = declare_parameter<double>("depth_mad_k", cfg.depth_mad_k);
    cfg.depth_consistency_floor_m = declare_parameter<double>(
      "depth_consistency_floor_m", cfg.depth_consistency_floor_m);
    cfg.min_hits_for_occupied = declare_parameter<int>(
      "min_hits_for_occupied", cfg.min_hits_for_occupied);
    cfg.occluder_min_confidence = declare_parameter<double>(
      "occluder_min_confidence", cfg.occluder_min_confidence);
    cfg.carve_enabled = declare_parameter<bool>("carve_enabled", cfg.carve_enabled);
    cfg.carve_max_range_m = declare_parameter<double>("carve_max_range_m", cfg.carve_max_range_m);

    cam_info_topic_ = declare_parameter<std::string>(
      "cam_info_topic", "/agc/air/nadir/camera_info");
    footprint_topic_ = declare_parameter<std::string>(
      "footprint_topic", "/agc/obstacle_footprints");
    lidar_topic_ = declare_parameter<std::string>("lidar_topic", "/agc/car_lidar/points");
    cfg.lidar_source_max_age_s = declare_parameter<double>(
      "lidar_source_max_age_s", cfg.lidar_source_max_age_s);
    cfg.lidar_free_hold_s = declare_parameter<double>("lidar_free_hold_s", cfg.lidar_free_hold_s);
    cfg.lidar_max_points = declare_parameter<int>("lidar_max_points", cfg.lidar_max_points);
    cfg.lidar_h_min_m = declare_parameter<double>("lidar_h_min_m", cfg.lidar_h_min_m);
    cfg.lidar_h_top_m = declare_parameter<double>("lidar_h_top_m", cfg.lidar_h_top_m);
    cfg.lidar_min_hits_for_occupied = declare_parameter<int>(
      "lidar_min_hits_for_occupied", cfg.lidar_min_hits_for_occupied);
    timing_topic_ = declare_parameter<std::string>(
      "timing_topic", "/agc/perception/map_timing");

    core_ = std::make_unique<agc_perception::MapAdapterCore>(cfg, map_file_.empty());

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_buffer_->setCreateTimerInterface(std::make_shared<tf2_ros::CreateTimerROS>(
      get_node_base_interface(), get_node_timers_interface()));
    rclcpp::SubscriptionOptions tf_options;
    tf_options.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
    // TF, /clock and sensor callbacks share the node's mutually exclusive callback group.
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(
      *tf_buffer_, this, false, tf2_ros::DynamicListenerQoS(),
      tf2_ros::StaticListenerQoS(), tf_options, tf_options);
    footprint_filter_ = std::make_unique<tf2_ros::MessageFilter<Footprints>>(
      *tf_buffer_, camera_frame_, 8, get_node_logging_interface(),
      get_node_clock_interface(), std::chrono::milliseconds(150));
    footprint_filter_->registerCallback(
      [this](Footprints::ConstSharedPtr msg) {onFootprints(*msg);});
    lidar_filter_ = std::make_unique<tf2_ros::MessageFilter<Cloud>>(
      *tf_buffer_, cfg.world_frame, 8, get_node_logging_interface(),
      get_node_clock_interface(), std::chrono::milliseconds(150));
    lidar_filter_->registerCallback([this](Cloud::ConstSharedPtr msg) {onLidar(*msg);});
    sub_reset_epoch_ = create_subscription<std_msgs::msg::Int32>(
      "/agc/scenario/reset_epoch", latched,
      [this](std_msgs::msg::Int32::ConstSharedPtr msg) {
        if (msg->data < 0 || (reset_epoch_ && msg->data <= *reset_epoch_)) {return;}
        reset_epoch_ = msg->data;
        resetTransforms();
      }, qos_monitor_.subOptions("/agc/scenario/reset_epoch"));
    clock_guard_.attach(get_clock(), get_logger());
    clock_guard_.onJump([this](const agc_control::ClockJumpEvent & event) {
      if (event.needsReset()) {resetTransforms();}
    });

    if (core_->config().self_filter_enabled) {
      sub_self_odom_ = create_subscription<nav_msgs::msg::Odometry>(
        self_filter_odom_topic_, agc_control::sensorStreamQoS(),
        [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {
          if (m->header.stamp.sec < 0 || m->header.stamp.nanosec >= 1000000000u) {
            core_->onSelfOdom(0.0, -1, 0.0, 0.0, 0.0, {}, false);
            return;
          }
          const rclcpp::Time t(m->header.stamp);
          if (t.nanoseconds() <= input_floor_ns_) {return;}
          const auto & q = m->pose.pose.orientation;
          core_->onSelfOdom(
            t.seconds(), t.nanoseconds(),
            m->pose.pose.position.x, m->pose.pose.position.y, m->pose.pose.position.z,
            {q.x, q.y, q.z, q.w},
            m->header.frame_id == core_->config().world_frame);
        },
        qos_monitor_.subOptions(self_filter_odom_topic_));
    }

    if (cfg.sourceEnabled(kOverheadSourceId)) {
      sub_cam_info_ = create_subscription<sensor_msgs::msg::CameraInfo>(
        cam_info_topic_, agc_control::sensorStreamQoS(),
        [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr m) {
          if (m->k.size() < 9) {return;}
          core_->onCameraInfo(
            {m->k[0], m->k[4], m->k[2], m->k[5]},
            static_cast<int>(m->width), static_cast<int>(m->height));
        },
        qos_monitor_.subOptions(cam_info_topic_));

      sub_footprints_ = create_subscription<Footprints>(
        footprint_topic_, agc_control::controlCmdQoS(),
        [this](Footprints::ConstSharedPtr msg) {
          const auto & config = core_->config();
          const size_t count = msg->points.size();
          if (msg->header.frame_id == config.world_frame && validTfStamp(msg->header.stamp) &&
            config.cameraFrameSizeOk(count, msg->self_occlusion_points.size()) &&
            msg->point_class.size() <= count && msg->point_instance_id.size() <= count &&
            msg->point_cov_xx.size() <= count && msg->point_cov_xy.size() <= count &&
            msg->point_cov_yy.size() <= count)
          {
            footprint_filter_->add(msg);
          }
        },
        qos_monitor_.subOptions(footprint_topic_));
    }
    if (cfg.sourceEnabled(kGroundNearfieldSourceId)) {
      sub_lidar_ = create_subscription<Cloud>(
        lidar_topic_, agc_control::sensorStreamQoS(),
        [this](Cloud::ConstSharedPtr msg) {
          if (msg->header.frame_id == lidar_frame_ &&
            validTfStamp(msg->header.stamp))
          {
            lidar_filter_->add(msg);
          }
        },
        qos_monitor_.subOptions(lidar_topic_));
    }
    timing_pub_ = create_publisher<std_msgs::msg::String>(
      timing_topic_, agc_control::sensorStreamQoS(), qos_monitor_.pubOptions(timing_topic_));

    RCLCPP_INFO(
      get_logger(),
      "map_adapter：感知地图模式，障碍唯一来源 /agc/obstacles（静态先验已停用，源时效 %.2fs）",
      core_->config().source_max_age_s);

    const auto stamp = now();
    const auto init_out = core_->tick(stamp.seconds(), stamp.nanoseconds(), false);
    publishTickOutput(stamp, init_out);

    const auto period = std::chrono::duration<double>(1.0 / std::max(rate_hz_, 1e-3));
    timer_ = rclcpp::create_timer(
      this, get_clock(), rclcpp::Duration(period), std::bind(&MapAdapter::onTimerTick, this));
    clock_guard_.trackTimer(timer_);
  }

private:
  static bool validTfStamp(const builtin_interfaces::msg::Time & stamp)
  {
    return stamp.sec >= 0 && stamp.nanosec < 1000000000u &&
           (stamp.sec != 0 || stamp.nanosec != 0);
  }

  void resetTransforms()
  {
    footprint_filter_->clear();
    lidar_filter_->clear();
    tf_buffer_->clear();
    core_->resetObservations();
    const auto stamp = now();
    input_floor_ns_ = stamp.nanoseconds();
    last_tick_s_ = -1.0;
    publishInvalidSnapshot(stamp);
  }

  agc_perception::CamPose lookupPose(
    const std::string & parent, const std::string & child, const rclcpp::Time & stamp) const
  {
    const auto transform = tf_buffer_->lookupTransform(parent, child, stamp).transform;
    const auto & t = transform.translation;
    const auto & q = transform.rotation;
    return {{t.x, t.y, t.z}, {q.x, q.y, q.z, q.w}};
  }

  void loadMapGeometry(agc_perception::MapAdapterConfig & cfg)
  {
    if (map_file_.empty()) {RCLCPP_ERROR(get_logger(), "map_file 未设置"); return;}
    YAML::Node r;
    try {
      r = YAML::LoadFile(map_file_);
    } catch (const std::exception & e) {
      RCLCPP_ERROR(get_logger(), "读取 %s 失败: %s", map_file_.c_str(), e.what());
      return;
    }
    if (r["resolution"]) {cfg.resolution = r["resolution"].as<double>();}
    if (r["size_x"]) {cfg.size_x = r["size_x"].as<double>();}
    if (r["size_y"]) {cfg.size_y = r["size_y"].as<double>();}
    if (r["origin_x"]) {cfg.origin_x = r["origin_x"].as<double>();}
    if (r["origin_y"]) {cfg.origin_y = r["origin_y"].as<double>();}
  }

  void onFootprints(const Footprints & msg)
  {
    agc_perception::FootprintFrameInput frame;
    const rclcpp::Time frame_stamp(msg.header.stamp);
    frame.stamp_s = frame_stamp.seconds();
    frame.stamp_ns = frame_stamp.nanoseconds();
    if (frame.stamp_ns <= input_floor_ns_) {return;}
    const double arrival = now().seconds();
    if (!agc_control::isFreshAge(arrival - frame.stamp_s, core_->config().source_max_age_s)) {
      return;
    }
    try {
      const auto camera = lookupPose(msg.header.frame_id, camera_frame_, frame_stamp);
      frame.camera_pose = agc_perception::nadirProjectionPose(camera.body_pos, camera.body_q);
    } catch (const tf2::TransformException &) {
      return;
    }
    if (core_->config().self_filter_enabled) {
      try {
        frame.car_pose = lookupPose(msg.header.frame_id, body_frame_, frame_stamp);
      } catch (const tf2::TransformException &) {
        // The camera is also used in the air-only scene; there is no car TF there.
      }
    }
    frame.is_depth = (msg.source == "nadir_depth");
    frame.observer_origin = {msg.observer_origin.x, msg.observer_origin.y, msg.observer_origin.z};
    frame.points.reserve(msg.points.size());
    for (const auto & p : msg.points) {frame.points.push_back({p.x, p.y, p.z});}
    frame.point_class = msg.point_class;
    frame.point_instance_id = msg.point_instance_id;
    frame.point_cov_xx = msg.point_cov_xx;
    frame.point_cov_xy = msg.point_cov_xy;
    frame.point_cov_yy = msg.point_cov_yy;
    frame.self_occlusion_points.reserve(msg.self_occlusion_points.size());
    for (const auto & p : msg.self_occlusion_points) {
      frame.self_occlusion_points.push_back({p.x, p.y, p.z});
    }
    if (core_->onFootprints(frame, arrival)) {
      publishRefreshedGroundSnapshot();
    }
  }

  void onLidar(const Cloud & msg)
  {
    if (msg.is_bigendian || msg.width == 0 || msg.height == 0 ||
      static_cast<uint64_t>(msg.width) * msg.height >
        static_cast<uint64_t>(core_->config().lidar_max_points) ||
      msg.point_step < 3 * sizeof(float) || msg.point_step > 128 ||
      static_cast<uint64_t>(msg.point_step) * msg.width > msg.row_step ||
      static_cast<uint64_t>(msg.row_step) * msg.height != msg.data.size())
    {
      return;
    }
    std::array<uint32_t, 3> offsets{};
    const std::array<std::string, 3> names{"x", "y", "z"};
    for (size_t i = 0; i < names.size(); ++i) {
      const auto field = std::find_if(msg.fields.begin(), msg.fields.end(),
        [&](const auto & f) {return f.name == names[i];});
      if (field == msg.fields.end() || field->count != 1 ||
        field->datatype != sensor_msgs::msg::PointField::FLOAT32 ||
        field->offset > msg.point_step - sizeof(float) || field->offset % sizeof(float) != 0)
      {
        return;
      }
      offsets[i] = field->offset;
    }
    if (offsets[0] == offsets[1] || offsets[0] == offsets[2] || offsets[1] == offsets[2]) {
      return;
    }

    agc_perception::LidarScanInput scan;
    const rclcpp::Time stamp(msg.header.stamp);
    if (stamp.nanoseconds() <= input_floor_ns_) {return;}
    const double arrival = now().seconds();
    const auto & config = core_->config();
    scan.stamp_s = stamp.seconds();
    if (!agc_control::isFreshAge(arrival - scan.stamp_s, config.lidar_source_max_age_s)) {return;}
    try {
      scan.world_from_lidar = lookupPose(config.world_frame, msg.header.frame_id, stamp);
      scan.body_from_lidar = lookupPose(body_frame_, msg.header.frame_id, stamp);
      scan.base_world_z = lookupPose(config.world_frame, body_frame_, stamp).body_pos.z;
    } catch (const tf2::TransformException &) {
      return;
    }
    scan.points.reserve(static_cast<size_t>(msg.width) * msg.height);
    for (uint32_t row = 0; row < msg.height; ++row) {
      for (uint32_t col = 0; col < msg.width; ++col) {
        const auto * bytes = msg.data.data() + static_cast<size_t>(row) * msg.row_step +
          static_cast<size_t>(col) * msg.point_step;
        std::array<float, 3> xyz{};
        for (size_t i = 0; i < xyz.size(); ++i) {
          std::memcpy(&xyz[i], bytes + offsets[i], sizeof(float));
        }
        scan.points.push_back({xyz[0], xyz[1], xyz[2]});
      }
    }
    const bool refreshed = core_->onLidar(scan, arrival);
    // 10 Hz 激光与 10 Hz 周期定时器若反相锁定，每帧新激光都会在缓存里白等 ~96 ms 才随地图发布，
    // 让下游安全层的 evidence_age 凭空翻倍（0.10 s → 0.20 s）。新激光落库后立即触发一次 tick 发布，
    // 周期定时器则作为无激光/退化时的心跳兜底，保持发布频率不变且消除反相时延。
    const double min_lidar_tick_gap_s = 0.45 / std::max(rate_hz_, 1e-3);
    if (last_tick_s_ < 0.0 || arrival < last_tick_s_ ||
      (arrival - last_tick_s_) >= min_lidar_tick_gap_s)
    {
      tick();
    } else if (refreshed) {
      publishRefreshedGroundSnapshot();
    }
  }

  void syncGroundSnapshotFromCore()
  {
    const auto & gs = core_->groundSnapshot();
    auto & self = snapshot_.self_occlusion;
    self.odom_stamp = rclcpp::Time(gs.odom_stamp_ns, RCL_ROS_TIME);
    self.observation_stamp = rclcpp::Time(gs.observation_stamp_ns, RCL_ROS_TIME);
    self.half_length_m = gs.half_length_m;
    self.half_width_m = gs.half_width_m;
    self.margin_m = gs.margin_m;
    self.fine_factor = gs.fine_factor;
    self.coarse_indices = gs.coarse_indices;
    self.self_masks = gs.self_masks;
    snapshot_.external_candidates = gs.external_candidates;
  }

  void publishRefreshedGroundSnapshot(bool self_refresh = true)
  {
    if (snapshot_.geometry.data.empty()) {return;}
    snapshot_.self_occlusion_refresh = self_refresh;
    syncGroundSnapshotFromCore();
    geometry_pub_->publish(std::make_unique<Evidence>(snapshot_));
  }

  void publishInvalidSnapshot(const rclcpp::Time & stamp)
  {
    snapshot_ = Evidence{};
    snapshot_.schema_version = Evidence::VERSION;
    snapshot_.epoch_id = reset_epoch_.value_or(-1);
    snapshot_.geometry.header.stamp = stamp;
    snapshot_.geometry.header.frame_id = core_->config().world_frame;
    snapshot_.sources.header = snapshot_.geometry.header;
    geometry_pub_->publish(snapshot_);
  }

  void publishTickOutput(const rclcpp::Time & stamp, const agc_perception::MapTickOutput & out)
  {
    if (!out.error_message.empty()) {
      RCLCPP_ERROR(get_logger(), "%s", out.error_message.c_str());
    }
    if (!out.grid_valid) {
      publishInvalidSnapshot(stamp);
      return;
    }

    if (out.changed) {
      const auto & g = core_->planningGrid();
      const auto & d = out.diag;
      RCLCPP_INFO(
        get_logger(),
        "map 重建：%dx%d @ %.3f m, occupied=%ld, seq=%llu, hash=%s（source=%s）"
        " | 诊断 unique_hit=%ld points=%ld dup=%ld carve=%ld carve/unique_hit=%.2f"
        " up=%ld down=%ld evidence=%zu"
        " rays[hit=%ld edge=%ld shadow_skip=%ld] cam_h=%.2f fp=%.1fx%.1f"
        " | 可信半径=%.1fm"
        " | 拒点=%ld 弱支持格=%ld 跳过hit帧=%ld 画幅异常帧=%ld 证据帧=%ld"
        " | 自车越界点=%ld 协方差帧=%ld σ拒格=%ld"
        " | 来源 lo=%ld(up=%ld down=%ld) inst=%ld(up=%ld down=%ld) 实例 跟踪=%ld 确认=%ld"
        " | 形态 add[blk=%zu span=%dx%d] rm[blk=%zu span=%dx%d]",
        g.width, g.height, g.resolution, g.occupied,
        static_cast<unsigned long long>(core_->updateSeq()), g.hash.c_str(),
        core_->config().obstacle_source.c_str(),
        d.footprint_hits, d.footprint_points, d.footprint_dups, d.carve_cells, d.carve_ratio,
        d.d_up, d.d_down, d.evidence_count,
        d.last_rays_hit, d.last_rays_edge, d.last_shadow_skipped, d.last_cam_h,
        d.last_fp_half_x, d.last_fp_half_y,
        d.last_trusted_r, d.hit_rejected, d.hit_weak_cells, d.hit_skipped_frames,
        d.implausible_fp_frames, d.evidence_frames,
        d.self_rejected, d.frames_with_cov, d.sigma_rejected_cells,
        d.occ_logodds, d.lo_up, d.lo_down, d.inst_added, d.inst_up, d.inst_down,
        d.instance_tracked, d.instance_confirmed,
        d.diag_add_blocks, d.diag_add_span_i, d.diag_add_span_j,
        d.diag_rm_blocks, d.diag_rm_span_i, d.diag_rm_span_j);
    }

    snapshot_.schema_version = Evidence::VERSION;
    snapshot_.epoch_id = reset_epoch_.value_or(-1);
    snapshot_.valid = out.valid;
    snapshot_.camera_max_age_s = core_->config().source_max_age_s;
    snapshot_.lidar_max_age_s = core_->config().lidar_source_max_age_s;
    snapshot_.obstacle_source = core_->config().obstacle_source;
    snapshot_.scenario_version = core_->config().scenario_version;

    auto & msg = snapshot_.geometry;
    const auto & grid = core_->planningGrid();
    msg.header.stamp = stamp;
    msg.header.frame_id = core_->config().world_frame;
    msg.info.resolution = grid.resolution;
    snapshot_.resolution_m = grid.resolution;
    msg.info.width = static_cast<uint32_t>(grid.width);
    msg.info.height = static_cast<uint32_t>(grid.height);
    msg.info.origin.position.x = grid.origin_x;
    msg.info.origin.position.y = grid.origin_y;
    msg.info.origin.position.z = 0.0;
    msg.info.origin.orientation.w = 1.0;
    msg.data = grid.data;
    auto & src = snapshot_.sources;
    src.header = msg.header;
    src.cam_valid = out.source_status.cam_valid;
    src.lidar_valid = out.source_status.lidar_valid;
    src.cam_age_s = out.source_status.cam_age_s;
    src.lidar_age_s = out.source_status.lidar_age_s;
    src.mode = out.source_status.mode;
    publishRefreshedGroundSnapshot(false);

    if (out.has_evidence && (always_publish_diagnostics_ || evidenceObserved())) {
      const auto & geo = core_->perceptionGeo();
      auto ev = std::make_unique<nav_msgs::msg::OccupancyGrid>();
      ev->header.stamp = stamp;
      ev->header.frame_id = core_->config().world_frame;
      ev->info.resolution = geo.fine_resolution;
      ev->info.width = static_cast<uint32_t>(geo.fine_width);
      ev->info.height = static_cast<uint32_t>(geo.fine_height);
      ev->info.origin.position.x = geo.fine_origin_x;
      ev->info.origin.position.y = geo.fine_origin_y;
      ev->info.origin.position.z = 0.0;
      ev->info.origin.orientation.w = 1.0;
      ev->data = core_->evidenceData();
      evidence_pub_->publish(std::move(ev));
    }

    if (out.has_cell_meta && (always_publish_diagnostics_ || cellMetaObserved())) {
      const auto & cm = core_->cellMeta();
      auto meta = std::make_unique<agc_msgs::msg::PerceptionCellMeta>();
      meta->header.stamp = stamp;
      meta->header.frame_id = core_->config().world_frame;
      meta->width = static_cast<uint32_t>(cm.width);
      meta->height = static_cast<uint32_t>(cm.height);
      meta->resolution = static_cast<float>(cm.resolution);
      meta->origin_x = cm.origin_x;
      meta->origin_y = cm.origin_y;
      meta->occupancy_ratio = cm.occupancy_ratio;
      meta->confidence = cm.confidence;
      meta->last_seen_s = cm.last_seen_s;
      meta->source_instance_id = cm.source_instance_id;
      meta->fully_visible = cm.fully_visible;
      meta->evidence_sources = cm.evidence_sources;
      meta->visible_instance_id = cm.visible_instance_id;
      cell_meta_pub_->publish(std::move(meta));
    }
  }

  bool evidenceObserved() const
  {
    return evidence_pub_ &&
           (evidence_pub_->get_subscription_count() > 0 ||
            evidence_pub_->get_intra_process_subscription_count() > 0);
  }

  bool cellMetaObserved() const
  {
    return cell_meta_pub_ &&
           (cell_meta_pub_->get_subscription_count() > 0 ||
            cell_meta_pub_->get_intra_process_subscription_count() > 0);
  }

  void onTimerTick()
  {
    const double now_s = now().seconds();
    const double min_heartbeat_gap_s = 0.85 / std::max(rate_hz_, 1e-3);
    if (last_tick_s_ >= 0.0 && now_s >= last_tick_s_ &&
      (now_s - last_tick_s_) < min_heartbeat_gap_s)
    {
      return;
    }
    tick();
  }

  void tick()
  {
    const auto stamp = now();
    const double time_s = stamp.seconds();
    last_tick_s_ = time_s;
    // wall_clock_ok: rebuild and publication timing diagnostics only
    const auto started = std::chrono::steady_clock::now();
    const bool need_cell_meta = always_publish_diagnostics_ || cellMetaObserved();
    // SimClockGuard already cleared caches at the jump; do not erase post-jump inputs again.
    const auto out = core_->tick(time_s, stamp.nanoseconds(), false, need_cell_meta);
    // wall_clock_ok: rebuild and publication timing diagnostics only
    const auto rebuilt = std::chrono::steady_clock::now();
    publishTickOutput(stamp, out);
    const auto published = std::chrono::steady_clock::now();  // wall_clock_ok: diagnostics only
    const double rebuild_ms =
      std::chrono::duration<double, std::milli>(rebuilt - started).count();
    const double publish_ms =
      std::chrono::duration<double, std::milli>(published - rebuilt).count();
    RCLCPP_DEBUG(
      get_logger(),
      "map timing rebuild_ms=%.3f publish_ms=%.3f changed=%d",
      rebuild_ms, publish_ms, out.changed ? 1 : 0);
    if (timing_pub_ &&
      (timing_pub_->get_subscription_count() > 0 ||
      timing_pub_->get_intra_process_subscription_count() > 0))
    {
      char buf[256];
      std::snprintf(
        buf, sizeof(buf),
        "{\"rebuild_ms\":%.3f,\"publish_ms\":%.3f,\"total_ms\":%.3f,"
        "\"changed\":%d}",
        rebuild_ms, publish_ms, rebuild_ms + publish_ms,
        out.changed ? 1 : 0);
      std_msgs::msg::String timing_msg;
      timing_msg.data = buf;
      timing_pub_->publish(timing_msg);
    }
    if (out.changed) {++published_changes_;}
  }

  std::unique_ptr<agc_perception::MapAdapterCore> core_;
  std::string map_file_, evidence_topic_, cell_meta_topic_;
  std::string self_filter_odom_topic_, cam_info_topic_, footprint_topic_;
  std::string lidar_topic_, timing_topic_;
  std::string camera_frame_, body_frame_, lidar_frame_;
  double rate_hz_{10.0};
  double last_tick_s_{-1.0};
  bool always_publish_diagnostics_{false};
  long published_changes_{0};
  Evidence snapshot_;
  rclcpp::Publisher<Evidence>::SharedPtr geometry_pub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr evidence_pub_;
  rclcpp::Publisher<agc_msgs::msg::PerceptionCellMeta>::SharedPtr cell_meta_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr timing_pub_;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  std::unique_ptr<tf2_ros::MessageFilter<Footprints>> footprint_filter_;
  std::unique_ptr<tf2_ros::MessageFilter<Cloud>> lidar_filter_;
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr sub_reset_epoch_;
  std::optional<int32_t> reset_epoch_;
  int64_t input_floor_ns_{-1};
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_self_odom_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr sub_cam_info_;
  rclcpp::Subscription<agc_msgs::msg::ObstacleFootprintArray>::SharedPtr sub_footprints_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_lidar_;
  rclcpp::TimerBase::SharedPtr timer_;
  agc_control::QosEventMonitor qos_monitor_;
  agc_control::SimClockGuard clock_guard_;
};

}  // namespace agc_perception

RCLCPP_COMPONENTS_REGISTER_NODE(agc_perception::MapAdapter)
