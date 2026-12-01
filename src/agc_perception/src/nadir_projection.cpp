// 正下视深度几何（ADR-0064）。

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdint>
#include <deque>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>
#include <unordered_map>

#include <sensor_msgs/image_encodings.hpp>

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include <cv_bridge/cv_bridge.hpp>
#include <agc_perception/nadir_geometry.hpp>
#include <agc_perception/nadir_projection_core.hpp>
#include <agc_perception/nadir_track_filter.hpp>
#include <agc_perception/point_uncertainty.hpp>
#include <agc_perception/depth_ground.hpp>
#include <agc_perception/nadir_self_occlusion.hpp>
#include <agc_perception/footprint_geometry.hpp>
#include <agc_msgs/msg/target_track_array.hpp>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <tf2/LinearMath/Quaternion.hpp>
#include <yaml-cpp/yaml.h>

#include "agc_control/qos_profiles.hpp"
#include "agc_control/sim_clock_guard.hpp"
#include <geometry_msgs/msg/quaternion.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/string.hpp>
#include <agc_msgs/msg/obstacle_track.hpp>
#include <agc_msgs/msg/obstacle_track_array.hpp>
#include <agc_msgs/msg/obstacle_footprint_array.hpp>

namespace
{

using agc_perception::aggregateObbs;
using agc_perception::CamIntrinsics;
using agc_perception::CamPose;
using agc_perception::Obb;
using agc_perception::pixelDepthToWorld;
using agc_perception::TrackState;
using agc_perception::ShapeWindow;
using agc_perception::Quat;
using agc_perception::Vec3;


// 从 sensor_msgs/CameraInfo 的 k 矩阵直接取 fx/fy/cx/cy。
// 不经过 PinholeCameraModel：分割图是已渲染、无畸变图像，只需原始针孔内参；
// 且 gz 的 camera_info 是一次性/latched 发布，避免依赖桥转换的完整性。
// k 布局：[fx,0,cx, 0,fy,cy, 0,0,1]；k[0]/k[4]/k[8] 须为正且有限。
bool intrinsicsFrom(const sensor_msgs::msg::CameraInfo & ci, CamIntrinsics & out)
{
  if (ci.k.size() < 9) {return false;}
  const double fx = ci.k[0], fy = ci.k[4], cx = ci.k[2], cy = ci.k[5];
  if (!(std::isfinite(fx) && std::isfinite(fy) && std::isfinite(cx) && std::isfinite(cy))
    || fx <= 0.0 || fy <= 0.0 || ci.k[8] <= 0.0)
  {
    return false;
  }
  out = {fx, fy, cx, cy};
  return true;
}

CamPose poseFrom(const nav_msgs::msg::Odometry & odom)
{
  CamPose p;
  p.body_pos = {odom.pose.pose.position.x, odom.pose.pose.position.y,
    odom.pose.pose.position.z};
  const auto & q = odom.pose.pose.orientation;
  p.body_q = {q.x, q.y, q.z, q.w};
  return p;
}

double stampSeconds(const builtin_interfaces::msg::Time & t)
{
  return static_cast<double>(t.sec) + 1e-9 * static_cast<double>(t.nanosec);
}

}  // namespace

namespace agc_perception
{

class NadirProjection : public rclcpp::Node
{
public:
  explicit NadirProjection(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : rclcpp::Node("nadir_projection", rclcpp::NodeOptions(options).use_clock_thread(false)),
    qos_monitor_(get_logger())
  {
    depth_topic_ = declare_parameter<std::string>("depth_topic", "/agc/air/nadir/depth");
    const auto sim_share = ament_index_cpp::get_package_share_directory("agc_sim");
    const auto mounts = YAML::LoadFile(sim_share + "/config/sensor_extrinsics.yaml");
    const auto mount = mounts["drone_nadir"]["pose"].as<std::vector<double>>();
    if (mount.size() != 6 ||
      !std::all_of(mount.begin(), mount.end(), [](double value) {return std::isfinite(value);}))
    {
      throw std::invalid_argument("invalid nadir camera extrinsics");
    }
    camera_mount_.body_pos = {mount[0], mount[1], mount[2]};
    tf2::Quaternion rotation;
    rotation.setRPY(mount[3], mount[4], mount[5]);
    camera_mount_.body_q = {rotation.x(), rotation.y(), rotation.z(), rotation.w()};
    info_topic_ = declare_parameter<std::string>("camera_info_topic", "/agc/air/nadir/camera_info");
    odom_tol_s_ = declare_parameter<double>("odom_pair_tolerance_s", 0.15);
    odom_buffer_n_ = declare_parameter<int>("odom_buffer_n", 120);
    require_ground_pose_ = declare_parameter<bool>("require_ground_pose", false);
    h_min_ = declare_parameter<double>("h_min_m", 0.15);
    noise_base_ = declare_parameter<double>("depth_noise_base_m", 0.01);
    noise_ratio_ = declare_parameter<double>("depth_noise_ratio", 0.005);
    noise_seed_ = declare_parameter<int>("depth_noise_seed", 0);
    target_occlusion_floor_m_ = declare_parameter<double>("target_occlusion_floor_m", 0.0);
    const auto legacy = declare_parameter<std::vector<double>>(
      "car_body_box", {0.5037, 0.28545, -0.034, 0.246});
    auto boxes = declare_parameter<std::vector<double>>("car_visual_boxes", std::vector<double>{});
    if (boxes.empty() && legacy.size() == 4) {
      boxes = {-legacy[0], -legacy[1], legacy[2], legacy[0], legacy[1], legacy[3]};
    }
    if (!(h_min_ > 0.0 && h_min_ < 0.30 && noise_base_ >= 0.0 && noise_base_ <= 0.1 &&
      noise_ratio_ >= 0.0 && noise_ratio_ <= 0.02 && !boxes.empty() && boxes.size() % 6 == 0 &&
      std::all_of(boxes.begin(), boxes.end(), [](double v) {return std::isfinite(v); })))
    {
      throw std::invalid_argument("invalid depth geometry parameters");
    }
    car_visual_bounds_ = {{boxes[0], boxes[1], boxes[2]}, {boxes[3], boxes[4], boxes[5]}};
    for (size_t i = 0; i < boxes.size(); i += 6) {
      const Vec3 lo{boxes[i], boxes[i + 1], boxes[i + 2]};
      const Vec3 hi{boxes[i + 3], boxes[i + 4], boxes[i + 5]};
      if (!(lo.x < hi.x && lo.y < hi.y && lo.z < hi.z)) {
        throw std::invalid_argument("invalid car visual box");
      }
      car_visual_boxes_.push_back({lo, hi});
      auto & bounds = car_visual_bounds_;
      bounds.min = {std::min(bounds.min.x, lo.x), std::min(bounds.min.y, lo.y),
        std::min(bounds.min.z, lo.z)};
      bounds.max = {std::max(bounds.max.x, hi.x), std::max(bounds.max.y, hi.y),
        std::max(bounds.max.z, hi.z)};
    }
    const auto & lo = car_visual_bounds_.min;
    const auto & hi = car_visual_bounds_.max;
    car_visual_radius_ = std::hypot(std::max(std::abs(lo.x), std::abs(hi.x)),
      std::max(std::abs(lo.y), std::abs(hi.y)), std::max(std::abs(lo.z), std::abs(hi.z)));
    // 四元数范数容差：偏离单位四元数超过此值即判 odom 非法、丢帧。
    quat_norm_tol_ = declare_parameter<double>("quat_norm_tolerance", 0.01);
    // 深度空间一致性门限（m）：0 = 关闭。与相邻像素轴向深度差超过它即判边缘。
    depth_edge_m_ = declare_parameter<double>("depth_edge_m", 0.5);
    // 碎片合并：被深度噪声/遮挡/画幅边缘切碎的大障碍，
    // 每块单独可能低于面积门限。空间邻近 + 高度一致的碎片并入达标母体后再判门限。
    // gap=0 即关闭（与改造前逐字节等价，用于对照）。
    fragment_merge_gap_m_ = declare_parameter<double>("fragment_merge_gap_m", 1.5);
    fragment_merge_dz_m_ = declare_parameter<double>("fragment_merge_dz_m", 1.0);
    // 足迹点流按证据格紧凑化（<=0 关闭，退回原始逐像素发布）。
    footprint_cell_size_m_ = declare_parameter<double>("footprint_cell_size_m", 0.25);
    max_ground_points_per_cell_ = declare_parameter<int>("max_ground_points_per_cell", 2);
    obstacle_min_hit_area_m2_ = declare_parameter<double>("obstacle_min_hit_area_m2", 0.012);
    if (!std::isfinite(footprint_cell_size_m_) || footprint_cell_size_m_ < 0.0 ||
      footprint_cell_size_m_ > 1.0 || max_ground_points_per_cell_ < 1 ||
      !std::isfinite(obstacle_min_hit_area_m2_) || obstacle_min_hit_area_m2_ < 0.0)
    {
      throw std::invalid_argument("invalid footprint compaction parameters");
    }
    odom_topic_ = declare_parameter<std::string>("odom_topic", "/agc/air/odom");
    out_topic_ = declare_parameter<std::string>("obstacles_topic", "/agc/obstacles");
    // 足迹点话题：与 OBB 话题**并行**发布。
    // 为什么并行而不是替换：OBB 仍被 viz 与跨帧关联使用，直接替换会让两批改动耦合；
    // 等框层删掉之后，OBB 话题再一并退役（届时本话题成为唯一障碍输出）。
    footprint_topic_ = declare_parameter<std::string>(
      "footprint_topic", "/agc/obstacle_footprints");
    timing_topic_ = declare_parameter<std::string>(
      "timing_topic", "/agc/perception/nadir_timing");
    frame_budget_ms_ = declare_parameter<double>("frame_budget_ms", 100.0);
    world_frame_ = declare_parameter<std::string>("world_frame", "agc_world");
    // 连通域最小尺寸（用户裁定 ：像素 → **物理量**）。
    // **判据**：横截面小于 `min_obstacle_side_m` 的碎片不进地图。
    // 为什么改成物理量：固定像素数会让判据**随飞行高度漂移** —— 飞低了 GSD 变小，
    // 同样的像素门限对应更小的物理尺寸 ⇒ 突然多出一堆 0.05 m 的碎片；
    // 飞高了则反之，细杆被静默吞掉。自主定高一旦上线，固定像素门限就不可解释。
    // 换算：`min_area_px = (min_obstacle_side_m / GSD)²`，GSD 由当前相机高度与焦距实时算。
    // 缺省 0.24 m 沿用改造前的口径（640×480@100°、H=14.24 m 时恰为 20 px）。
    // **代价（已如实登记）**：横截面 < 0.24 m 的细杆（灯杆 0.12、门柱 0.18、消防栓 0.16）
    // 不进 /agc/map；它们由**车的激光**在 20 m 内局部感知（分工，非丢失）。
    min_obstacle_side_m_ = declare_parameter<double>("min_obstacle_side_m", 0.24);
    // 关联门：新观测与上一帧 track 的质心距离 ≤ 此值才认为是同一目标。
    // 取 2.5 m（由 1.5 提高，用户裁定）：连通域在帧间会**分裂/合并**
    // （每帧障碍数在 6/7/8 之间变），碎片与母体的质心差可达 2 m 量级；
    // 门太小会让碎片被判成新目标、每帧新增/消失 1.2 个 id，画面上就是持续跳变。
    gate_m_ = declare_parameter<double>("assoc_gate_m", 2.5);
    // 尺寸平滑系数（0<alpha≤1）；0.35 能把 3.14 m 的 sx 跨度压到 ~1 m 量级。
    // **稳健形状估计**（丙）：窗口长度与 MAD 离群倍数。
    // window_n=10 帧（30 Hz 下 0.33 s）：足够让中位数稳定，又不至于跟不上真实渐变。
    // mad_k=3.0：|x−中位| > 3·MAD 判离群。选 3 而非 2，避免把正常渐变误杀。
    window_n_ = declare_parameter<int>("shape_window_n", 10);
    mad_k_ = declare_parameter<double>("shape_mad_k", 3.0);
    // 连续丢失多少帧后彻底丢弃该 track（30 Hz 下 15 帧 ≈ 0.5 s）。
    max_misses_ = declare_parameter<int>("max_misses", 15);

    pub_ = create_publisher<agc_msgs::msg::ObstacleTrackArray>(
      out_topic_, agc_control::stateLatchedQoS(), qos_monitor_.pubOptions(out_topic_));
    // 足迹点（用户裁定）：**规划真正需要的是"哪些格被占据"**，
    // 不是"连通域的旋转外接矩形"。OBB 对 L 形/多栋/斜置实体必然包大
    // （框面积/真实足迹 1.65×），且框边界随"连通域恰好切在哪"跳变。
    // 直接发点，地面侧按格累积（log_odds + carving），表示误差归零。
    // 这是**新增**的第 10 个消息，不改动契约里 9 个既有消息的字段与顺序。
    // 足迹点为 10 Hz 高频流，采用 Reliable+Volatile（controlCmdQoS），在同容器
    // intra-process 下无外部订阅者时可完全跳过 DDS 序列化实现指针级零拷贝。
    footprint_pub_ = create_publisher<agc_msgs::msg::ObstacleFootprintArray>(
      footprint_topic_, agc_control::controlCmdQoS(),
      qos_monitor_.pubOptions(footprint_topic_));
    timing_pub_ = create_publisher<std_msgs::msg::String>(
      timing_topic_, agc_control::sensorStreamQoS(), qos_monitor_.pubOptions(timing_topic_));

    // /clock, epoch reset and projection share the default group; the short
    // pose/calibration callbacks may still run concurrently with projection.
    input_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    rclcpp::SubscriptionOptions input_options;
    input_options.callback_group = input_group_;
    sub_depth_ = create_subscription<sensor_msgs::msg::Image>(
      depth_topic_, agc_control::sensorStreamQoS(),
      [this](sensor_msgs::msg::Image::ConstSharedPtr m) {onDepth(m);},
      qos_monitor_.subOptions(depth_topic_));
    sub_ground_ = create_subscription<nav_msgs::msg::Odometry>(
      "/agc/ground/odom", agc_control::sensorStreamQoS(),
      [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {
        appendPose(*m, ground_buf_);
      },
      qos_monitor_.subOptions("/agc/ground/odom", input_options));
    sub_targets_ = create_subscription<agc_msgs::msg::TargetTrackArray>(
      "/agc/targets", agc_control::controlCmdQoS(),
      [this](agc_msgs::msg::TargetTrackArray::ConstSharedPtr m) {
        const std::lock_guard<std::mutex> lock(input_mutex_);
        if (currentEpisodeStamp(m->header.stamp)) {targets_ = std::move(m);}
      },
      qos_monitor_.subOptions("/agc/targets", input_options));
    // camera_info 由 ros_gz_bridge 以 SENSOR_DATA（best-effort）发布；订阅必须同为
    // SensorStreamQoS（best-effort），否则 RELIABILITY_QOS_POLICY 不兼容、一条都收不到（实链取证）。
    // 内参直接解析 k 矩阵（instrinsicsFrom），不依赖 fromCameraInfo 的桥转换完整性。
    sub_info_ = create_subscription<sensor_msgs::msg::CameraInfo>(
      info_topic_, agc_control::sensorStreamQoS(),
      [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr m) {
        CamIntrinsics k;
        if (!intrinsicsFrom(*m, k)) {
          RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 5000,
            "camera_info 的 k 矩阵无效（fx/fy/cx/cy 非有限或非正），投影暂停");
          const std::lock_guard<std::mutex> lock(input_mutex_);
          have_intrinsics_ = false;
          return;
        }
        const std::lock_guard<std::mutex> lock(input_mutex_);
        intrinsics_ = k;
        // **内参必须带图像尺寸**：画幅与 GSD 都依赖 width/height，
        // 只存 fx/fy 会让"内参与图像是否同一分辨率"无从校验。
        info_w_ = static_cast<int>(m->width);
        info_h_ = static_cast<int>(m->height);
        have_intrinsics_ = true;
      },
      qos_monitor_.subOptions(info_topic_, input_options));
    sub_odom_ = create_subscription<nav_msgs::msg::Odometry>(
      odom_topic_, agc_control::sensorStreamQoS(),
      [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {
        appendPose(*m, odom_buf_);
      },
      qos_monitor_.subOptions(odom_topic_, input_options));
    constexpr auto epoch_topic = "/agc/scenario/reset_epoch";
    reset_epoch_sub_ = create_subscription<std_msgs::msg::Int32>(
      epoch_topic, agc_control::stateLatchedQoS(),
      [this](std_msgs::msg::Int32::ConstSharedPtr msg) {
        if (msg->data < 0 || msg->data <= epoch_id_) {return;}
        epoch_id_ = msg->data;
        resetEpisode();
      }, qos_monitor_.subOptions(epoch_topic));
    clock_guard_.attach(get_clock(), get_logger());
    clock_guard_.onJump([this](const agc_control::ClockJumpEvent & event) {
      if (event.needsReset()) {resetEpisode();}
    });
  }

private:
  void resetEpisode()
  {
    const auto stamp = now();
    {
      const std::lock_guard<std::mutex> lock(input_mutex_);
      input_floor_ns_ = stamp.nanoseconds();
      odom_buf_.clear();
      ground_buf_.clear();
      targets_.reset();
    }
    track_filter_.reset();
    depth_frame_sequence_.reset();
    car_hold_ = {};
    last_frame_t_ = stamp;
    frame_count_ = 0;
    frame_wall_ms_window_.clear();
    auto empty = std::make_unique<agc_msgs::msg::ObstacleTrackArray>();
    empty->header.stamp = stamp;
    empty->header.frame_id = world_frame_;
    pub_->publish(std::move(empty));
  }

  // Call with input_mutex_ held or in the default-group depth callback.
  bool currentEpisodeStamp(const builtin_interfaces::msg::Time & stamp) const
  {
    if (stamp.sec < 0 || stamp.nanosec >= 1'000'000'000u) {return false;}
    if (input_floor_ns_ < 0) {return true;}
    const rclcpp::Time time(stamp);
    return time.nanoseconds() > input_floor_ns_ && time.nanoseconds() <= now().nanoseconds();
  }

  void appendPose(const nav_msgs::msg::Odometry & msg,
    std::deque<agc_perception::PoseSample> & buffer)
  {
    if (msg.header.frame_id != world_frame_ || msg.header.stamp.sec < 0 ||
      msg.header.stamp.nanosec >= 1000000000u) {return;}
    auto pose = poseFrom(msg);
    const auto & p = pose.body_pos;
    if (!agc_perception::quatUnit(pose.body_q, quat_norm_tol_) ||
      !std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {return;}
    pose.body_q = agc_perception::normalizeQuat(pose.body_q);
    const double stamp = stampSeconds(msg.header.stamp);
    const std::lock_guard<std::mutex> lock(input_mutex_);
    if (!currentEpisodeStamp(msg.header.stamp)) {return;}
    if (!buffer.empty() && buffer.back().stamp_s > stamp) {return;}
    buffer.push_back({stamp, pose});
    if (buffer.size() > static_cast<size_t>(std::max(2, odom_buffer_n_))) {buffer.pop_front();}
  }

  void onDepth(const sensor_msgs::msg::Image::ConstSharedPtr & msg)
  {
    // wall_clock_ok: depth projection timing diagnostics only
    const auto frame_t0 = std::chrono::steady_clock::now();
    const double stamp = stampSeconds(msg->header.stamp);
    last_odom_dt_s_ = -1.0;
    if (!currentEpisodeStamp(msg->header.stamp)) {
      publishRejectedFrame(stamp, -1.0, "depth_stamp_outside_epoch");
      return;
    }
    if (msg->width == 0 || msg->height == 0 || msg->width > 4096 || msg->height > 4096 ||
      msg->encoding != sensor_msgs::image_encodings::TYPE_32FC1 ||
      msg->step < msg->width * sizeof(float) ||
      static_cast<uint64_t>(msg->step) * msg->height != msg->data.size())
    {
      publishRejectedFrame(stamp, -1.0, "invalid_depth_layout");
      return;
    }
    const auto frame_sequence = depth_frame_sequence_.accept(
      rclcpp::Time(msg->header.stamp).nanoseconds());
    if (!frame_sequence) {
      publishRejectedFrame(stamp, -1.0, "depth_nonmonotonic");
      return;
    }
    CamIntrinsics k;
    CamPose pose, car;
    agc_msgs::msg::TargetTrackArray::ConstSharedPtr targets;
    double car_pose_dt_s = -1.0;
    bool intrinsics_match, have_air = false, have_car = false;
    {
      // Copy the exposure-time inputs under the lock; projection runs independently.
      const std::lock_guard<std::mutex> lock(input_mutex_);
      intrinsics_match = have_intrinsics_ && msg->width == static_cast<uint32_t>(info_w_) &&
        msg->height == static_cast<uint32_t>(info_h_);
      if (intrinsics_match) {
        k = intrinsics_;
        targets = targets_;
        pose_samples_.assign(odom_buf_.begin(), odom_buf_.end());
        have_air = agc_perception::poseAtTime(
          pose_samples_, stamp, odom_tol_s_, pose, &last_odom_dt_s_);
        pose_samples_.assign(ground_buf_.begin(), ground_buf_.end());
        have_car = agc_perception::poseAtTime(
          pose_samples_, stamp, odom_tol_s_, car, &car_pose_dt_s);
      }
    }
    if (!intrinsics_match || !have_air || (require_ground_pose_ && !have_car)) {
      const char * reason = !intrinsics_match ? "camera_info_mismatch" :
        (have_air ? "missing_ground_pose" : "missing_air_pose");
      publishRejectedFrame(stamp, car_pose_dt_s, reason);
      return;
    }
    pose = agc_perception::nadirProjectionPose(pose, camera_mount_);
    const auto axis = agc_perception::rotateByQuat(pose.body_q, {0.0, 0.0, -1.0});
    if (axis.z > -0.90) {
      publishRejectedFrame(stamp, car_pose_dt_s, "camera_tilt");
      return;
    }
    std::optional<Vec3> target;
    double target_radius = 0.35;
    if (targets) {
      for (const auto & track : targets->tracks) {
        const double age = stamp - stampSeconds(track.header.stamp);
        const auto & p = track.pose.pose.position;
        if (track.header.frame_id != world_frame_ || !currentEpisodeStamp(track.header.stamp) ||
          !(age >= 0.0 && age < 0.5) ||
          !(track.confidence >= 0.5) || !std::isfinite(p.x) || !std::isfinite(p.y) ||
          !std::isfinite(p.z)) {continue;}
        constexpr std::array<size_t, 3> diagonal{0, 7, 14};
        double variance = 0.0;
        bool finite_cov = true;
        for (size_t i : diagonal) {
          const double v = track.pose.covariance[i];
          if (!std::isfinite(v) || v < 0.0) {finite_cov = false; break;}
          variance += v;
        }
        if (!finite_cov || !std::isfinite(variance)) {continue;}
        target = Vec3{p.x, p.y, p.z};
        target_radius += 3.0 * std::sqrt(variance) + 1.5 * age;
        break;
      }
    }
    cv_bridge::CvImageConstPtr input;
    try {input = cv_bridge::toCvShare(msg, sensor_msgs::image_encodings::TYPE_32FC1);}
    catch (const cv_bridge::Exception &) {
      publishRejectedFrame(stamp, car_pose_dt_s, "depth_conversion_failed");
      return;
    }

    agc_perception::NadirProjectionConfig core_cfg;
    core_cfg.h_min_m = h_min_;
    core_cfg.depth_noise_base_m = noise_base_;
    core_cfg.depth_noise_ratio = noise_ratio_;
    core_cfg.depth_noise_seed = noise_seed_;
    core_cfg.epoch_id = epoch_id_;
    core_cfg.depth_edge_m = depth_edge_m_;
    core_cfg.target_occlusion_floor_m = target_occlusion_floor_m_;
    core_cfg.min_obstacle_side_m = min_obstacle_side_m_;
    core_cfg.fragment_merge_gap_m = fragment_merge_gap_m_;
    core_cfg.fragment_merge_dz_m = fragment_merge_dz_m_;
    core_cfg.odom_pair_tolerance_s = odom_tol_s_;
    core_cfg.footprint_cell_size_m = footprint_cell_size_m_;
    core_cfg.max_ground_points_per_cell = max_ground_points_per_cell_;
    core_cfg.obstacle_min_hit_area_m2 = obstacle_min_hit_area_m2_;
    core_cfg.car_visual_boxes = car_visual_boxes_;
    core_cfg.car_visual_bounds = car_visual_bounds_;
    core_cfg.car_visual_radius = car_visual_radius_;

    auto frame = agc_perception::processNadirDepthFrame(
      input->image, msg->header.stamp.sec, msg->header.stamp.nanosec, *frame_sequence,
      k, pose, have_car, car, target, target_radius, core_cfg, car_hold_, scratch_);
    if (!frame.ok) {
      publishRejectedFrame(stamp, car_pose_dt_s, "ground_fit_failed");
      return;
    }

    depth_edge_rejected_ = frame.depth_edge_rejected;
    min_area_px_ = frame.min_area_px;
    const auto & comp_points = frame.comp_points;
    const auto & obbs = frame.obbs;
    const auto & obb_labels = frame.obb_labels;

    // **足迹点发布移到跨帧关联之后**（ADR-0035）：点要带实例 id，而 id 由下面的
    // `associateNearest` 分配。帧统计与单帧耗时放在发布完成后上报。

    // ---- 跨帧 id 关联 + 尺寸平滑（修「地图一直跳变」）----
    // 关联、MAD 稳健形状估计与漏检生命周期在零 ROS 纯核 `NadirTrackFilter` 中维护，
    // id / state / window 同条存储，结构上杜绝平行数组错位越界。
    track_filter_.configure({gate_m_, window_n_, mad_k_, max_misses_});
    const auto tracked = track_filter_.update(obbs, obb_labels, min_area_px_);
    const auto & label_to_id = tracked.label_to_id;

    auto arr = std::make_unique<agc_msgs::msg::ObstacleTrackArray>();
    arr->header.stamp = msg->header.stamp;
    arr->header.frame_id = world_frame_;
    arr->tracks.reserve(tracked.published.size());
    for (const auto & item : tracked.published) {
      const auto & st = item.state;
      agc_msgs::msg::ObstacleTrack t;
      t.header.stamp = msg->header.stamp;
      t.header.frame_id = world_frame_;
      t.obstacle_id = item.id;
      t.pose.position.x = item.obs_cx;
      t.pose.position.y = item.obs_cy;
      // pose.z = 障碍**竖直中心**（底 = z_min，顶 = z_max）；旧版恒 0。
      t.pose.position.z = st.zc;
      t.pose.orientation.w = std::cos(st.yaw / 2.0);
      t.pose.orientation.z = std::sin(st.yaw / 2.0);
      t.size.x = st.sx;
      t.size.y = st.sy;
      // 高度由深度直接观测（不再恒 0）：用户裁定"以后大概率会用到"。
      // 注意 `/agc/map` 仍是 2D 栅格，map_adapter 只用 sx/sy 做栅格化，
      // 写 z 不改变现有地图行为；它是给将来 3D 消费者（低空避让 / 垂直门控）留的接口。
      t.size.z = st.sz;
      t.confidence = 1.0f;
      t.source = "nadir_depth";
      arr->tracks.push_back(std::move(t));
    }

    pub_->publish(std::move(arr));

    // ---- 足迹点发布（ADR-0035 移到跨帧关联之后）----
    const size_t self_count = scratch_.self_points.size();
    agc_perception::selectObstacleFootprintIndices(
      comp_points, frame.observer, frame.cam_h_m, k, frame.max_publish_radius_m, core_cfg, scratch_);
    publishFootprints(
      msg->header.stamp, comp_points, scratch_.selected_obstacle_indices, label_to_id,
      frame.leveled_pose, k, frame.observer,
      scratch_.free_points, scratch_.occluded_points, scratch_.self_points);

    const double frame_wall_ms =
      std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - frame_t0).count();  // wall_clock_ok: diagnostics only
    publishFrameTiming(frame_wall_ms, stamp, frame.ground, comp_points, obbs,
      car_pose_dt_s, frame.car_offset, frame.registration_held, self_count);
    reportFrameStats(comp_points, obbs, frame_wall_ms);

  }

  void publishFootprints(
    const builtin_interfaces::msg::Time & stamp,
    const agc_perception::ComponentPoints & comp_points,
    const std::vector<size_t> & selected_indices,
    const std::unordered_map<int, std::string> & label_to_id,
    const agc_perception::CamPose & pose,
    const agc_perception::CamIntrinsics & intr,
    const Vec3 & observer,
    const std::vector<Vec3> & free_points,
    const std::vector<Vec3> & occluded_points,
    const std::vector<Vec3> & self_points)
  {
    auto out_ptr = std::make_unique<agc_msgs::msg::ObstacleFootprintArray>();
    auto & out = *out_ptr;
    out.header.stamp = stamp;
    out.header.frame_id = world_frame_;
    out.obstacle_id = "nadir_frame";
    out.confidence = 1.0f;
    out.source = "nadir_depth";
    out.self_occlusion_points.reserve(self_points.size());
    for (const auto & sp : self_points) {
      geometry_msgs::msg::Point p;
      p.x = sp.x; p.y = sp.y; p.z = sp.z;
      out.self_occlusion_points.push_back(p);
    }

    const size_t point_count =
      selected_indices.size() + free_points.size() + occluded_points.size();
    out.points.reserve(point_count);
    out.point_instance_id.reserve(point_count);
    out.point_class.reserve(point_count);

    const bool have_uncertainty = !comp_points.point_depth.empty();
    if (have_uncertainty) {
      out.point_cov_xx.reserve(point_count);
      out.point_cov_xy.reserve(point_count);
      out.point_cov_yy.reserve(point_count);
      out.point_view_cos.reserve(point_count);
    }
    double max_sigma = 0.0;
    out.observer_origin.x = observer.x;
    out.observer_origin.y = observer.y;
    out.observer_origin.z = observer.z;

    id_of_label_.assign(static_cast<size_t>(std::max(0, comp_points.labels_n)), std::string{});
    for (int i = 0; i < comp_points.labels_n; ++i) {
      const auto it = label_to_id.find(i);
      if (it != label_to_id.end()) {id_of_label_[static_cast<size_t>(i)] = it->second;}
    }

    const auto unc = have_uncertainty
      ? agc_perception::FramePointUncertainty::make(intr, pose)
      : agc_perception::FramePointUncertainty{};
    long with_id = 0;
    for (const size_t k : selected_indices) {
      const auto & cp = comp_points.points[k];
      geometry_msgs::msg::Point p;
      p.x = cp.x; p.y = cp.y; p.z = cp.z;
      out.points.push_back(p);

      std::string id;
      if (k < comp_points.point_label.size()) {
        const int root = comp_points.point_label[k];
        if (root >= 0 && static_cast<size_t>(root) < id_of_label_.size()) {
          id = id_of_label_[static_cast<size_t>(root)];
        }
      }
      if (!id.empty()) {++with_id;}
      out.point_instance_id.push_back(std::move(id));

      const uint8_t cls = (k < comp_points.point_class.size())
        ? comp_points.point_class[k]
        : static_cast<uint8_t>(agc_perception::kPointUnclassified);
      out.point_class.push_back(cls);

      if (have_uncertainty) {
        const double d = static_cast<double>(comp_points.point_depth[k]);
        const double u = static_cast<double>(comp_points.point_u[k]);
        const double v = static_cast<double>(comp_points.point_v[k]);
        agc_perception::Cov2 cov;
        double vcos = 0.0;
        unc.evaluate(u, v, d, noise_base_ + noise_ratio_ * d, cov, vcos);
        out.point_cov_xx.push_back(static_cast<float>(cov.xx));
        out.point_cov_xy.push_back(static_cast<float>(cov.xy));
        out.point_cov_yy.push_back(static_cast<float>(cov.yy));
        out.point_view_cos.push_back(static_cast<float>(vcos));
        max_sigma = std::max(max_sigma, cov.sigmaMajor());
      }
    }
    const auto append = [&](const std::vector<Vec3> & points, uint8_t cls) {
      for (const auto & pt : points) {
        geometry_msgs::msg::Point p;
        p.x = pt.x; p.y = pt.y; p.z = pt.z;
        out.points.push_back(p);
        out.point_class.push_back(cls);
        out.point_instance_id.emplace_back();
        if (have_uncertainty) {
          out.point_cov_xx.push_back(0.0f); out.point_cov_xy.push_back(0.0f);
          out.point_cov_yy.push_back(0.0f); out.point_view_cos.push_back(0.0f);
        }
      }
    };
    append(occluded_points, agc_perception::kPointOccluded);
    append(free_points, agc_perception::kPointGround);
    footprint_points_ = static_cast<long>(out.points.size());
    footprint_with_id_ = with_id;
    footprint_max_sigma_ = max_sigma;
    footprint_pub_->publish(std::move(out_ptr));
  }

  bool timingObserved() const
  {
    return timing_pub_->get_subscription_count() > 0 ||
           timing_pub_->get_intra_process_subscription_count() > 0;
  }

  void publishRejectedFrame(double stamp, double car_pose_dt_s, const char * status)
  {
    if (!timingObserved()) {return;}
    char buf[256];
    std::snprintf(buf, sizeof(buf),
      "{\"frame_status\":\"%s\",\"epoch_id\":%d,\"depth_stamp_s\":%.6f,\"source_age_s\":%.3f,"
      "\"air_pose_dt_s\":%.4f,\"car_pose_dt_s\":%.4f}",
      status, epoch_id_, stamp, now().seconds() - stamp, last_odom_dt_s_, car_pose_dt_s);
    std_msgs::msg::String msg;
    msg.data = buf;
    timing_pub_->publish(msg);
  }

  void publishFrameTiming(
    double frame_wall_ms, double stamp, const agc_perception::DepthGroundPlane & ground,
    const agc_perception::ComponentPoints & comp_points,
    const std::vector<Obb> & obbs, double car_pose_dt_s,
    const std::optional<Vec3> & car_offset, bool registration_held, size_t self_count)
  {
    if (!timingObserved()) {return;}
    char buf[800];
    const double safe_ms = std::isfinite(frame_wall_ms) ? frame_wall_ms : 0.0;
    const double safe_budget = std::isfinite(frame_budget_ms_) && frame_budget_ms_ > 0.0
      ? frame_budget_ms_ : 100.0;
    std::snprintf(
      buf, sizeof(buf),
      "{\"frame_status\":\"published\",\"epoch_id\":%d,\"depth_stamp_s\":%.6f,\"air_pose_dt_s\":%.4f,"
      "\"frame_wall_ms\":%.3f,\"budget_ms\":%.3f,\"components\":%d,\"obbs\":%zu,"
      "\"raw_pixels\":%ld,\"footprint_points\":%ld,\"min_area_px\":%d,"
      "\"source_age_s\":%.3f,\"ground_height_at_camera_m\":%.4f,"
      "\"ground_slope_x\":%.4f,\"ground_slope_y\":%.4f,"
      "\"car_pose_dt_s\":%.4f,\"car_registration\":%s,\"car_offset_x\":%.4f,"
      "\"car_offset_y\":%.4f,\"car_registration_held\":%s,\"self_points\":%zu}",
      epoch_id_, stamp, last_odom_dt_s_, safe_ms, safe_budget,
      std::max(0, comp_points.labels_n - 1), obbs.size(),
      comp_points.raw_pixels, footprint_points_, min_area_px_, now().seconds() - stamp,
      ground.height_at_camera, ground.slope_x, ground.slope_y, car_pose_dt_s,
      car_offset ? "true" : "false", car_offset ? car_offset->x : 0.0,
      car_offset ? car_offset->y : 0.0, registration_held ? "true" : "false", self_count);
    std_msgs::msg::String msg;
    msg.data = buf;
    timing_pub_->publish(msg);
  }

  // 每帧诊断：把「真实连通域数 / 实际帧率 / 单帧耗时」变成可观测数字。
  void reportFrameStats(
    const agc_perception::ComponentPoints & comp_points,
    const std::vector<Obb> & obbs,
    double frame_wall_ms)
  {
    ++frame_count_;
    if (std::isfinite(frame_wall_ms)) {
      frame_wall_ms_window_.push_back(frame_wall_ms);
    }
    const rclcpp::Time now_t = now();
    if (last_frame_t_.nanoseconds() == 0) {
      last_frame_t_ = now_t;
      return;
    }
    const double dt = (now_t - last_frame_t_).seconds();
    if (dt < kStatsPeriodS) {return;}
    const double fps = static_cast<double>(frame_count_) / dt;
    double mean_ms = 0.0, p95_ms = 0.0, max_ms = 0.0;
    if (!frame_wall_ms_window_.empty()) {
      double sum = 0.0;
      for (double v : frame_wall_ms_window_) {sum += v;}
      mean_ms = sum / static_cast<double>(frame_wall_ms_window_.size());
      std::sort(frame_wall_ms_window_.begin(), frame_wall_ms_window_.end());
      const size_t p95_idx = std::min(
        frame_wall_ms_window_.size() - 1,
        static_cast<size_t>(0.95 * static_cast<double>(frame_wall_ms_window_.size())));
      p95_ms = frame_wall_ms_window_[p95_idx];
      max_ms = frame_wall_ms_window_.back();
    }
    RCLCPP_INFO(
      get_logger(),
      "帧统计：%.2f Hz（%d 帧 / %.1fs）| 单帧耗时 mean=%.1fms p95=%.1fms max=%.1fms | "
      "连通域 %d 个（保留 %zu，碎片并入 %ld）| "
      "障碍像素 %ld | OBB %zu | 足迹点 %ld（带实例 id %ld，最大 1σ=%.2fm）| min_area_px=%d | "
      "位姿 dt=%.3fs | "
      "深度边缘剔除 %ld px",
      fps, frame_count_, dt, mean_ms, p95_ms, max_ms,
      std::max(0, comp_points.labels_n - 1), obbs.size(),
      comp_points.merged_components, comp_points.raw_pixels, obbs.size(),
      footprint_points_, footprint_with_id_, footprint_max_sigma_, min_area_px_,
      last_odom_dt_s_, depth_edge_rejected_);
    frame_count_ = 0;
    frame_wall_ms_window_.clear();
    last_frame_t_ = now_t;
  }

  rclcpp::Publisher<agc_msgs::msg::ObstacleTrackArray>::SharedPtr pub_;
  rclcpp::Publisher<agc_msgs::msg::ObstacleFootprintArray>::SharedPtr footprint_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr timing_pub_;
  rclcpp::CallbackGroup::SharedPtr input_group_;
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr reset_epoch_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_depth_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr sub_info_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_;

  std::mutex input_mutex_;
  int32_t epoch_id_{-1};
  int64_t input_floor_ns_{-1};
  DepthFrameSequence depth_frame_sequence_;
  CamIntrinsics intrinsics_;
  bool have_intrinsics_{false};
  int info_w_{0}, info_h_{0};                  // camera_info 声明的图像尺寸
  // 位姿与深度都是**环形缓冲**（严格同步）：按标签时间戳取用，
  // 不再"只存最新一条"（那会让三者对应三个不同时刻）。
  std::deque<agc_perception::PoseSample> odom_buf_, ground_buf_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_ground_;
  rclcpp::Subscription<agc_msgs::msg::TargetTrackArray>::SharedPtr sub_targets_;
  agc_msgs::msg::TargetTrackArray::ConstSharedPtr targets_;
  std::vector<agc_perception::CarVisualBox> car_visual_boxes_;
  agc_perception::CarVisualBox car_visual_bounds_;
  double car_visual_radius_{};
  double h_min_{0.15}, noise_base_{0.01}, noise_ratio_{0.005};
  int noise_seed_{0};
  double target_occlusion_floor_m_{0.0};
  // 同步质量（诊断，每帧刷新）
  double last_odom_dt_s_{0.0};
  // Reused only by onDepth and its synchronous callees.
  std::vector<agc_perception::PoseSample> pose_samples_;
  std::vector<std::string> id_of_label_;
  agc_perception::NadirCarHoldState car_hold_;
  agc_perception::NadirProjectionScratch scratch_;
  long depth_edge_rejected_{0};
  double footprint_cell_size_m_{0.25};
  int max_ground_points_per_cell_{2};
  double obstacle_min_hit_area_m2_{0.012};
  // 标签↔深度时间错位补偿（ADR-0035）：补偿量与被跳过次数

  std::string depth_topic_, info_topic_, odom_topic_, out_topic_, world_frame_;
  std::string footprint_topic_;
  std::string timing_topic_;
  double frame_budget_ms_{100.0};
  std::vector<double> frame_wall_ms_window_;
  long footprint_points_{0};          // 上一帧发布的足迹点数（诊断）
  long footprint_with_id_{0};         // 其中带实例 id 的点数（ADR-0035 诊断）
  double footprint_max_sigma_{0.0};   // 本帧最大主方向 1σ（m，ADR-0035 诊断）
  double min_obstacle_side_m_{0.24};   // 物理门限（m）；像素门限由 GSD 实时换算
  int min_area_px_{20};               // 本帧换算结果（诊断 / 内部用）
  double odom_tol_s_{0.15};
  CamPose camera_mount_;
  int odom_buffer_n_{120};
  bool require_ground_pose_{false};
  double quat_norm_tol_{0.01};
  // 深度边缘门限（m）：与相邻像素轴向深度差超过它即视为边缘像素、不进点池。
  // 0.5 m 是"半个地图格"的同量级 —— 深度台阶小于它不会显著改变落点。
  double depth_edge_m_{0.5};
  // 碎片合并：空间邻近 + 高度一致，把被切碎的大障碍并回母体。
  double fragment_merge_gap_m_{1.5};
  double fragment_merge_dz_m_{1.0};
  double gate_m_{2.5};
  int window_n_{10};
  double mad_k_{3.0};
  int max_misses_{15};
  agc_perception::NadirTrackFilter track_filter_;
  // 帧统计：把实际帧率 / 连通域数变成可观测数字。
  // 周期取 5 s：足够看出趋势，又不会在 90 s 的 demo 里刷屏。
  static constexpr double kStatsPeriodS = 5.0;
  int frame_count_{0};
  rclcpp::Time last_frame_t_{0, 0, RCL_ROS_TIME};
  agc_control::QosEventMonitor qos_monitor_;
  agc_control::SimClockGuard clock_guard_;
};

std::shared_ptr<rclcpp::Node> createNadirProjectionNode(const rclcpp::NodeOptions & options)
{
  return std::make_shared<NadirProjection>(options);
}

}  // namespace agc_perception

RCLCPP_COMPONENTS_REGISTER_NODE(agc_perception::NadirProjection)
