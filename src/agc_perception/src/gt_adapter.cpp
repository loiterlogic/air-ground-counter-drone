// gt_adapter —— 真值目标适配器：位置带噪、速度走 α-β、置信度与精度解耦。
// 目标采样策略可选真值直通或解析几何门控；见 ADR-0009。

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <deque>
#include <iomanip>
#include <limits>
#include <locale>
#include <memory>
#include <optional>
#include <random>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <rclcpp/create_timer.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>

#include "agc_control/qos_profiles.hpp"
#include "agc_control/sim_clock_guard.hpp"
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2/LinearMath/Matrix3x3.hpp>
#include <yaml-cpp/yaml.h>

#include <agc_msgs/msg/target_track.hpp>
#include <agc_msgs/msg/target_track_array.hpp>

#include "agc_perception/alpha_beta.hpp"
#include "agc_perception/confidence.hpp"
#include "agc_perception/math_utils.hpp"
#include "agc_perception/episode_noise.hpp"
#include "agc_perception/target_visibility.hpp"
#include <tf2_ros/static_transform_broadcaster.hpp>

namespace
{
const char * const kSource = "gt_adapter";
/// 延迟队列上限：latency_s 与入站频率共同决定深度；超过即丢最旧（显式计数，不静默）。
const size_t kPendingMax = 2000;

void diagCov(double sxy, double sz, std::array<double, 36> & c)
{
  c.fill(0.0);
  c[0] = c[7] = sxy * sxy;
  c[14] = sz * sz;
}

/// 一条待释放样本（加噪已完成；延迟只改**交付**时刻，不改源采样时刻）。
struct Pending
{
  double t_src{0.0};      ///< 源采样时刻（入站 Header.stamp）
  double release_t{0.0};  ///< 交付时刻 = t_src + latency_s
  double x{0.0}, y{0.0}, z{0.0};
  double yaw{0.0};        ///< 偏航（仅用于角速度差分；不参与位置滤波）
  std::array<double, 4> quat{{0.0, 0.0, 0.0, 1.0}};
  agc_perception::TargetSample sample{agc_perception::TargetSample::Truth};
};

bool finitePoint(const agc_perception::VisibilityPoint & point)
{
  return std::all_of(point.begin(), point.end(), [](double x) {return std::isfinite(x);});
}

std::vector<agc_perception::VisibilityBox> loadVisibilityBoxes(const std::string & path)
{
  using agc_perception::VisibilityBox;
  using agc_perception::VisibilityPoint;
  if (path.empty()) {throw std::invalid_argument("target geometry requires obstacles_file");}
  const auto boxes = YAML::LoadFile(path)["visibility_boxes"];
  if (!boxes.IsSequence()) {
    throw std::invalid_argument("target geometry requires derived visibility_boxes in " + path);
  }
  std::vector<VisibilityBox> result;
  for (const auto & entry : boxes) {
    VisibilityBox box{entry["center"].as<VisibilityPoint>(),
      entry["half_size"].as<VisibilityPoint>(), entry["yaw"].as<double>()};
    if (!finitePoint(box.center) || !std::isfinite(box.yaw) ||
      !finitePoint(box.half_size) ||
      !std::all_of(box.half_size.begin(), box.half_size.end(), [](double x) {return x > 0.0;}))
    {
      throw std::invalid_argument("invalid target visibility box in " + path);
    }
    result.push_back(box);
  }
  return result;
}
}  // namespace

namespace agc_perception
{

class GtAdapter : public rclcpp::Node
{
public:
  explicit GtAdapter(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  // /clock, reset_epoch, ingress and release all execute in the default callback group.
  : Node("gt_adapter", rclcpp::NodeOptions(options).use_clock_thread(false)),
    qos_monitor_(get_logger())
  {
    world_frame_ = declare_parameter<std::string>("world_frame", "agc_world");
    target_model_ = declare_parameter<std::string>("target_model", "target_uav");
    target_id_ = declare_parameter<std::string>("target_id", "target_uav");
    gt_topic_ = declare_parameter<std::string>("gt_topic", "/agc/gt/target_uav");
    target_topic_ = declare_parameter<std::string>("target_topic", "/agc/targets");
    target_source_ = declare_parameter<std::string>("target_source", kSource);
    rate_hz_ = declare_parameter<double>("rate_hz", 10.0);

    // ---- 不确定性模型（参数名沿用已退役的 air_perception；缺省 = 理想基线，行为等价旧版）----
    sigma_xy_ = declare_parameter<double>("sigma_xy_m", 0.0);
    sigma_z_ = declare_parameter<double>("sigma_z_m", 0.0);
    latency_s_ = declare_parameter<double>("latency_s", 0.0);
    drop_prob_ = declare_parameter<double>("drop_prob", 0.0);
    drop_burst_prob_ = declare_parameter<double>("drop_burst_prob", 0.0);
    drop_burst_mean_s_ = declare_parameter<double>("drop_burst_mean_s", 0.5);
    drop_burst_mean_gap_s_ = declare_parameter<double>("drop_burst_mean_gap_s", 5.0);
    seed_ = declare_parameter<std::string>("seed", "0");
    // 航迹**可信度**：由配置显式声明（语义解耦，见 confidence.hpp 文件头）。
    // 缺省 1.0 = "真值通道的航迹按定义为真"。**不**由 σ 派生——σ 只表示精度。
    confidence_ = agc::declaredConfidence(declare_parameter<double>("confidence", 1.0));
    // 精度容差（**仅诊断**）：给定 σ，误差落在 tol 内的概率。不参与 confidence 计算。
    tol_m_ = declare_parameter<double>("confidence_tolerance_m", 0.25);
    // α-β 过程噪声：目标机动强度（m/s²）。0.5 m/s² 覆盖本项目目标（≤0.5 m/s 匀速/盘旋）。
    filter_sigma_w_ = declare_parameter<double>("filter_sigma_w_mps2", 0.5);
    filter_enabled_ = declare_parameter<bool>("filter_enabled", true);
    // 兼容旧参数名：`pose_std_m` / `twist_std_m` 曾是"只填协方差"的装饰参数。
    // 现改为：若显式给了 `sigma_xy_m` 则以它为准；否则回退读 `pose_std_m`（旧配置文件不致静默失效）。
    if (sigma_xy_ <= 0.0) {
      const double legacy = declare_parameter<double>("pose_std_m", 0.0);
      if (legacy > 0.0) {sigma_xy_ = legacy;}
    }
    if (sigma_z_ <= 0.0) {sigma_z_ = sigma_xy_;}

    // ---- seed 合法性：整数字面量，否则拒绝启动（口径沿用已退役的 air_perception）----
    {
      if (seed_ == "unseeded") {
        rng_.seed(std::random_device{}());
      } else {
        try {
          size_t pos = 0;
          const long v = std::stol(seed_, &pos);
          if (pos != seed_.size() || v < 0) {throw std::invalid_argument("bad");}
          seed_base_ = static_cast<std::uint64_t>(v);
          rng_.seed(static_cast<std::uint32_t>(*seed_base_));
        } catch (const std::exception &) {
          throw std::runtime_error(
            "gt_adapter 非法 seed（拒绝启动）：seed=\"" + seed_ +
            "\"（要求整数字面量或 \"unseeded\"；不静默退回默认基种子）。");
        }
      }
    }
    // 诊断量（不是 confidence）：给定 σ，误差落在 tol 内的概率。
    const double coverage_prob = agc::coverageProbability(sigma_xy_, tol_m_);

    if (target_source_ == kSource) {
      pub_ = create_publisher<agc_msgs::msg::TargetTrackArray>(
        target_topic_, agc_control::controlCmdQoS(), qos_monitor_.pubOptions(target_topic_));
      has_pub_ = true;
    } else {
      RCLCPP_WARN(
        get_logger(), "gt_adapter：/agc/target/source=%s，本节点不发布 %s",
        target_source_.c_str(), target_topic_.c_str());
    }

    publishFrontCamera();
    configureTargetObservation();
    gt_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      gt_topic_, agc_control::controlCmdQoS(),
      std::bind(&GtAdapter::onGt, this, std::placeholders::_1),
      qos_monitor_.subOptions(gt_topic_));

    const auto period = std::chrono::duration<double>(1.0 / std::max(rate_hz_, 1e-3));
    timer_ = rclcpp::create_timer(
      this, get_clock(), rclcpp::Duration(period), std::bind(&GtAdapter::tick, this));
    constexpr auto epoch_topic = "/agc/scenario/reset_epoch";
    reset_epoch_sub_ = create_subscription<std_msgs::msg::Int32>(
      epoch_topic, agc_control::stateLatchedQoS(),
      [this](std_msgs::msg::Int32::ConstSharedPtr msg) {
        if (msg->data < 0 || msg->data <= epoch_id_) {return;}
        epoch_id_ = msg->data;
        resetEpisode(true);
      }, qos_monitor_.subOptions(epoch_topic));
    clock_guard_.attach(get_clock(), get_logger());
    clock_guard_.trackTimer(timer_);
    clock_guard_.onJump([this](const agc_control::ClockJumpEvent & event) {
      if (event.needsReset()) {resetEpisode(false);}
    });

    RCLCPP_INFO(
      get_logger(),
      "gt_adapter：source=%s；真值 %s → %s；%.1f Hz；"
      "σ_xy=%.3f σ_z=%.3f latency=%.3fs drop=%.2f burst=%.2f "
      "conf=%.3f(声明值) 精度覆盖=%.3f(tol=%.2fm, 仅诊断) filter=%s",
      target_source_.c_str(), gt_topic_.c_str(), target_topic_.c_str(), rate_hz_,
      sigma_xy_, sigma_z_, latency_s_, drop_prob_, drop_burst_prob_,
      confidence_, coverage_prob, tol_m_, filterActive() ? "α-β" : "off(差分)");
    if (sigma_xy_ <= 0.0 && latency_s_ <= 0.0 && drop_prob_ <= 0.0 &&
      drop_burst_prob_ <= 0.0)
    {
      RCLCPP_WARN(get_logger(),
        "gt_adapter：**理想基线**（噪声/延迟/丢包全 0）——本 run 的跟踪结论不得用于"
        "宣称鲁棒性（仅作链路连通性基线）");
    }
  }

private:
  void resetEpisode(bool new_epoch)
  {
    const auto stamp = now();
    input_floor_ns_ = stamp.nanoseconds();
    fx_.reset();
    fy_.reset();
    fz_.reset();
    filter_t_ = last_t_ = 0.0;
    has_filter_t_ = has_prev_t_ = has_pose_ = burst_state_ = false;
    pending_.clear();
    history_.clear();
    own_poses_.clear();
    if (new_epoch) {
      observation_.reset(stamp.seconds());
      gate_counts_ = {};
    } else {
      observation_.invalidateClock();
    }
    publishGateDiagnostic(stamp.seconds());
    last_diag_s_ = stamp.seconds();
    if (seed_base_) {reseedTargetNoise(rng_, *seed_base_, epoch_id_);}
    if (has_pub_) {
      auto empty = std::make_unique<agc_msgs::msg::TargetTrackArray>();
      empty->header.stamp = stamp;
      empty->header.frame_id = world_frame_;
      pub_->publish(std::move(empty));
    }
  }

  void publishFrontCamera()
  {
    const auto offset = declare_parameter("cam_offset_m", std::vector<double>{});
    const double pitch_deg = declare_parameter<double>("cam_pitch_down_deg", 0.0);
    if (offset.empty()) {return;}
    if (offset.size() != 3 || !std::isfinite(pitch_deg) ||
      !std::all_of(offset.begin(), offset.end(), [](double v) {return std::isfinite(v);}))
    {
      throw std::invalid_argument("invalid virtual front camera extrinsics");
    }
    const double half_pitch = pitch_deg * std::acos(-1.0) / 360.0;
    camera_offset_ = tf2::Vector3(offset[0], offset[1], offset[2]);
    camera_rotation_.setValue(0.0, std::sin(half_pitch), 0.0, std::cos(half_pitch));
    have_camera_extrinsics_ = true;
    geometry_msgs::msg::TransformStamped transform;
    transform.header.frame_id = "drone/base_link";
    transform.child_frame_id = "drone/front_camera";
    transform.transform.translation.x = offset[0];
    transform.transform.translation.y = offset[1];
    transform.transform.translation.z = offset[2];
    transform.transform.rotation.y = std::sin(half_pitch);
    transform.transform.rotation.w = std::cos(half_pitch);
    rclcpp::PublisherOptions options;
    options.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
    front_camera_tf_ = std::make_unique<tf2_ros::StaticTransformBroadcaster>(
      *this, tf2_ros::StaticBroadcasterQoS(), options);
    front_camera_tf_->sendTransform(transform);
  }

  void configureTargetObservation()
  {
    const bool enabled = declare_parameter<bool>("gate_enabled", false);
    const auto obstacles_file = declare_parameter<std::string>("obstacles_file", "");
    if (enabled) {
      const double hfov = declare_parameter<double>("cam_hfov_deg", 100.0);
      const double vfov = declare_parameter<double>("cam_vfov_deg", 60.0);
      const double width = declare_parameter<double>("cam_width_px", 640.0);
      const double pixels = declare_parameter<double>("min_target_px", 4.0);
      const double span = declare_parameter<double>("target_span_m", 0.32);
      const double cue_duration = declare_parameter<double>("gate_cue_duration_s", 30.0);
      const bool cue_enabled = declare_parameter<bool>("gate_acquire_cue", true);
      own_pose_max_age_s_ = declare_parameter<double>("own_pose_max_age_s", 0.2);
      if (!have_camera_extrinsics_ || !(hfov > 0.0 && hfov < 180.0 &&
        vfov > 0.0 && vfov < 180.0 && std::isfinite(width) && width > 0.0 &&
        std::isfinite(pixels) && pixels > 0.0 &&
        std::isfinite(own_pose_max_age_s_) && own_pose_max_age_s_ > 0.0))
      {
        throw std::invalid_argument("invalid virtual front camera configuration");
      }
      const double to_half_radians = std::acos(-1.0) / 360.0;
      const double tan_h = std::tan(hfov * to_half_radians);
      const TargetVisibilityConfig config{
        declare_parameter<double>("r_min_m", 0.5), width * span / (2.0 * tan_h * pixels),
        tan_h, std::tan(vfov * to_half_radians), span,
        declare_parameter<double>("min_visible_fraction", 0.4),
        cue_enabled ? cue_duration : 0.0};
      observation_ = TargetObservationPolicy(config, loadVisibilityBoxes(obstacles_file));
      const auto * odom_topic = "/agc/air/odom";
      own_odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        odom_topic, agc_control::sensorStreamQoS(),
        [this](const nav_msgs::msg::Odometry & msg) {onOwnOdometry(msg);},
        qos_monitor_.subOptions(odom_topic));
      RCLCPP_INFO(get_logger(), "gt_adapter：目标几何门控开启，r_max=%.2f m", config.max_range);
    }
    if (has_pub_) {
      const auto * topic = "/agc/perception/target_gate_diag";
      auto options = qos_monitor_.pubOptions(topic);
      options.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
      gate_diag_pub_ = create_publisher<std_msgs::msg::String>(
        topic, agc_control::stateLatchedQoS(), options);
      publishGateDiagnostic(now().seconds());
    }
  }

  void onOwnOdometry(const nav_msgs::msg::Odometry & msg)
  {
    const auto & wire = msg.header.stamp;
    if (msg.header.frame_id != world_frame_ || msg.child_frame_id != "drone/base_link" ||
      wire.sec < 0 || wire.nanosec >= 1'000'000'000u)
    {
      return;
    }
    const auto stamp = rclcpp::Time(wire).nanoseconds();
    if (stamp <= 0 || stamp <= input_floor_ns_ ||
      (!own_poses_.empty() && stamp <= own_poses_.back().stamp_ns))
    {
      return;
    }
    const auto & position = msg.pose.pose.position;
    const auto & q = msg.pose.pose.orientation;
    tf2::Quaternion rotation(q.x, q.y, q.z, q.w);
    const double norm_squared = rotation.length2();
    if (!finitePoint({position.x, position.y, position.z}) ||
      !std::isfinite(norm_squared) || norm_squared < 1e-12)
    {
      return;
    }
    rotation.normalize();
    const auto origin = tf2::Vector3(position.x, position.y, position.z) +
      tf2::quatRotate(rotation, camera_offset_);
    const tf2::Matrix3x3 basis(rotation * camera_rotation_);
    TargetCameraPose camera{{origin.x(), origin.y(), origin.z()}, {}};
    for (int axis = 0; axis < 3; ++axis) {
      const auto direction = basis.getColumn(axis);
      camera.axes[axis] = {direction.x(), direction.y(), direction.z()};
    }
    own_poses_.push_back({stamp, camera});
    constexpr std::size_t max_poses = 128;
    if (own_poses_.size() > max_poses) {own_poses_.pop_front();}
  }

  std::optional<TargetCameraPose> cameraAt(int64_t source_ns) const
  {
    for (auto it = own_poses_.rbegin(); it != own_poses_.rend(); ++it) {
      if (it->stamp_ns > source_ns) {continue;}
      if (source_ns - it->stamp_ns <= own_pose_max_age_s_ * 1e9) {return it->camera;}
      break;
    }
    return std::nullopt;
  }

  void publishGateDiagnostic(double now_s)
  {
    if (!gate_diag_pub_) {return;}
    const bool geometry = observation_.geometryEnabled();
    const auto first = observation_.firstAcquireTime();
    const auto & counts = gate_counts_;
    std::ostringstream out;
    out.imbue(std::locale::classic());
    out << std::setprecision(std::numeric_limits<double>::max_digits10) << std::boolalpha
        << "{\"schema_version\":1,\"epoch_id\":" << epoch_id_
        << ",\"mode\":\"" << (geometry ? "geometry" : "truth") << "\""
        << ",\"enabled\":" << geometry << ",\"noise_seed\":\""
        << (seed_base_ ? std::to_string(*seed_base_) : "unseeded") << "\""
        << ",\"cue_active\":" << observation_.cueActive(now_s)
        << ",\"first_acquire_sim_t\":";
    if (first) {out << *first;} else {out << "null";}
    out << ",\"n_src\":" << counts.source << ",\"n_pass\":" << counts.pass
        << ",\"n_cue\":" << counts.cue << ",\"n_channel_drop\":" << counts.channel_drop
        << ",\"n_published\":" << counts.published
        << ",\"n_cue_published\":" << counts.cue_published
        << ",\"n_published_post_acquire\":" << counts.post_acquire_published;
    for (std::size_t i = 0; i < target_gate_reasons.size(); ++i) {
      out << ",\"n_gated_" << target_gate_reasons[i] << "\":" << counts.gated[i];
    }
    out << ",\"visible_ratio_post_acquire\":";
    if (counts.post_acquire_source > 0) {
      out << static_cast<double>(counts.post_acquire_pass) / counts.post_acquire_source;
    } else {
      out << "null";
    }
    out << ",\"r_max_m\":";
    if (geometry) {out << observation_.maxRange();} else {out << "null";}
    out << '}';
    std_msgs::msg::String msg;
    msg.data = out.str();
    gate_diag_pub_->publish(msg);
  }

  // ---------------------------------------------------------------- 入站（加噪 + 丢包）

  void onGt(const geometry_msgs::msg::PoseStamped & msg)
  {
    const auto & wire = msg.header.stamp;
    if (wire.sec < 0 || wire.nanosec >= 1'000'000'000u) {return;}
    const rclcpp::Time stamp(wire);
    if (stamp.nanoseconds() <= input_floor_ns_ ||
      (input_floor_ns_ >= 0 && stamp.nanoseconds() > now().nanoseconds())) {return;}
    const auto & p = msg.pose.position;
    if (observation_.geometryEnabled() &&
      (msg.header.frame_id != world_frame_ || !finitePoint({p.x, p.y, p.z})))
    {
      return;
    }
    const double t = stamp.seconds();
    if (has_prev_t_ && t < last_t_) {return;}
    const double dt = has_prev_t_ ? (t - last_t_) : 0.0;
    last_t_ = t;
    has_prev_t_ = true;
    ++received_;

    const auto sample = observation_.assess(t, {p.x, p.y, p.z}, cameraAt(stamp.nanoseconds()));
    ++gate_counts_.source;
    if (observation_.firstAcquireTime()) {
      ++gate_counts_.post_acquire_source;
      if (sample == TargetSample::Visible) {++gate_counts_.post_acquire_pass;}
    }
    if (!TargetObservationPolicy::admitted(sample)) {
      ++gate_counts_.gated[static_cast<std::size_t>(sample) -
        static_cast<std::size_t>(TargetSample::NoOwnPose)];
      return;
    }
    if (sample == TargetSample::Cue) {++gate_counts_.cue;} else {++gate_counts_.pass;}

    // ① 丢包：独立同分布 + 两态成簇（实现沿用已退役的 air_perception）
    std::uniform_real_distribution<double> uni(0.0, 1.0);
    const bool indep_hit = (drop_prob_ > 0.0) && (uni(rng_) < std::min(1.0, drop_prob_));
    if (indep_hit || burstThisTick(dt)) {
      ++diag_dropped_;
      ++gate_counts_.channel_drop;
      return;
    }

    // ② 位置噪声（源采样时刻加噪；真值只用于评估，不进入输出）
    Pending s;
    s.sample = sample;
    s.t_src = t;
    s.release_t = t + std::max(0.0, latency_s_);
    s.x = msg.pose.position.x;
    s.y = msg.pose.position.y;
    s.z = msg.pose.position.z;
    if (sigma_xy_ > 0.0 || sigma_z_ > 0.0) {
      std::normal_distribution<double> nx(0.0, sigma_xy_), ny(0.0, sigma_xy_);
      std::normal_distribution<double> nz(0.0, sigma_z_);
      s.x += nx(rng_);
      s.y += ny(rng_);
      s.z += nz(rng_);
    }
    s.quat = {{msg.pose.orientation.x, msg.pose.orientation.y,
      msg.pose.orientation.z, msg.pose.orientation.w}};
    s.yaw = agc::yawFromQuat(msg.pose.orientation);

    pending_.push_back(s);
    // 队列上界：延迟配置过大时丢最旧（显式计数，不静默涨内存）
    while (pending_.size() > kPendingMax) {
      pending_.pop_front();
      ++diag_overflow_;
    }
  }

  bool burstThisTick(double dt)
  {
    if (drop_burst_prob_ <= 0.0) {return false;}
    const double eps = 1e-6;
    std::uniform_real_distribution<double> uni(0.0, 1.0);
    if (burst_state_) {
      const double p_bg = 1.0 - std::exp(-std::max(dt, 0.0) / std::max(drop_burst_mean_s_, eps));
      if (uni(rng_) < p_bg) {burst_state_ = false;}
    } else {
      const double base =
        1.0 - std::exp(-std::max(dt, 0.0) / std::max(drop_burst_mean_gap_s_, eps));
      const double p_gb = std::min(1.0, std::max(0.0, drop_burst_prob_ * base));
      if (uni(rng_) < p_gb) {burst_state_ = true;}
    }
    return burst_state_;
  }

  // ---------------------------------------------------------------- 滤波器

  /// 滤波器是否真正生效：显式开关 **且** 位置确实带噪声。
  /// 零噪声时滤波器无意义且会退化振荡（见 `feedFilter` 说明）。
  bool filterActive() const {return filter_enabled_ && sigma_xy_ > agc::kFilterBypassSigmaM;}

  /// 把一条释放样本喂进 α-β 滤波器（按源采样时刻推进）。
  ///
  /// **零噪声退化保护（必须保留）**：σ_p → 0 时跟踪指数 Λ = σ_w·Δt²/σ_p → ∞，
  /// 解析增益趋于 α=1, β=2 —— 该点滤波器退化为二阶振荡（速度序列在
  /// 1.00 / 0.00 之间逐拍翻转，完全不可用）。故 **σ_p ≤ 1e-6 m 时直接旁路滤波器**，
  /// 由调用方回落到短窗差分（零噪声下差分是精确的，见 `diffVelocity`）。
  void feedFilter(const Pending & s)
  {
    if (!filterActive()) {return;}   // 理想基线：不滤波，走差分
    const double dt = has_filter_t_ ? (s.t_src - filter_t_) : 0.0;
    if (!has_filter_t_) {
      // 冷启动：用首帧初始化三轴，速度保持 0（不猜初速）
      fx_.reset();
      fy_.reset();
      fz_.reset();
      fx_.p = s.x;
      fy_.p = s.y;
      fz_.p = s.z;
      fx_.init = fy_.init = fz_.init = true;
      filter_t_ = s.t_src;
      has_filter_t_ = true;
      return;
    }
    if (dt <= 1e-6) {return;}   // 同刻重发：不推进滤波（避免除零与伪速度）
    double a = 0.0, b = 0.0;
    agc::AlphaBeta::gains(filter_sigma_w_, std::max(sigma_xy_, 1e-6), dt, &a, &b);
    fx_.update(s.x, dt, a, b);
    fy_.update(s.y, dt, a, b);
    double az = 0.0, bz = 0.0;
    agc::AlphaBeta::gains(filter_sigma_w_, std::max(sigma_z_, 1e-6), dt, &az, &bz);
    fz_.update(s.z, dt, az, bz);
    filter_t_ = s.t_src;
  }

  /// 偏航角速度：短窗差分（偏航不经位置滤波，故单独估计）。
  double yawRate() const
  {
    if (history_.size() < 2) {return 0.0;}
    const auto & a = history_.back();
    auto b = history_.front();
    for (const auto & e : history_) {
      if (a.t_src - e.t_src <= diff_window_s_) {b = e; break;}
    }
    const double dt = a.t_src - b.t_src;
    if (dt <= 1e-6) {return 0.0;}
    return agc::normalizeAngle(a.yaw - b.yaw) / dt;
  }

  /// 退路：未启用滤波器时按旧口径差分（仅在 filter_enabled=false 时使用）。
  void diffVelocity(std::array<double, 3> & v, double & wz) const
  {
    v = {{0.0, 0.0, 0.0}};
    wz = 0.0;
    if (history_.size() < 2) {return;}
    const auto & a = history_.back();
    auto b = history_.front();
    for (const auto & e : history_) {
      if (a.t_src - e.t_src <= diff_window_s_) {b = e; break;}
    }
    const double dt = a.t_src - b.t_src;
    if (dt <= 1e-6) {return;}
    v = {{(a.x - b.x) / dt, (a.y - b.y) / dt, (a.z - b.z) / dt}};
    wz = agc::normalizeAngle(a.yaw - b.yaw) / dt;
  }

  // ---------------------------------------------------------------- 发布

  agc_msgs::msg::TargetTrack buildTrack(const Pending & s)
  {
    agc_msgs::msg::TargetTrack tr;
    // track.header.stamp = **源采样时刻**（不是交付时刻）：图像/观测到航迹延迟可计算
    tr.header.stamp = rclcpp::Time(static_cast<int64_t>(s.t_src * 1e9), RCL_ROS_TIME);
    tr.header.frame_id = world_frame_;
    tr.target_id = target_id_;

    // 位置：加噪后的**原始观测**（用户裁定「位置加噪」；噪声对下游可见、可被真值比对）
    tr.pose.pose.position.x = s.x;
    tr.pose.pose.position.y = s.y;
    tr.pose.pose.position.z = s.z;
    tr.pose.pose.orientation.x = s.quat[0];
    tr.pose.pose.orientation.y = s.quat[1];
    tr.pose.pose.orientation.z = s.quat[2];
    tr.pose.pose.orientation.w = s.quat[3];
    diagCov(sigma_xy_, sigma_z_, tr.pose.covariance);

    // 速度：α-β 滤波器输出（用户裁定「滤波器估计速度」）；零噪声时回落到精确差分
    std::array<double, 3> v{{0.0, 0.0, 0.0}};
    double wz = 0.0;
    if (filterActive()) {
      v = {{fx_.v, fy_.v, fz_.v}};
      // 角速度仍用短窗差分（偏航不参与位置滤波；静态目标差分为 0）
      wz = yawRate();
    } else {
      diffVelocity(v, wz);
    }
    tr.twist.twist.linear.x = v[0];
    tr.twist.twist.linear.y = v[1];
    tr.twist.twist.linear.z = v[2];
    tr.twist.twist.angular.x = 0.0;
    tr.twist.twist.angular.y = 0.0;
    tr.twist.twist.angular.z = wz;
    // 速度协方差：α-β 稳态速度方差 ≈ β²·σ_p²/(Δt²·(2−β)) 的量级；此处按保守上界报告
    diagCov(sigma_xy_, sigma_z_, tr.twist.covariance);

    tr.confidence = static_cast<float>(confidence_);
    tr.source = kSource;
    return tr;
  }

  void tick()
  {
    const double now_s = now().seconds();

    // 释放到期的延迟样本（按源采样时刻顺序喂滤波器；只把**最新**一条用于发布）
    bool released = false;
    Pending newest;
    while (!pending_.empty() && pending_.front().release_t <= now_s) {
      const auto next = pending_.front();
      pending_.pop_front();
      // A cue cannot displace a visible sample that can be handed off on this tick.
      if (!observation_.canRelease(next.sample, now_s) ||
        (released && newest.sample == TargetSample::Visible && next.sample == TargetSample::Cue))
      {
        continue;
      }
      newest = next;
      feedFilter(newest);
      history_.push_back(newest);
      if (history_.size() > 500) {history_.pop_front();}
      released = true;
    }

    auto arr = std::make_unique<agc_msgs::msg::TargetTrackArray>();
    arr->header.stamp = now();
    arr->header.frame_id = world_frame_;
    if (released) {
      arr->tracks.push_back(buildTrack(newest));
      has_pose_ = true;
      ++published_;
    } else if (has_pose_) {
      // **显式**发空数组：本拍无新样本（丢包 / 延迟未到）→ 下游按"无目标"处理，
      // 绝不重发上次位置冒充新观测（出口判据：不确定性可观测）。
      ++empty_pubs_;
    }
    if (has_pub_) {
      pub_->publish(std::move(arr));
      if (released) {
        ++gate_counts_.published;
        if (newest.sample == TargetSample::Cue) {++gate_counts_.cue_published;}
        if (observation_.firstAcquireTime()) {++gate_counts_.post_acquire_published;}
        observation_.published(newest.sample, now_s);
      }
    }
    publishGateDiagnostic(now_s);

    // 诊断（不确定性必须**可观测**，不得静默计数）：
    // 每 5 s 汇总一次：入站数 / 丢包 / 队列溢出 / 已发布 / 空发布 / 延迟队列深度。
    if (diag_period_s_ > 0.0 && (now_s - last_diag_s_) >= diag_period_s_) {
      last_diag_s_ = now_s;
      RCLCPP_INFO(get_logger(),
        "gt_adapter 诊断(%.0fs)：入站=%llu 丢包=%llu(%.1f%%) 溢出=%llu "
        "已发布=%llu 空发布=%llu 延迟队列=%zu",
        diag_period_s_,
        static_cast<unsigned long long>(received_),
        static_cast<unsigned long long>(diag_dropped_),
        received_ > 0 ? 100.0 * static_cast<double>(diag_dropped_) /
          static_cast<double>(received_) : 0.0,
        static_cast<unsigned long long>(diag_overflow_),
        static_cast<unsigned long long>(published_),
        static_cast<unsigned long long>(empty_pubs_),
        pending_.size());
    }
  }

  std::string world_frame_, target_model_, target_id_, gt_topic_, target_topic_, target_source_;
  std::string seed_;
  std::optional<std::uint64_t> seed_base_;
  std::int32_t epoch_id_{-1};
  std::int64_t input_floor_ns_{-1};
  double rate_hz_{10.0};
  // 不确定性
  double sigma_xy_{0.0}, sigma_z_{0.0}, latency_s_{0.0}, drop_prob_{0.0};
  double drop_burst_prob_{0.0}, drop_burst_mean_s_{0.5}, drop_burst_mean_gap_s_{5.0};
  double tol_m_{0.25}, confidence_{1.0};
  // 滤波器
  double filter_sigma_w_{0.5}, diff_window_s_{0.15};
  bool filter_enabled_{true};
  agc::AlphaBeta fx_, fy_, fz_;
  double filter_t_{0.0};
  bool has_filter_t_{false};

  bool has_pub_{false}, has_pose_{false};
  double last_t_{0.0};
  bool has_prev_t_{false};
  bool burst_state_{false};
  // 诊断计数（不确定性必须可观测，不得静默累加）
  unsigned long long received_{0}, diag_dropped_{0}, diag_overflow_{0};
  unsigned long long published_{0}, empty_pubs_{0};
  double diag_period_s_{5.0}, last_diag_s_{0.0};

  std::mt19937 rng_;
  TargetObservationPolicy observation_;
  struct GateCounts
  {
    uint64_t source{}, pass{}, cue{}, channel_drop{}, published{}, cue_published{};
    uint64_t post_acquire_source{}, post_acquire_pass{}, post_acquire_published{};
    std::array<uint64_t, target_gate_reasons.size()> gated{};
  } gate_counts_;
  struct StampedCamera
  {
    int64_t stamp_ns;
    TargetCameraPose camera;
  };
  std::deque<StampedCamera> own_poses_;
  double own_pose_max_age_s_{0.2};
  bool have_camera_extrinsics_{false};
  tf2::Vector3 camera_offset_;
  tf2::Quaternion camera_rotation_;
  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> front_camera_tf_;
  std::deque<Pending> pending_;
  std::deque<Pending> history_;

  rclcpp::Publisher<agc_msgs::msg::TargetTrackArray>::SharedPtr pub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr gt_sub_;
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr reset_epoch_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr own_odom_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr gate_diag_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  agc_control::QosEventMonitor qos_monitor_;
  agc_control::SimClockGuard clock_guard_;
};

}  // namespace agc_perception

RCLCPP_COMPONENTS_REGISTER_NODE(agc_perception::GtAdapter)
