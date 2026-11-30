// ground_odom_adapter —— 地面 odom 归一（加固 ； 源时刻分离 + 复位 epoch 速度历史）。
// ADR-0020 的 #namespace：机体系固定 car/base_link（禁止裸 base_link）。
// 见 ADR-0016、ADR-0020。

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdint>
#include <deque>
#include <stdexcept>
#include <string>

#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>

#include "agc_control/qos_profiles.hpp"
#include "agc_control/sim_clock_guard.hpp"
#include <agc_msgs/msg/ground_odom_state.hpp>
#include <agc_msgs/msg/scene_reset_commit.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_ros/transform_broadcaster.h>

#include "agc_perception/ground_odom_freshness.hpp"
#include "agc_perception/math_utils.hpp"

namespace
{
const size_t kHistoryMax = 500;  // 与旧树行为对齐（deque(maxlen=500)）

struct Sample
{
  double t, x, y, yaw;
};

std::string fmt3(double v)
{
  char buf[32];
  std::snprintf(buf, sizeof(buf), "%.3f", v);
  return std::string(buf);
}
}  // namespace

namespace agc_perception
{

class GroundOdomAdapter : public rclcpp::Node
{
  using GroundOdomState = agc_msgs::msg::GroundOdomState;
  using SceneResetCommit = agc_msgs::msg::SceneResetCommit;

public:
  explicit GroundOdomAdapter(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node("ground_odom_adapter", rclcpp::NodeOptions(options).use_clock_thread(false)),
    qos_monitor_(get_logger())
  {
    world_frame_ = declare_parameter<std::string>("world_frame", "agc_world");
    base_frame_ = declare_parameter<std::string>("base_frame", "car/base_link");
    gt_topic_ = declare_parameter<std::string>("gt_topic", "/agc/gt/agc_car");
    odom_topic_ = declare_parameter<std::string>("odom_topic", "/agc/ground/odom");
    valid_topic_ = declare_parameter<std::string>("valid_topic", "/agc/ground/odom_valid");
    diag_topic_ = declare_parameter<std::string>("diag_topic", "/agc/ground/odom_diag");
    const auto reset_commit_topic =
      declare_parameter<std::string>("reset_commit_topic", "/agc/scenario/reset_commit");
    const auto state_topic =
      declare_parameter<std::string>("odom_state_topic", "/agc/ground/odom_state");
    rate_hz_ = declare_parameter<double>("rate_hz", 30.0);
    diff_window_s_ = declare_parameter<double>("diff_window_s", 0.15);
    odom_max_age_s_ = declare_parameter<double>("odom_max_age_s", 0.5);
    clock_skew_tolerance_s_ = declare_parameter<double>("clock_skew_tolerance_s", 0.02);
    if (!std::isfinite(odom_max_age_s_) || !(clock_skew_tolerance_s_ >= 0.0 &&
      clock_skew_tolerance_s_ < odom_max_age_s_))
    {
      throw std::invalid_argument("clock_skew_tolerance_s must be nonnegative and below odom_max_age_s");
    }
    reset_jump_clear_m_ = declare_parameter<double>("reset_jump_clear_m", 0.5);

    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>(
      odom_topic_, agc_control::sensorStreamQoS(), qos_monitor_.pubOptions(odom_topic_));
    valid_pub_ = create_publisher<std_msgs::msg::Bool>(
      valid_topic_, agc_control::controlCmdQoS(), qos_monitor_.pubOptions(valid_topic_));
    state_pub_ = create_publisher<GroundOdomState>(
      state_topic, agc_control::controlCmdQoS(), qos_monitor_.pubOptions(state_topic));
    // 诊断 latched（StateLatchedQoS）：任一时刻可读到最近一次 state / age / epoch（非 ABI）。
    diag_pub_ = create_publisher<std_msgs::msg::String>(
      diag_topic_, agc_control::stateLatchedQoS(), qos_monitor_.pubOptions(diag_topic_));
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    gt_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      gt_topic_, agc_control::controlCmdQoS(),
      std::bind(&GroundOdomAdapter::onGt, this, std::placeholders::_1),
      qos_monitor_.subOptions(gt_topic_));

    reset_commit_sub_ = create_subscription<SceneResetCommit>(
      reset_commit_topic, agc_control::stateLatchedQoS(),
      std::bind(&GroundOdomAdapter::onResetCommit, this, std::placeholders::_1),
      qos_monitor_.subOptions(reset_commit_topic));

    const auto period = std::chrono::duration<double>(1.0 / std::max(rate_hz_, 1e-3));
    timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(period),
      std::bind(&GroundOdomAdapter::tick, this));
    clock_guard_.attach(get_clock(), get_logger());
    clock_guard_.onJump([this](const agc_control::ClockJumpEvent & event) {
      if (event.needsReset()) {clearPoseHistory();}
    });

    RCLCPP_INFO(
      get_logger(), "ground_odom_adapter：真值源 %s → %s（%.1f Hz）；复位提交源 %s",
      gt_topic_.c_str(), state_topic.c_str(), rate_hz_, reset_commit_topic.c_str());
  }

private:
  void onGt(const geometry_msgs::msg::PoseStamped & msg)
  {
    if (msg.header.stamp.sec < 0 || msg.header.stamp.nanosec >= 1000000000u) {return;}
    const rclcpp::Time t_src(msg.header.stamp);
    if (t_src <= reset_committed_at_ || (have_src_ && t_src <= src_stamp_)) {return;}
    const double x = msg.pose.position.x;
    const double y = msg.pose.position.y;

    // teleport / 不连续守卫（保守）：相邻样本位移跳变 → 速度历史清空（与 reset epoch 双保险）。
    if (!history_.empty()) {
      const Sample & last = history_.back();
      const double jump = std::hypot(x - last.x, y - last.y);
      if (jump > reset_jump_clear_m_) {
        history_.clear();
        RCLCPP_WARN(
          get_logger(), "ground odom：位置跳变 %.3f m > %.3f m → 速度历史清空（teleport?）",
          jump, reset_jump_clear_m_);
      }
    }

    cur_pos_ = {x, y, msg.pose.position.z};
    cur_quat_ = {
      msg.pose.orientation.x, msg.pose.orientation.y,
      msg.pose.orientation.z, msg.pose.orientation.w};
    src_stamp_ = t_src;
    history_.push_back(Sample{t_src.seconds(), x, y, agc::yawFromQuat(msg.pose.orientation)});
    if (history_.size() > kHistoryMax) {history_.pop_front();}
    have_src_ = true;
  }

  void onResetCommit(const SceneResetCommit & msg)
  {
    if (msg.schema_version != SceneResetCommit::VERSION || msg.epoch_id <= reset_epoch_ ||
      msg.committed_at.sec < 0 || msg.committed_at.nanosec >= 1000000000u)
    {
      return;
    }
    reset_epoch_ = msg.epoch_id;
    reset_committed_at_ = rclcpp::Time(msg.committed_at);
    clearPoseHistory();
    publishValid(false);
    RCLCPP_INFO(
      get_logger(), "ground odom：reset epoch=%d → 速度历史清空，等待提交后的源样本", reset_epoch_);
  }

  void clearPoseHistory()
  {
    history_.clear();
    have_src_ = false;
    has_last_pub_ = false;
  }

  void velocity(std::array<double, 3> * v_world, double * wz) const
  {
    *v_world = {{0.0, 0.0, 0.0}};
    *wz = 0.0;
    if (history_.size() < 2) {return;}
    const Sample & s1 = history_.back();
    Sample s0 = history_.front();
    for (const Sample & e : history_) {
      if (s1.t - e.t <= diff_window_s_) {s0 = e; break;}
    }
    const double dt = s1.t - s0.t;
    if (dt <= 1e-6) {return;}
    (*v_world)[0] = (s1.x - s0.x) / dt;
    (*v_world)[1] = (s1.y - s0.y) / dt;
    (*v_world)[2] = 0.0;
    *wz = agc::normalizeAngle(s1.yaw - s0.yaw) / dt;
  }

  void publishValid(bool ok)
  {
    std_msgs::msg::Bool m;
    m.data = ok;
    valid_pub_->publish(m);

    GroundOdomState state;
    state.schema_version = GroundOdomState::VERSION;
    state.epoch_id = reset_epoch_;
    state.valid = ok && reset_epoch_ >= 0;
    if (state.valid) {state.odom = last_published_odom_;}
    state_pub_->publish(state);
  }

  void publishDiag(const std::string & state, double age_s)
  {
    std_msgs::msg::String m;
    m.data = "state=" + state + " age=" + fmt3(age_s) + " epoch=" + std::to_string(reset_epoch_) +
      " minor_negative_skew_count=" + std::to_string(minor_negative_skew_count_);
    diag_pub_->publish(m);
  }

  void tick()
  {
    if (!have_src_) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "ground odom：等待真值 %s", gt_topic_.c_str());
      publishDiag("no_sample", 0.0);
      publishValid(false);
      return;
    }

    const double now_s = now().seconds();
    const double source_s = src_stamp_.seconds();
    const double age_s = now_s - source_s;
    const auto freshness = groundOdomFreshness(
      now_s, source_s, odom_max_age_s_, clock_skew_tolerance_s_);
    if (freshness == GroundOdomFreshness::kClockAnomaly) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "ground odom clock_anomaly: age=%.3f s, tolerated lead=%.3f s",
        age_s, clock_skew_tolerance_s_);
      publishDiag("clock_anomaly", age_s);
      publishValid(false);
      return;
    }
    if (freshness == GroundOdomFreshness::kStale) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "ground odom stale: age=%.3f s > %.3f s",
        age_s, odom_max_age_s_);
      publishDiag("stale", age_s);
      publishValid(false);
      return;
    }

    if (freshness == GroundOdomFreshness::kMinorNegativeSkew) {++minor_negative_skew_count_;}

    // 仅有**新样本**时发布；`Header.stamp` = **源采样时刻**（(= src_stamp_)），非 now。
    if (!has_last_pub_ || src_stamp_ != last_pub_stamp_) {
      std::array<double, 3> v_world;
      double wz = 0.0;
      velocity(&v_world, &wz);  // history < 2（含 reset/teleport 后重建期）→ 0，不产生尖峰

      // world 速度 → 车体系（R(q)^T · v_world）
      tf2::Quaternion q(cur_quat_[0], cur_quat_[1], cur_quat_[2], cur_quat_[3]);
      tf2::Matrix3x3 R(q);
      const tf2::Vector3 v_w(v_world[0], v_world[1], v_world[2]);
      const tf2::Vector3 v_b = R.transpose() * v_w;

      const rclcpp::Time stamp = src_stamp_;  // 源采样时刻——**不**用 now() 冒充测量时刻

      auto o = std::make_unique<nav_msgs::msg::Odometry>();
      o->header.stamp = stamp;
      o->header.frame_id = world_frame_;
      o->child_frame_id = base_frame_;
      o->pose.pose.position.x = cur_pos_[0];
      o->pose.pose.position.y = cur_pos_[1];
      o->pose.pose.position.z = cur_pos_[2];
      o->pose.pose.orientation.x = cur_quat_[0];
      o->pose.pose.orientation.y = cur_quat_[1];
      o->pose.pose.orientation.z = cur_quat_[2];
      o->pose.pose.orientation.w = cur_quat_[3];
      o->twist.twist.linear.x = v_b.x();
      o->twist.twist.linear.y = v_b.y();
      o->twist.twist.linear.z = v_b.z();
      o->twist.twist.angular.x = 0.0;
      o->twist.twist.angular.y = 0.0;
      o->twist.twist.angular.z = wz;
      last_published_odom_ = *o;
      odom_pub_->publish(std::move(o));

      geometry_msgs::msg::TransformStamped tf;
      tf.header.stamp = stamp;
      tf.header.frame_id = "car/odom";
      tf.child_frame_id = base_frame_;
      tf.transform.translation.x = cur_pos_[0];
      tf.transform.translation.y = cur_pos_[1];
      tf.transform.translation.z = cur_pos_[2];
      tf.transform.rotation.x = cur_quat_[0];
      tf.transform.rotation.y = cur_quat_[1];
      tf.transform.rotation.z = cur_quat_[2];
      tf.transform.rotation.w = cur_quat_[3];
      tf_broadcaster_->sendTransform(tf);

      last_pub_stamp_ = src_stamp_;
      has_last_pub_ = true;
    }

    publishValid(true);
    publishDiag(history_.size() >= 2 ? "ok" : "reset_rebuild", age_s);
  }

  std::string world_frame_, base_frame_, gt_topic_, odom_topic_, valid_topic_, diag_topic_;
  double rate_hz_{30.0}, diff_window_s_{0.15}, odom_max_age_s_{0.5}, reset_jump_clear_m_{0.5};

  double clock_skew_tolerance_s_{0.02};
  uint64_t minor_negative_skew_count_{0};
  bool have_src_{false};
  std::array<double, 3> cur_pos_{{0.0, 0.0, 0.0}};
  std::array<double, 4> cur_quat_{{0.0, 0.0, 0.0, 1.0}};
  rclcpp::Time src_stamp_{0, 0, RCL_ROS_TIME};
  std::deque<Sample> history_;
  int reset_epoch_{-1};
  rclcpp::Time reset_committed_at_{0, 0, RCL_ROS_TIME};
  nav_msgs::msg::Odometry last_published_odom_;
  rclcpp::Time last_pub_stamp_{0, 0, RCL_ROS_TIME};
  bool has_last_pub_{false};

  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr valid_pub_;
  rclcpp::Publisher<GroundOdomState>::SharedPtr state_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr diag_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr gt_sub_;
  rclcpp::Subscription<SceneResetCommit>::SharedPtr reset_commit_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  agc_control::QosEventMonitor qos_monitor_;
  agc_control::SimClockGuard clock_guard_;
};

}  // namespace agc_perception

RCLCPP_COMPONENTS_REGISTER_NODE(agc_perception::GroundOdomAdapter)
