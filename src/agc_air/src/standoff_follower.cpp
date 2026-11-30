// standoff_follower —— 对目标**常开** standoff 跟踪。
// 契约 [硬约束] ：无人机对目标的跟踪**常开**（非可选），保持安全间距（不紧贴）。

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>

#include <nav_msgs/msg/odometry.hpp>
#include <optional>
#include <rclcpp/qos.hpp>
#include <rclcpp_components/register_node_macro.hpp>

#include <agc_msgs/msg/target_track_array.hpp>

#include "agc_air/agc_lifecycle_node.hpp"
#include "agc_air/follower_interface.hpp"
#include "agc_air/px4_conversions.hpp"
#include "agc_air/reference_msg.hpp"

using agc_air::AgcLifecycleNode;

namespace agc_air
{

class StandoffFollower : public AgcLifecycleNode
{
public:
  explicit StandoffFollower(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : AgcLifecycleNode("standoff_follower", options)
  {
  }

protected:
  CallbackReturn on_configure_impl() override
  {
    follower_algorithm_ = declare_param_idempotent<std::string>(
      "follower_algorithm", agc_air::kDefaultAirFollowerId);
    world_frame_ = declare_param_idempotent<std::string>("world_frame", "agc_world");
    odom_topic_ = declare_param_idempotent<std::string>("odom_topic", "/agc/air/odom");
    target_topic_ = declare_param_idempotent<std::string>("target_topic", "/agc/targets");
    out_topic_ = declare_param_idempotent<std::string>("tracking_ref_topic",
      "/agc/air/tracking_ref");

    safe_min_ = declare_param_idempotent<double>("safe_min", 8.0);
    safe_max_ = declare_param_idempotent<double>("safe_max", 15.0);
    // 跟踪高度：相对参考基准（trajectory_tracker 统一叠加高度基准偏移）
    height_m_ = declare_param_idempotent<double>("height", 2.5);
    hysteresis_m_ = declare_param_idempotent<double>("hysteresis", 1.0);
    max_step_m_ = declare_param_idempotent<double>("max_step_m", 0.1);
    rate_hz_ = declare_param_idempotent<double>("rate_hz", 20.0);
    ref_max_age_s_ = declare_param_idempotent<double>("ref_max_age_s", 0.5);
    confidence_min_ = declare_param_idempotent<double>("confidence_min", 0.5);
    const bool ground_cue_enabled = declare_param_idempotent<bool>(
      "ground_approach_cue_enabled", false);

    follower_ = agc_air::createAirFollower(follower_algorithm_);
    const std::string cfg_err = follower_->validateConfig(followerConfig());
    if (!cfg_err.empty()) {
      RCLCPP_ERROR(get_logger(), "air follower '%s' 参数非法：%s",
        follower_->name().c_str(), cfg_err.c_str());
      return CallbackReturn::FAILURE;
    }

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      odom_topic_, agc_control::sensorStreamQoS(),
      [this](nav_msgs::msg::Odometry::SharedPtr m) {
        drone_pos_ = agc_air::Vector3(m->pose.pose.position.x, m->pose.pose.position.y,
            m->pose.pose.position.z);
        drone_vel_ = agc_air::Vector3(m->twist.twist.linear.x, m->twist.twist.linear.y,
            m->twist.twist.linear.z);
        have_odom_ = true;
      },
      makeSubOptions(odom_topic_));

    target_sub_ = create_subscription<agc_msgs::msg::TargetTrackArray>(
      target_topic_, agc_control::controlCmdQoS(),
      [this](agc_msgs::msg::TargetTrackArray::SharedPtr m) {
        if (m->tracks.empty()) {
          ++diag_empty_;
          return;
        }
        const auto & tr = m->tracks.front();
        const auto & p = tr.pose.pose.position;
        const auto & v = tr.twist.twist.linear;
        target_pos_ = agc_air::Vector3(p.x, p.y, p.z);
        target_vel_ = agc_air::Vector3(v.x, v.y, v.z);
        target_conf_ = tr.confidence;
        target_stamp_ = rclcpp::Time(tr.header.stamp, RCL_ROS_TIME);
        have_target_ = true;
      },
      makeSubOptions(target_topic_));

    if (ground_cue_enabled) {
      ground_odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        "/agc/ground/odom", agc_control::sensorStreamQoS(),
        [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {
          const auto & p = m->pose.pose.position;
          const auto & stamp = m->header.stamp;
          if (m->header.frame_id != world_frame_ || !std::isfinite(p.x) || !std::isfinite(p.y) ||
            stamp.sec < 0 || (stamp.sec == 0 && stamp.nanosec == 0))
          {
            ground_position_.reset();
            return;
          }
          ground_position_ = agc_air::Vector3(p.x, p.y, 0.0);
          ground_stamp_ = rclcpp::Time(stamp, RCL_ROS_TIME);
        },
        makeSubOptions("/agc/ground/odom"));
    }

    ref_pub_ = create_publisher<trajectory_msgs::msg::MultiDOFJointTrajectory>(
      out_topic_, agc_control::controlCmdQoS(), makePubOptions(out_topic_));

    RCLCPP_INFO(get_logger(), "standoff_follower[%s] 就绪：距离带 [%.1f, %.1f] m，高度 %.1f m",
      follower_->name().c_str(), safe_min_, safe_max_, height_m_);
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_activate_impl() override
  {
    ref_pub_->on_activate();
    ground_position_.reset();
    frozen_ = false;
    if (follower_) {follower_->reset();}
    last_ref_ = agc_control::Reference();
    last_ref_.pos = drone_pos_;
    last_ref_.pos.z() = height_m_;
    timer_ = create_timer(
      std::chrono::duration<double>(1.0 / rate_hz_), [this]() {tick();});
    trackSimTimer(timer_);
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_deactivate_impl() override
  {
    if (timer_) {timer_->cancel();}
    timer_.reset();
    if (ref_pub_) {ref_pub_->on_deactivate();}
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_cleanup_impl() override
  {
    timer_.reset();
    odom_sub_.reset();
    target_sub_.reset();
    ground_odom_sub_.reset();
    ground_position_.reset();
    ref_pub_.reset();
    return CallbackReturn::SUCCESS;
  }

  void on_clock_jump(const agc_control::ClockJumpEvent & ev) override
  {
    if (!ev.backward) {return;}
    have_target_ = false;
    target_stamp_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
    ground_position_.reset();
    ground_stamp_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
    frozen_ = false;
    if (follower_) {follower_->reset();}
  }

private:
  /// 目标是否满足新鲜度要求（契约 ：ref_max_age_s 与 confidence 门槛）
  bool targetFresh() const
  {
    if (!have_target_) {return false;}
    const double age = (now() - target_stamp_).seconds();
    return age >= 0.0 && age < ref_max_age_s_ && target_conf_ >= confidence_min_;
  }

  void tick()
  {
    if (!have_odom_ || !ref_pub_ || !ref_pub_->is_activated()) {return;}

    if (!targetFresh()) {
      // 契约 的"过期即冻结"针对**已获取目标后**失联的情形；
      // 若从未获取过目标，则不应占用跟踪参考（否则会覆盖基础轨迹参考，飞机只会原地悬停）。
      if (!acquired_) {return;}
      // 过期即冻结：保持上一有效跟踪参考，不再更新（既不掉高也不追）
      if (!frozen_) {
        frozen_ = true;
        RCLCPP_WARN(get_logger(), "目标过期/置信度不足 → 冻结跟踪（hold）");
      }
      // 冻结语义 = **保持位置**：速度/加速度前馈清零，否则残留的参考速度会被 PX4 位置环
      // 折算成稳态偏置（ vel.z 残留使机体稳定高出参考 ~3 m）。
      agc_control::Reference hold = last_ref_;
      hold.vel = agc_air::Vector3::Zero();
      hold.acc = agc_air::Vector3::Zero();
      ref_pub_->publish(
        std::make_unique<trajectory_msgs::msg::MultiDOFJointTrajectory>(
          agc_air::toMsg(hold, world_frame_, now())));
      return;
    }
    acquired_ = true;
    frozen_ = false;

    agc_air::FollowerInput inp;
    inp.drone_pos = drone_pos_;
    inp.drone_vel = drone_vel_;
    inp.target_pos = target_pos_;
    inp.target_vel = target_vel_;
    inp.config = followerConfig();
    if (ground_position_) {
      const double ground_age = (now() - ground_stamp_).seconds();
      if (ground_age >= 0.0 && ground_age < 0.5) {inp.ground_position = ground_position_;}
    }
    agc_control::Reference ref = follower_->compute(inp);
    // 宿主硬守卫：非有限参考退回安全悬停（零前馈），防坏插件注入 NaN/Inf。
    if (!ref.pos.allFinite() || !ref.vel.allFinite() || !ref.acc.allFinite()) {
      ref = last_ref_;
      ref.vel = agc_air::Vector3::Zero();
      ref.acc = agc_air::Vector3::Zero();
    }

    last_ref_ = ref;
    ref_pub_->publish(
      std::make_unique<trajectory_msgs::msg::MultiDOFJointTrajectory>(
        agc_air::toMsg(ref, world_frame_, now())));
  }

  agc_air::FollowerConfig followerConfig() const
  {
    agc_air::FollowerConfig cfg;
    cfg.safe_min = safe_min_;
    cfg.safe_max = safe_max_;
    cfg.height_m = height_m_;
    cfg.hysteresis_m = hysteresis_m_;
    cfg.max_step_m = max_step_m_;
    cfg.rate_hz = rate_hz_;
    return cfg;
  }

  std::string follower_algorithm_;
  std::string world_frame_, odom_topic_, target_topic_, out_topic_;
  std::optional<agc_air::Vector3> ground_position_;
  rclcpp::Time ground_stamp_{0, 0, RCL_ROS_TIME};
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr ground_odom_sub_;
  double safe_min_{8.0}, safe_max_{15.0}, height_m_{2.5}, hysteresis_m_{1.0};
  double max_step_m_{0.1}, rate_hz_{20.0}, ref_max_age_s_{0.5}, confidence_min_{0.5};
  agc_air::IAirFollower::Ptr follower_;

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<agc_msgs::msg::TargetTrackArray>::SharedPtr target_sub_;
  rclcpp_lifecycle::LifecyclePublisher<trajectory_msgs::msg::MultiDOFJointTrajectory>::SharedPtr
    ref_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  agc_air::Vector3 drone_pos_{agc_air::Vector3::Zero()};
  agc_air::Vector3 drone_vel_{agc_air::Vector3::Zero()};
  agc_air::Vector3 target_pos_{agc_air::Vector3::Zero()};
  agc_air::Vector3 target_vel_{agc_air::Vector3::Zero()};
  double target_conf_{0.0};
  rclcpp::Time target_stamp_{0, 0, RCL_ROS_TIME};
  bool have_odom_{false};
  bool have_target_{false};
  bool acquired_{false};   // 是否曾获取过目标（决定是否占用跟踪参考）
  bool frozen_{false};
  // 诊断：空数组拍数（"本拍无新观测"，不是"目标丢失"）——不静默吞掉
  unsigned long long diag_empty_{0};
  agc_control::Reference last_ref_;
};

}  // namespace agc_air

RCLCPP_COMPONENTS_REGISTER_NODE(agc_air::StandoffFollower)
