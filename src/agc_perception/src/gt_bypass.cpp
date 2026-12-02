// gt_bypass —— 世界真值旁路（。
// 无法作为带名真值使用；故以专用节点经 gz-transport 直读（原逐实体 PosePublisher。
// 见 ADR-0020。

#include <gz/msgs/pose_v.pb.h>
#include <gz/transport/Node.hh>

#include <chrono>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>

#include "agc_control/qos_profiles.hpp"

namespace agc_perception
{

class GtBypass : public rclcpp::Node
{
public:
  explicit GtBypass(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node("gt_bypass", options),
    qos_monitor_(get_logger())
  {
    world_frame_ = declare_parameter<std::string>("world_frame", "agc_world");
    world_name_ = declare_parameter<std::string>("world_name", "agc_world");
    gz_topic_ = declare_parameter<std::string>(
      "gz_topic", "/world/" + world_name_ + "/dynamic_pose/info");
    out_prefix_ = declare_parameter<std::string>("out_topic_prefix", "/agc/gt/");
    entities_ = declare_parameter<std::vector<std::string>>(
      "entities", std::vector<std::string>{"agc_car", "target_uav"});
    rate_hz_ = declare_parameter<double>("rate_hz", 30.0);
    pose_cache_ = std::make_shared<PoseCache>();
    pose_cache_->clock = get_clock();
    pose_cache_->world_frame = world_frame_;
    pose_cache_->entities.insert(entities_.begin(), entities_.end());

    for (const auto & e : entities_) {
      const auto topic = out_prefix_ + e;
      pubs_[e] = create_publisher<geometry_msgs::msg::PoseStamped>(
        topic, agc_control::controlCmdQoS(), qos_monitor_.pubOptions(topic));
    }

    // Gazebo may already be delivering a copied callback when Unsubscribe returns.
    // Keep an in-flight sample independent of the ROS node and its publishers.
    std::function<void(const gz::msgs::Pose_V &)> receive =
      [weak_cache = std::weak_ptr<PoseCache>(pose_cache_)](const gz::msgs::Pose_V & msg) {
        if (const auto cache = weak_cache.lock()) {onPoseV(msg, *cache);}
      };
    subscribed_ = gz_node_.Subscribe(gz_topic_, receive);
    if (!subscribed_) {
      RCLCPP_ERROR(
        get_logger(), "gz 真值订阅失败：%s（gz-transport）", gz_topic_.c_str());
    } else {
      RCLCPP_INFO(
        get_logger(), "gt_bypass：gz %s → %zu 实体（%s**），%.1f Hz",
        gz_topic_.c_str(), entities_.size(), out_prefix_.c_str(), rate_hz_);
    }

    const auto period = std::chrono::duration<double>(1.0 / std::max(rate_hz_, 1e-3));
    timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(period),
      std::bind(&GtBypass::tick, this));
  }

  ~GtBypass() override
  {
    if (subscribed_) {gz_node_.Unsubscribe(gz_topic_);}
  }

private:
  struct PoseCache
  {
    rclcpp::Clock::SharedPtr clock;
    std::string world_frame;
    std::unordered_set<std::string> entities;
    std::mutex mutex;
    std::unordered_map<std::string, geometry_msgs::msg::PoseStamped> latest;
  };

  static void onPoseV(const gz::msgs::Pose_V & msg, PoseCache & cache)
  {
    const rclcpp::Time stamp = gzStampToRos(msg.header(), *cache.clock);
    std::lock_guard<std::mutex> lock(cache.mutex);
    for (const auto & p : msg.pose()) {
      if (cache.entities.count(p.name()) == 0) {continue;}
      geometry_msgs::msg::PoseStamped ps;
      ps.header.stamp = stamp;
      ps.header.frame_id = cache.world_frame;
      ps.pose.position.x = p.position().x();
      ps.pose.position.y = p.position().y();
      ps.pose.position.z = p.position().z();
      ps.pose.orientation.x = p.orientation().x();
      ps.pose.orientation.y = p.orientation().y();
      ps.pose.orientation.z = p.orientation().z();
      ps.pose.orientation.w = p.orientation().w();
      cache.latest[p.name()] = ps;
    }
  }

  static rclcpp::Time gzStampToRos(const gz::msgs::Header & h, const rclcpp::Clock & clock)
  {
    const int64_t sec = h.stamp().sec();
    const uint32_t nsec = h.stamp().nsec();
    if (sec == 0 && nsec == 0) {return clock.now();}
    return rclcpp::Time(sec, nsec, clock.get_clock_type());
  }

  void tick()
  {
    std::lock_guard<std::mutex> lock(pose_cache_->mutex);
    for (const auto & kv : pose_cache_->latest) {
      auto pub_it = pubs_.find(kv.first);
      if (pub_it != pubs_.end()) {
        pub_it->second->publish(std::make_unique<geometry_msgs::msg::PoseStamped>(kv.second));
      }
    }
  }

  std::string world_frame_, world_name_, gz_topic_, out_prefix_;
  std::vector<std::string> entities_;
  double rate_hz_{30.0};
  bool subscribed_{false};

  gz::transport::Node gz_node_;
  std::unordered_map<std::string, rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr>
  pubs_;
  std::shared_ptr<PoseCache> pose_cache_;
  rclcpp::TimerBase::SharedPtr timer_;
  agc_control::QosEventMonitor qos_monitor_;
};

}  // namespace agc_perception

RCLCPP_COMPONENTS_REGISTER_NODE(agc_perception::GtBypass)
