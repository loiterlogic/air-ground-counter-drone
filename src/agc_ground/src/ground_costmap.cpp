#include <memory>
#include <limits>
#include <string>

#include <agc_msgs/msg/ground_navigation_map.hpp>
#include <agc_msgs/msg/map_evidence_snapshot.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/u_int64.hpp>

#include "agc_control/map_content_identity.hpp"
#include "agc_control/qos_profiles.hpp"
#include "agc_ground/ground_costmap.hpp"

namespace agc_ground
{

class GroundCostmapNode : public rclcpp::Node
{
  using Evidence = agc_msgs::msg::MapEvidenceSnapshot;
  using Navigation = agc_msgs::msg::GroundNavigationMap;

public:
  GroundCostmapNode()
  : Node("ground_costmap"), monitor_(get_logger())
  {
    InflationParams inflation;
    inflation.robot_radius_m = declare_parameter("inflation_robot_radius_m", 0.6);
    inflation.inflation_radius_m = declare_parameter("inflation_radius_m", 1.0);
    const auto scaling = declare_parameter("risk_cost_scaling", 3.0);
    const auto enabled = declare_parameter("risk_enabled", true);
    costmap_ = std::make_unique<GroundCostmap>(inflation, scaling, enabled);
    const auto input = declare_parameter("geometry_snapshot_topic", "/agc/perception/map_snapshot");
    const auto map = declare_parameter("map_topic", "/agc/map");
    map_pub_ = publishOn<nav_msgs::msg::OccupancyGrid>(map);
    navigation_pub_ = publishOn<Navigation>(map + "/navigation");
    valid_pub_ = publishOn<std_msgs::msg::Bool>(map + "/valid");
    source_pub_ = publishOn<agc_msgs::msg::MapSourceStatus>(map + "/source_status");
    hash_pub_ = publishOn<std_msgs::msg::String>(map + "/version_hash");
    seq_pub_ = publishOn<std_msgs::msg::UInt64>(map + "/update_seq");
    evidence_sub_ = create_subscription<Evidence>(
      input, agc_control::stateLatchedQoS(),
      [this](Evidence::ConstSharedPtr msg) {onEvidence(std::move(msg));},
      monitor_.subOptions(input));
  }

private:
  template<typename Message>
  typename rclcpp::Publisher<Message>::SharedPtr publishOn(const std::string & topic)
  {
    return create_publisher<Message>(
      topic, agc_control::stateLatchedQoS(), monitor_.pubOptions(topic));
  }

  void onEvidence(Evidence::ConstSharedPtr msg)
  {
    Navigation nav;
    nav.schema_version = Navigation::VERSION;
    if (msg->schema_version != Evidence::VERSION ||
      msg->geometry.header.frame_id != "agc_world" || msg->sources.header.frame_id != "agc_world")
    {
      // Revoke the previous map using only its known-world header and epoch.
      if (last_geometry_) {
        nav.epoch_id = last_geometry_->epoch_id;
        nav.risk.map.header = last_geometry_->geometry.header;
        nav.sources.header = nav.risk.map.header;
        navigation_pub_->publish(nav);
      } else {
        nav.sources.header.frame_id = "agc_world";
      }
      publishValidity(nav);
      last_geometry_.reset();
      return;
    }
    const auto & geometry = msg->geometry;
    const auto & info = geometry.info;
    const auto cells = static_cast<uint64_t>(info.width) * info.height;
    const bool usable = msg->sources.header == geometry.header &&
      info.width > 0 && info.height > 0 && info.width <= std::numeric_limits<int>::max() &&
      info.height <= std::numeric_limits<int>::max() && cells <= UINT32_MAX &&
      geometry.data.size() == cells &&
      std::isfinite(info.origin.position.x) && std::isfinite(info.origin.position.y) &&
      std::isfinite(msg->resolution_m) && msg->resolution_m > 0.0 &&
      info.resolution == static_cast<float>(msg->resolution_m);
    nav.epoch_id = msg->epoch_id;
    nav.valid = usable && msg->valid;
    nav.sources = msg->sources;
    nav.camera_max_age_s = msg->camera_max_age_s;
    nav.lidar_max_age_s = msg->lidar_max_age_s;
    if (!usable) {
      nav.risk.map.header = geometry.header;
      navigation_pub_->publish(nav);
      publishValidity(nav);
      last_geometry_.reset();
      return;
    }

    const bool new_map = !last_geometry_ || last_geometry_->epoch_id != msg->epoch_id ||
      last_geometry_->geometry != geometry || last_geometry_->resolution_m != msg->resolution_m;
    if (new_map) {
      costmap_->update(info.width, info.height, msg->resolution_m, geometry.data);
    }
    auto & risk = nav.risk;
    risk.map.header = geometry.header;
    risk.map.info = geometry.info;
    risk.map.data = costmap_->risk();
    const auto & self = msg->self_occlusion;
    risk.odom_stamp = self.odom_stamp;
    risk.observation_stamp = self.observation_stamp;
    risk.half_length_m = self.half_length_m;
    risk.half_width_m = self.half_width_m;
    risk.margin_m = self.margin_m;
    risk.fine_factor = self.fine_factor;
    if (self.coarse_indices.size() == self.self_masks.size() &&
      std::is_sorted(msg->external_candidates.begin(), msg->external_candidates.end()))
    {
      for (size_t i = 0; i < self.coarse_indices.size(); ++i) {
        if (costmap_->permitsSelfOcclusion(self.coarse_indices[i], msg->external_candidates)) {
          risk.coarse_indices.push_back(self.coarse_indices[i]);
          risk.self_masks.push_back(self.self_masks[i]);
        }
      }
    }
    navigation_pub_->publish(nav);
    if (new_map || !msg->self_occlusion_refresh) {
      publishValidity(nav);
      map_pub_->publish(risk.map);
      publishIdentity(*msg, risk.map.data);
      last_geometry_ = std::move(msg);
    }
  }

  void publishValidity(const Navigation & nav)
  {
    source_pub_->publish(nav.sources);
    std_msgs::msg::Bool valid;
    valid.data = nav.valid;
    valid_pub_->publish(valid);
  }

  void publishIdentity(const Evidence & msg, const std::vector<int8_t> & data)
  {
    const auto & info = msg.geometry.info;
    const auto hash = agc_control::contentIdentityHash(
      msg.geometry.header.frame_id, msg.obstacle_source, msg.scenario_version,
      msg.resolution_m, info.width, info.height, info.origin.position.x,
      info.origin.position.y, data);
    if (hash != last_hash_) {
      last_hash_ = hash;
      ++sequence_;
      std_msgs::msg::String out;
      out.data = hash;
      hash_pub_->publish(out);
    }
    std_msgs::msg::UInt64 seq;
    seq.data = sequence_;
    seq_pub_->publish(seq);
  }

  agc_control::QosEventMonitor monitor_;
  std::unique_ptr<GroundCostmap> costmap_;
  Evidence::ConstSharedPtr last_geometry_;
  std::string last_hash_;
  uint64_t sequence_{0};
  rclcpp::Subscription<Evidence>::SharedPtr evidence_sub_;
  rclcpp::Publisher<Navigation>::SharedPtr navigation_pub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_pub_;
  rclcpp::Publisher<agc_msgs::msg::MapSourceStatus>::SharedPtr source_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr valid_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr hash_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt64>::SharedPtr seq_pub_;
};

}  // namespace agc_ground

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<agc_ground::GroundCostmapNode>());
  rclcpp::shutdown();
  return 0;
}
