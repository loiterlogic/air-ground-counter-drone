// 本拍自车遮挡核验。当前车体外的未知格继续使用地图原值（ADR-0063）。
#ifndef AGC_GROUND__GROUND_MAP_SNAPSHOT_HPP_
#define AGC_GROUND__GROUND_MAP_SNAPSHOT_HPP_

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string_view>
#include <vector>

#include <agc_msgs/msg/ground_map_snapshot.hpp>
#include <geometry_msgs/msg/quaternion.hpp>

namespace agc_ground
{

inline double groundYaw(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

inline bool validGroundOrientation(const geometry_msgs::msg::Quaternion & q)
{
  const double norm = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
  return std::isfinite(norm) && std::fabs(norm - 1.0) <= 1e-2;
}

struct GroundMapFootprint
{
  double x;
  double y;
  double yaw;
  double half_length;
  double half_width;
  builtin_interfaces::msg::Time stamp;
  std::string_view frame;
};

class GroundMapSnapshotView
{
public:
  using Snapshot = agc_msgs::msg::GroundMapSnapshot;

  // 仅为本次搜索或安全判定提供私有栅格。结果在下一次 cells() 调用时失效。
  const int8_t * cells(
    const nav_msgs::msg::OccupancyGrid & raw, const Snapshot * snapshot,
    const GroundMapFootprint & body, int64_t now_ns)
  {
    if (!snapshot || snapshot->coarse_indices.empty() ||
      !freshPair(raw, *snapshot, body, now_ns))
    {
      return raw.data.data();
    }
    return verifiedCells(raw, *snapshot, body);
  }

  static bool fresh(const Snapshot & snapshot, const GroundMapFootprint & body, int64_t now_ns)
  {
    return orderedStamps(snapshot, body, now_ns) &&
           now_ns - stampNs(snapshot.odom_stamp) <= kMaxAgeNs &&
           now_ns - stampNs(snapshot.observation_stamp) <= kMaxAgeNs &&
           now_ns - stampNs(body.stamp) <= kMaxAgeNs;
  }

  static bool freshPair(
    const nav_msgs::msg::OccupancyGrid & raw, const Snapshot & snapshot,
    const GroundMapFootprint & body, int64_t now_ns)
  {
    return fresh(snapshot, body, now_ns) && matches(raw, snapshot.map, body);
  }

private:
  static constexpr int64_t kMaxAgeNs = 500000000;

  const int8_t * verifiedCells(
    const nav_msgs::msg::OccupancyGrid & raw, const Snapshot & snapshot,
    const GroundMapFootprint & body)
  {
    const int8_t * original = raw.data.data();

    const int factor = snapshot.fine_factor;
    if (factor < 1 || factor > 8 ||
      snapshot.coarse_indices.size() != snapshot.self_masks.size() ||
      !validHalfSize(snapshot.half_length_m) || !validHalfSize(snapshot.half_width_m) ||
      !validHalfSize(body.half_length) || !validHalfSize(body.half_width) ||
      !std::isfinite(body.x) || !std::isfinite(body.y) || !std::isfinite(body.yaw))
    {
      return original;
    }

    const int child_count = factor * factor;
    const double fine_resolution = raw.info.resolution / static_cast<double>(factor);
    const double cosine = std::cos(body.yaw);
    const double sine = std::sin(body.yaw);
    // 细格正方形四角在车体系两轴上的最大偏移相同。
    const double corner_extent = fine_resolution * 0.5 * (std::fabs(cosine) + std::fabs(sine));
    const double half_length = std::min(body.half_length, snapshot.half_length_m);
    const double half_width = std::min(body.half_width, snapshot.half_width_m);
    bool copied = false;
    for (size_t i = 0; i < snapshot.coarse_indices.size(); ++i) {
      const size_t index = snapshot.coarse_indices[i];
      const uint64_t mask = snapshot.self_masks[i];
      if (index >= raw.data.size() || mask == 0 ||
        (child_count < 64 && (mask >> child_count) != 0))
      {
        return original;
      }
      if (raw.data[index] != -1) {continue;}

      const double coarse_x = raw.info.origin.position.x +
        static_cast<double>(index % raw.info.width) * raw.info.resolution;
      const double coarse_y = raw.info.origin.position.y +
        static_cast<double>(index / raw.info.width) * raw.info.resolution;
      bool contained = true;
      for (int child = 0; child < child_count; ++child) {
        if ((mask & (uint64_t{1} << child)) == 0) {continue;}
        const double dx = coarse_x + (child % factor + 0.5) * fine_resolution - body.x;
        const double dy = coarse_y + (child / factor + 0.5) * fine_resolution - body.y;
        const double u = dx * cosine + dy * sine;
        const double v = -dx * sine + dy * cosine;
        if (!std::isfinite(u) || !std::isfinite(v) ||
          std::fabs(u) + corner_extent > half_length ||
          std::fabs(v) + corner_extent > half_width)
        {
          contained = false;
          break;
        }
      }
      if (contained) {
        if (!copied) {
          cells_ = raw.data;
          copied = true;
        }
        cells_[index] = 0;
      }
    }
    return copied ? cells_.data() : original;
  }

  static bool orderedStamps(
    const Snapshot & snapshot, const GroundMapFootprint & body, int64_t now_ns)
  {
    const int64_t map_ns = stampNs(snapshot.map.header.stamp);
    const int64_t source_ns = stampNs(snapshot.odom_stamp);
    const int64_t observation_ns = stampNs(snapshot.observation_stamp);
    const int64_t body_ns = stampNs(body.stamp);
    return map_ns >= 0 && map_ns <= now_ns && source_ns >= 0 &&
           observation_ns >= 0 && observation_ns <= now_ns && body_ns >= source_ns &&
           body_ns <= now_ns;
  }

  static int64_t stampNs(const builtin_interfaces::msg::Time & stamp)
  {
    if (stamp.sec < 0 || stamp.nanosec >= 1000000000) {return -1;}
    return static_cast<int64_t>(stamp.sec) * 1000000000 + stamp.nanosec;
  }

  static bool validHalfSize(double size)
  {
    return std::isfinite(size) && size > 0.0;
  }

  static bool matches(
    const nav_msgs::msg::OccupancyGrid & raw, const nav_msgs::msg::OccupancyGrid & embedded,
    const GroundMapFootprint & body)
  {
    const auto & info = raw.info;
    const auto & origin = info.origin;
    return !raw.header.frame_id.empty() && raw.header.frame_id == body.frame &&
           raw.header == embedded.header && info == embedded.info &&
           info.width > 0 && info.height > 0 && validHalfSize(info.resolution) &&
           std::isfinite(origin.position.x) && std::isfinite(origin.position.y) &&
           origin.orientation.x == 0.0 && origin.orientation.y == 0.0 &&
           origin.orientation.z == 0.0 && std::fabs(origin.orientation.w) == 1.0 &&
           static_cast<uint64_t>(info.width) * info.height == raw.data.size() &&
           embedded.data == raw.data;
  }

  std::vector<int8_t> cells_;
};

}  // namespace agc_ground

#endif  // AGC_GROUND__GROUND_MAP_SNAPSHOT_HPP_
