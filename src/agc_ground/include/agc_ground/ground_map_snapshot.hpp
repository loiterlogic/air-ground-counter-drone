// 本拍自车遮挡核验。当前车体外的未知格继续使用地图原值（ADR-0063）。
#ifndef AGC_GROUND__GROUND_MAP_SNAPCAPTURE_HPP_
#define AGC_GROUND__GROUND_MAP_SNAPCAPTURE_HPP_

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
  static constexpr int64_t kOdomSkewNs = 100000000;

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
    // 车体外误差带（ADR-0063）：与生产端 `self_filter_margin_m` 同源，取两者较小值
    // —— 车体只认「两边都声称覆盖」的那部分，避免消费者放宽生产者的承诺。
    // `margin_m` 缺失/非有限/为负按 0 处理（旧消息兼容 = 仅车体）。
    const double margin =
      (std::isfinite(snapshot.margin_m) && snapshot.margin_m > 0.0) ? snapshot.margin_m : 0.0;
    const double band_corner = margin > 0.0 ? 0.0 : corner_extent;
    const double half_length = std::min(body.half_length, snapshot.half_length_m) + margin;
    const double half_width = std::min(body.half_width, snapshot.half_width_m) + margin;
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
      // **车心所在粗格一律清，其余粗格要求「车体 + 误差带」完全覆盖**（ADR-0063 修订）。
      //
      // 早先要求该粗格内**每个**自车细格都完整落在车体矩形内才清空；车体压在两个
      // 粗格交界时两个粗格都「只被覆盖一部分」→ 谁都不清 → 车心旁留一格 `-1`，
      // 起步门与提交门每拍都把它当成「没证明能停住」而拒绝（实测 `sparse_map`：
      // 车心 (-22.86,-2.90)、未知格 (-23.0,-3.0) 只差 0.15 m，连拒 4 次 × 4.6 s）。
      //
      // 现在分两档：车心格无条件清（车就在这格上，格内车体外的部分是环境未知，
      // 不该由自车证据否决）；非车心格保持原口径，避免把车蹭到的邻格整格清空。
      // 车心条件同时保留「车体已经驶离 → 恢复原图判定」的语义。
      //
      // 安全性来自**上游**：`coarse_indices` 只收「格内每个子格都是自由、本次观测到
      // 的自车格，或（仅车心格）车体外的环境未知」，且 `filterGroundSnapshot` 已剔除
      // 原图非未知、落在风险带内、以及两次地图发布之间收到外部障碍点的格。真有障碍
      // 它根本进不了这个列表。
      const bool center_in_cell =
        body.x >= coarse_x && body.x < coarse_x + raw.info.resolution &&
        body.y >= coarse_y && body.y < coarse_y + raw.info.resolution;
      bool touched = center_in_cell;
      if (!touched) {
        touched = true;
        for (int child = 0; child < child_count; ++child) {
          if ((mask & (uint64_t{1} << child)) == 0) {continue;}
          const double dx = coarse_x + (child % factor + 0.5) * fine_resolution - body.x;
          const double dy = coarse_y + (child / factor + 0.5) * fine_resolution - body.y;
          const double u = dx * cosine + dy * sine;
          const double v = -dx * sine + dy * cosine;
          if (!std::isfinite(u) || !std::isfinite(v) ||
            std::fabs(u) + band_corner > half_length ||
            std::fabs(v) + band_corner > half_width)
          {
            touched = false;
            break;
          }
        }
      }
      if (touched) {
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
    return map_ns >= 0 && map_ns <= now_ns && source_ns >= 0 && source_ns <= now_ns &&
           observation_ns >= 0 && observation_ns <= now_ns &&
           body_ns + kOdomSkewNs >= source_ns && body_ns <= now_ns;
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
           (&embedded == &raw || embedded.data == raw.data);
  }

  std::vector<int8_t> cells_;
};

}  // namespace agc_ground

#endif  // AGC_GROUND__GROUND_MAP_SNAPCAPTURE_HPP_
