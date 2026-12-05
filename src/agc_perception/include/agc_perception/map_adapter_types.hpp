// map_adapter_types —— map_adapter 纯核的零 ROS 输入/输出与配置类型（ADR-0035 / ADR-0064）。
#ifndef AGC_PERCEPTION__MAP_ADAPTER_TYPES_HPP_
#define AGC_PERCEPTION__MAP_ADAPTER_TYPES_HPP_

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <limits>
#include <optional>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "agc_perception/camera_geometry.hpp"

#include "agc_control/map_content_identity.hpp"

namespace agc_perception
{

constexpr char kCameraObstacleCandidate = 1;
constexpr char kCameraSelfOcclusion = 2;

struct Point3
{
  double x{0.0};
  double y{0.0};
  double z{0.0};
};

constexpr char kOverheadSourceId[] = "nadir_projection";
constexpr char kGroundNearfieldSourceId[] = "car_lidar";
enum class ObstacleSourceRole {kOverhead, kGroundNearfield};

// Prepared fine-grid evidence. The producers rasterize free rays differently: the
// overhead stream contributes measured ground endpoints, the LiDAR a low ray segment.
struct ObstacleEvidencePatch
{
  const char * source_id;
  ObstacleSourceRole role;
  double stamp_s;
  std::vector<size_t> hits;
  std::vector<size_t> free_rays;
  std::vector<char> self_occlusion_mask;
};

struct FootprintFrameInput
{
  bool frame_ok{true};
  double stamp_s{0.0};
  int64_t stamp_ns{0};
  bool is_depth{false};
  CamPose camera_pose;
  std::optional<CamPose> car_pose;
  Point3 observer_origin{
    std::numeric_limits<double>::quiet_NaN(),
    std::numeric_limits<double>::quiet_NaN(),
    std::numeric_limits<double>::quiet_NaN()};
  std::vector<Point3> points;
  std::vector<uint8_t> point_class;
  std::vector<std::string> point_instance_id;
  std::vector<float> point_cov_xx;
  std::vector<float> point_cov_xy;
  std::vector<float> point_cov_yy;
  std::vector<Point3> self_occlusion_points;
};

struct LidarScanInput
{
  double stamp_s{0.0};
  CamPose world_from_lidar;
  CamPose body_from_lidar;
  double base_world_z{0.0};
  std::vector<Point3> points;
};

enum class MapSourceMode : uint8_t
{
  kInvalid = 0,
  kCamOnly = 1,
  kLidarOnly = 2,
  kFull = 3,
};

struct DualSourceStatus
{
  bool cam_valid{false};
  bool lidar_valid{false};
  double cam_age_s{-1.0};
  double lidar_age_s{-1.0};
  uint8_t mode{0};
};

struct GroundSnapshotOutput
{
  int64_t odom_stamp_ns{0};
  int64_t observation_stamp_ns{0};
  double half_length_m{0.0};
  double half_width_m{0.0};
  double margin_m{0.0};
  uint8_t fine_factor{1};
  std::vector<uint32_t> coarse_indices;
  std::vector<uint32_t> external_candidates;
  std::vector<uint64_t> self_masks;
};

struct PlanningGridOutput
{
  bool valid{false};
  std::vector<int8_t> data;
  int width{0};
  int height{0};
  double resolution{0.0};
  double origin_x{0.0};
  double origin_y{0.0};
  long occupied{0};
  std::string hash;
};

struct CellMetaOutput
{
  int width{0};
  int height{0};
  double resolution{0.0};
  double origin_x{0.0};
  double origin_y{0.0};
  std::vector<float> occupancy_ratio;
  std::vector<float> confidence;
  std::vector<float> last_seen_s;
  std::vector<int32_t> source_instance_id;
  std::vector<uint8_t> fully_visible;
  std::vector<uint8_t> evidence_sources;
  std::vector<int32_t> visible_instance_id;
};

struct RebuildDiag
{
  long occ_now{0};
  long d_up{0};
  long d_down{0};
  long occ_logodds{-1};
  long lo_up{0};
  long lo_down{0};
  long inst_added{0};
  long inst_up{0};
  long inst_down{0};
  long footprint_hits{0};
  long footprint_points{0};
  long footprint_dups{0};
  long carve_cells{0};
  double carve_ratio{0.0};
  size_t evidence_count{0};
  long last_rays_hit{0};
  long last_rays_edge{0};
  long last_shadow_skipped{0};
  double last_cam_h{0.0};
  double last_fp_half_x{0.0};
  double last_fp_half_y{0.0};
  double last_trusted_r{0.0};
  long hit_rejected{0};
  long hit_weak_cells{0};
  long hit_skipped_frames{0};
  long implausible_fp_frames{0};
  long evidence_frames{0};
  long self_rejected{0};
  long frames_with_cov{0};
  long sigma_rejected_cells{0};
  long instance_tracked{0};
  long instance_confirmed{0};
  size_t diag_add_blocks{0};
  int diag_add_span_i{0};
  int diag_add_span_j{0};
  size_t diag_rm_blocks{0};
  int diag_rm_span_i{0};
  int diag_rm_span_j{0};
};

struct MapTickOutput
{
  bool clock_moved_backward{false};
  double previous_tick_s{-1.0};
  bool geometry_ok{false};
  bool grid_valid{false};
  bool changed{false};
  bool valid{false};
  bool has_evidence{false};
  bool has_cell_meta{false};
  DualSourceStatus source_status;
  RebuildDiag diag;
  std::string error_message;
};

struct MapAdapterConfig
{
  std::string world_frame{"agc_world"};
  std::string obstacle_source{"config"};
  std::string scenario_version;
  double source_max_age_s{1.0};
  std::vector<std::string> obstacle_sources{kOverheadSourceId, kGroundNearfieldSourceId};
  int camera_max_points{1500000};  // 1152² supported, including classification/occlusion points

  bool sourceEnabled(const char * id) const
  {
    return std::find(obstacle_sources.begin(), obstacle_sources.end(), id) != obstacle_sources.end();
  }

  std::string resolvedObstacleSourceTag() const
  {
    if (obstacle_source != "nadir_depth_car_lidar") {return obstacle_source;}
    const bool cam = sourceEnabled(kOverheadSourceId);
    const bool lidar = sourceEnabled(kGroundNearfieldSourceId);
    if (cam && lidar) {return "nadir_depth_car_lidar";}
    if (lidar) {return "car_lidar_only";}
    if (cam) {return "nadir_depth_only";}
    return obstacle_source;
  }

  bool cameraFrameSizeOk(size_t points, size_t self_points) const
  {
    const auto limit = static_cast<size_t>(camera_max_points);
    return points <= limit && self_points <= limit - points;
  }

  // 地图几何（来自 world_geometry.yaml 或离线测试注入）
  double resolution{0.5};
  double size_x{0.0};
  double size_y{0.0};
  double origin_x{0.0};
  double origin_y{0.0};
  double perception_resolution{0.25};

  // 实例层
  bool instances_enabled{true};
  int instance_confirm_hits{2};
  int instance_expire_misses{3};
  double instance_associate_gate_m{1.5};
  int instance_track_points{50};

  // 规划风险与膨胀
  double sigma_reject_ratio{0.5};

  // 自车遮挡过滤（ADR-0063）
  bool self_filter_enabled{true};
  double self_filter_half_length_m{0.5037};
  double self_filter_half_width_m{0.28545};
  double self_filter_margin_m{0.3536};
  double self_filter_odom_max_age_s{0.5};

  // Log-odds 累积与空间/深度支持（ADR-0035）
  double log_odds_p_hit{0.70};
  double log_odds_p_miss{0.25};
  double log_odds_occ_thr{0.60};
  double log_odds_p_decay{0.48};
  int publish_deadband{5};
  bool decay_inside_footprint_only{true};
  double stale_after_s{3.0};
  double occupied_expire_s{3.0};
  double unknown_floor_p{0.22};
  double min_hit_area_m2{0.0084};
  double max_hit_z_spread_m{1.5};
  double depth_mad_k{3.0};
  double depth_consistency_floor_m{0.30};
  int min_hits_for_occupied{2};
  double occluder_min_confidence{0.60};
  bool carve_enabled{true};
  double carve_max_range_m{0.0};

  // 车载 3D LiDAR 双源（ADR-0064）
  double lidar_source_max_age_s{0.5};
  double lidar_free_hold_s{15.0};
  int lidar_max_points{5760};
  double lidar_h_min_m{0.15};
  double lidar_h_top_m{0.623};
  int lidar_min_hits_for_occupied{2};

  void validateOrThrow(bool map_file_missing = false) const
  {
    const std::set<std::string> unique(obstacle_sources.begin(), obstacle_sources.end());
    if (unique.empty() || unique.size() != obstacle_sources.size() ||
      std::any_of(unique.begin(), unique.end(), [](const auto & id) {
        return id != kOverheadSourceId && id != kGroundNearfieldSourceId;
      }))
    {
      throw std::invalid_argument("obstacle_sources requires unique nadir_projection and/or car_lidar");
    }
    if (!(source_max_age_s > 0.0 && std::isfinite(source_max_age_s)) ||
      !(camera_max_points > 0 && camera_max_points <= 2000000))
    {
      throw std::invalid_argument("invalid camera source freshness or frame size limit");
    }
    std::ostringstream bad;
    if (map_file_missing) {bad << "map_file 未设置 ";}
    if (!std::isfinite(resolution) || resolution <= 0.0) {bad << "resolution=" << resolution << " ";}
    if (!std::isfinite(size_x) || size_x <= 0.0) {bad << "size_x=" << size_x << " ";}
    if (!std::isfinite(size_y) || size_y <= 0.0) {bad << "size_y=" << size_y << " ";}
    if (!std::isfinite(origin_x)) {bad << "origin_x=" << origin_x << " ";}
    if (!std::isfinite(origin_y)) {bad << "origin_y=" << origin_y << " ";}
    if (std::isfinite(resolution) && resolution > 0.0 &&
      std::isfinite(perception_resolution) && perception_resolution > 0.0)
    {
      const double ratio = resolution / perception_resolution;
      const int f = static_cast<int>(std::lround(ratio));
      if (f < 1 || std::fabs(ratio - static_cast<double>(f)) > 1e-6) {
        bad << "perception_resolution=" << perception_resolution
            << " 不是 resolution=" << resolution << " 的整数分之一 ";
      }
    }
    if (!bad.str().empty()) {
      throw std::runtime_error(
        "map_adapter 非法配置（拒绝启动，非静默以默认值运行）：" + bad.str() +
        "；要求 resolution/size_x/size_y > 0 且有限，origin 有限。");
    }
    if (!(min_hit_area_m2 > 0.0 && min_hit_area_m2 <= 1.0)) {
      throw std::invalid_argument("invalid camera minimum hit area");
    }
    if (!(lidar_max_points > 0 &&
      lidar_h_min_m > 0.0 && lidar_h_min_m < 0.30 &&
      lidar_h_top_m >= lidar_h_min_m && lidar_h_top_m <= 1.0 &&
      lidar_source_max_age_s > 0.0 && lidar_source_max_age_s <= 1.0 &&
      lidar_free_hold_s > 0.0 && lidar_free_hold_s <= 30.0 &&
      lidar_min_hits_for_occupied >= 2))
    {
      throw std::invalid_argument("invalid lidar map parameters");
    }
  }
};

// FNV-1a 64 位字节哈希（对 int8_t 字节序列），输出 16 进制串。
using agc_control::contentIdentityHash;
using agc_control::hashBytes;

inline size_t touchedBlocks(
  const std::vector<size_t> & cells, int width, int * span_i, int * span_j)
{
  if (span_i != nullptr) {*span_i = 0;}
  if (span_j != nullptr) {*span_j = 0;}
  if (cells.empty() || width <= 0) {return 0;}
  constexpr int kBlock = 5;
  std::set<std::pair<int, int>> blocks;
  int i0 = std::numeric_limits<int>::max(), i1 = -1;
  int j0 = std::numeric_limits<int>::max(), j1 = -1;
  for (size_t idx : cells) {
    const int i = static_cast<int>(idx % static_cast<size_t>(width));
    const int j = static_cast<int>(idx / static_cast<size_t>(width));
    blocks.emplace(i / kBlock, j / kBlock);
    i0 = std::min(i0, i); i1 = std::max(i1, i);
    j0 = std::min(j0, j); j1 = std::max(j1, j);
  }
  if (span_i != nullptr) {*span_i = i1 - i0 + 1;}
  if (span_j != nullptr) {*span_j = j1 - j0 + 1;}
  return blocks.size();
}

inline double binRobustZ(std::vector<double> & zs, double fallback)
{
  if (zs.empty()) {return fallback;}
  const size_t mid = zs.size() / 2;
  std::nth_element(zs.begin(), zs.begin() + static_cast<std::ptrdiff_t>(mid), zs.end());
  return zs[mid];
}

}  // namespace agc_perception

#endif  // AGC_PERCEPTION__MAP_ADAPTER_TYPES_HPP_
