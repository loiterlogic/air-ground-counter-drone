#ifndef AGC_GROUND__LIDAR_SAFETY_FILTER_HPP_
#define AGC_GROUND__LIDAR_SAFETY_FILTER_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <deque>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "agc_ground/cbf_safety_filter.hpp"
#include "agc_ground/directional_braking_envelope.hpp"
#include "agc_ground/safety_policy.hpp"

namespace agc_ground
{

enum class MapSourceMode : uint8_t
{
  kInvalid = 0,
  kCamOnly = 1,
  kLidarOnly = 2,
  kFull = 3,
};

struct MapSourceStatusRecord
{
  int64_t stamp_ns{0};
  bool frame_ok{false};
  bool cam_valid{false};
  bool lidar_valid{false};
  double cam_age_s{-1.0};
  double lidar_age_s{-1.0};
  uint8_t mode{0};
  double cam_max_age_s{1.0};
  double lidar_max_age_s{0.5};
};

struct LidarWorldFrame
{
  using Points = std::vector<std::array<double, 2>>;
  double stamp{0.0};
  Points points;
  // Optional conservative radius (m) when points were voxel-deduplicated on ingest.
  // Zero for exact raw point clouds (e.g. offline golden replay).
  double voxel_radius_m{0.0};
  // Visibility from the acquisition origin, measured before obstacle-only filtering.
  Point2 sensor_origin{};
  double visible_radius_m{0.0};
  // Optional 72-sector world-frame polar visibility profile (populated when directional
  // envelope is enabled; absent in legacy traces, which fall back to uniform visible_radius_m).
  std::optional<std::array<double, PolarFreeProfile::kSectors>> visible_sector_radii_m{};
};

enum class BrakingEnvelopeMode : uint8_t
{
  kIsotropic = 0,
  kDirectional = 1,
};

inline const char * toString(BrakingEnvelopeMode mode)
{
  switch (mode) {
    case BrakingEnvelopeMode::kIsotropic: return "isotropic";
    case BrakingEnvelopeMode::kDirectional: return "directional";
  }
  return "unknown";
}

inline std::optional<BrakingEnvelopeMode> parseBrakingEnvelopeMode(const std::string & value)
{
  if (value == "isotropic") {return BrakingEnvelopeMode::kIsotropic;}
  if (value == "directional") {return BrakingEnvelopeMode::kDirectional;}
  return std::nullopt;
}

struct BrakingEnvelopeConfig
{
  bool enabled{false};
  BrakingEnvelopeMode mode{BrakingEnvelopeMode::kIsotropic};
  double period_s{0.05};
  double margin_m{0.20};
  double obstacle_speed_mps{0.0};
  // Velocity tracking overshoot bound eps_v (m/s) deducted from one-step release gate v_hold
  // to form command cap v_cmd = max(0, v_hold - eps_v). Shared by isotropic and directional modes;
  // 0.0 preserves bit-exact legacy single-threshold behavior.
  double tracking_speed_error_mps{0.0};
  // Passive-safety rear half-plane clip for dynamic u*T_stop expansion in directional mode.
  bool rear_passive_clip{true};
  // Legacy safety traces use sector-only map containment.
  bool refine_map_cells{true};

  bool valid() const
  {
    const bool mode_ok =
      mode == BrakingEnvelopeMode::kIsotropic || mode == BrakingEnvelopeMode::kDirectional;
    return mode_ok && std::isfinite(period_s) && period_s > 0.0 && margin_m > 0.0 &&
           std::isfinite(tracking_speed_error_mps) && tracking_speed_error_mps >= 0.0 &&
           BrakingEnvelope{0.0, 1.0, margin_m, obstacle_speed_mps}.valid();
  }
};

enum class SafetyMode : uint8_t
{
  kLegacy = 0,
  kFixed = 1,
  kEnvelopeIsotropic = 2,
  kEnvelopeDirectional = 3,
  kCbfQp = 4,
};

inline const char * toString(SafetyMode mode)
{
  switch (mode) {
    case SafetyMode::kLegacy: return "legacy";
    case SafetyMode::kFixed: return "fixed";
    case SafetyMode::kEnvelopeIsotropic: return "envelope_isotropic";
    case SafetyMode::kEnvelopeDirectional: return "envelope_directional";
    case SafetyMode::kCbfQp: return "cbf_qp";
  }
  return "unknown";
}

inline std::optional<SafetyMode> parseSafetyMode(const std::string & value)
{
  if (value == "legacy") {return SafetyMode::kLegacy;}
  if (value == "fixed") {return SafetyMode::kFixed;}
  if (value == "envelope_isotropic") {return SafetyMode::kEnvelopeIsotropic;}
  if (value == "envelope_directional") {return SafetyMode::kEnvelopeDirectional;}
  if (value == "cbf_qp") {return SafetyMode::kCbfQp;}
  return std::nullopt;
}

struct DualSourceSafetyConfig
{
  SafetyMode safety_mode{SafetyMode::kLegacy};
  double lidar_max_age_s{0.3};
  double lidar_memory_s{2.0};
  double lidar_stale_cap_mps{0.8};
  double camera_stale_cap_mps{1.0};
  double lidar_sweep_margin_m{0.10};
  double map_publish_window_s{0.6};
  double goal_max_age_s{3.0};
  double lidar_voxel_size_m{0.05};
  bool lidar_ray_clear_enabled{true};
  double lidar_ray_clear_blind_min_m{1.8};
  double lidar_ray_clear_margin_m{0.15};
  bool expect_overhead_source{true};
  bool expect_lidar_source{true};
  BrakingEnvelopeConfig braking_envelope;
  CbfSafetyConfig cbf;
  bool simulation_skip_map_release{false};
  bool simulation_skip_lidar_veto{false};
};

inline SafetyMode effectiveSafetyMode(const DualSourceSafetyConfig & cfg)
{
  if (cfg.safety_mode != SafetyMode::kLegacy) {return cfg.safety_mode;}
  if (!cfg.braking_envelope.enabled) {return SafetyMode::kFixed;}
  return (cfg.braking_envelope.mode == BrakingEnvelopeMode::kDirectional) ?
         SafetyMode::kEnvelopeDirectional : SafetyMode::kEnvelopeIsotropic;
}

inline bool usesBrakingEnvelope(const DualSourceSafetyConfig & cfg)
{
  const SafetyMode mode = effectiveSafetyMode(cfg);
  return mode == SafetyMode::kEnvelopeIsotropic || mode == SafetyMode::kEnvelopeDirectional;
}

inline BrakingEnvelopeMode effectiveBrakingEnvelopeMode(const DualSourceSafetyConfig & cfg)
{
  return (effectiveSafetyMode(cfg) == SafetyMode::kEnvelopeDirectional) ?
         BrakingEnvelopeMode::kDirectional : BrakingEnvelopeMode::kIsotropic;
}

struct DualSourceSafetyInputs
{
  int64_t map_stamp_ns{0};
  double last_lidar_stamp_s{-1.0};
  double lidar_rx_age_s{0.0};
  bool goal_valid{false};
  double goal_update_s{-1.0};
};

struct DualSourceSafetyResult
{
  MapSourceMode effective_mode{MapSourceMode::kInvalid};
  bool lidar_stale{true};
  bool cam_degraded{false};
  double effective_radius_m{-1.0};
  // Admissible command speed cap v_cmd = max(0, v_hold - eps_v).
  double envelope_speed_mps{-1.0};
  // One-step forward-invariance release gate v_hold (evaluated at tau_stop + period_s).
  double envelope_release_speed_mps{-1.0};
  // Immediate-braking safety invariant v_stop (evaluated at tau_stop, without +period_s).
  double envelope_stop_speed_mps{-1.0};
  bool envelope_current_hold_safe{true};
  double envelope_yaw_cap_radps{-1.0};
  double envelope_release_yaw_radps{-1.0};
  double envelope_stop_yaw_radps{-1.0};
};

struct LidarSafetyParams
{
  double half_length_m{0.5037};
  double half_width_m{0.28545};
  double margin_m{0.10};
  double h_min_m{0.15};
  double h_top_m{0.60};
  double h_margin_m{0.05};
};

inline bool lidarPointBlocks(double x, double y, double z, const LidarSafetyParams & p)
{
  if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {return false;}
  const double m = std::max(0.0, p.margin_m);
  if (std::fabs(x) <= std::max(0.0, p.half_length_m) + m &&
    std::fabs(y) <= std::max(0.0, p.half_width_m) + m)
  {
    return false;
  }
  const double lo = std::min(p.h_min_m, p.h_top_m);
  const double hi = std::max(p.h_min_m, p.h_top_m) + std::max(0.0, p.h_margin_m);
  return z >= lo && z <= hi;
}

// Bound the all-direction visibility needed by a disk over-approximation of the stop sweep.
// Low returns establish reach, the nearest obstacle bounds it, and unobserved sectors are unknown.
class LidarVisibility
{
public:
  void observe(double x, double y, double z, bool blocks, const LidarSafetyParams & p)
  {
    const double range = std::hypot(x, y);
    if (!(range > 0.0) || !std::isfinite(range) || !std::isfinite(z)) {return;}
    constexpr double pi = 3.14159265358979323846;
    const auto sector = static_cast<size_t>((std::atan2(y, x) + pi) * kSectors / (2.0 * pi)) %
      kSectors;
    if (blocks) {
      auto & near = nearest_hit_[sector];
      near = near > 0.0 ? std::min(near, range) : range;
    } else if (z >= -0.25 && z < p.h_min_m) {
      reach_[sector] = std::max(reach_[sector], range);
    }
  }

  static constexpr size_t kSectors = PolarFreeProfile::kSectors;

  std::array<double, kSectors> sectorRadii() const
  {
    std::array<double, kSectors> out{};
    for (size_t i = 0; i < kSectors; ++i) {
      const double hit = nearest_hit_[i];
      const double reach = reach_[i];
      // An obstacle return also establishes the visibility of its incident ray.
      double sector_radius = hit;
      if (reach > 0.0) {sector_radius = hit > 0.0 ? std::min(reach, hit) : reach;}
      out[i] = sector_radius;
    }
    return out;
  }

  double radius() const
  {
    double result = std::numeric_limits<double>::infinity();
    for (double sector_radius : sectorRadii()) {
      result = std::min(result, sector_radius);
    }
    return result;
  }

private:
  std::array<double, kSectors> nearest_hit_{};
  std::array<double, kSectors> reach_{};
};

inline double verifiedMapRadius(
  const MapView & map, const BodyState & body, const SafetyParams & p,
  bool include_inscribed_99 = true)
{
  const double r = map.resolution;
  const double x = body.x - map.origin_x;
  const double y = body.y - map.origin_y;
  const double width = map.width * r, height = map.height * r;
  if (!map.data || !(std::isfinite(r) && r > 0.0) ||
    !(x >= 0.0 && x < width && y >= 0.0 && y < height)) {return 0.0;}

  double radius = std::min({p.d_safety, x, y, width - x, height - y});
  const int x0 = static_cast<int>(std::max(0.0, std::floor((x - radius) / r)));
  const int y0 = static_cast<int>(std::max(0.0, std::floor((y - radius) / r)));
  const int x1 = static_cast<int>(std::min(map.width - 1.0, std::floor((x + radius) / r)));
  const int y1 = static_cast<int>(std::min(map.height - 1.0, std::floor((y + radius) / r)));
  if (static_cast<int64_t>(x1 - x0 + 1) * (y1 - y0 + 1) > p.sweep_cell_limit) {return 0.0;}
  for (int gy = y0; gy <= y1; ++gy) {
    const double dy = std::max({gy * r - y, y - (gy + 1) * r, 0.0});
    const auto row = static_cast<size_t>(gy) * static_cast<size_t>(map.width);
    for (int gx = x0; gx <= x1; ++gx) {
      const int val = static_cast<int>(map.data[row + static_cast<size_t>(gx)]);
      const bool blocks = include_inscribed_99 ?
        (classifyCellRisk(val) == CellRisk::kBlocked || classifyCellRisk(val) == CellRisk::kUnknown) :
        isPhysicalMapObstacleOrUnknown(val);
      if (!blocks) {continue;}
      const double dx = std::max({gx * r - x, x - (gx + 1) * r, 0.0});
      radius = std::min(radius, std::hypot(dx, dy));
    }
  }
  return radius;
}

// Match the map sweep's pose family; inflate by the maximum inter-sample motion.
inline bool lidarSweptPoint(double x, double y, double v, double w, double distance,
  double stop_time, double half_length, double half_width, double margin, int steps)
{
  const double angle = w * stop_time;
  const double travel = std::copysign(distance, v);
  const int n = std::max(1, steps);
  const double band = margin + (distance + std::abs(angle) *
    (distance + std::hypot(half_length, half_width))) / n;
  if (std::hypot(x, y) > distance + std::hypot(half_length, half_width) + 2.0 * band) {return false;}
  for (int i = 0; i <= n; ++i) {
    const double f = static_cast<double>(i) / n;
    const double c = std::cos(angle * f), s = std::sin(angle * f);
    if (std::abs(c * x + s * y - travel * f) <= half_length + band &&
      std::abs(-s * x + c * y) <= half_width + band) {return true;}
  }
  return false;
}

// Reusable generation-stamped hash table for O(N) 2D voxel deduplication on LiDAR ingest.
struct LidarVoxelDedupWorkspace
{
  static constexpr size_t kTableSize = 32768;  // power of two, > 2x 15,840 points
  static constexpr size_t kTableMask = kTableSize - 1;
  std::vector<uint64_t> keys;
  std::vector<uint32_t> gens;
  uint32_t cur_gen{0};

  void nextGeneration()
  {
    if (keys.size() != kTableSize) {
      keys.assign(kTableSize, 0);
      gens.assign(kTableSize, 0);
      cur_gen = 1;
      return;
    }
    if (++cur_gen == 0) {
      std::fill(gens.begin(), gens.end(), 0);
      cur_gen = 1;
    }
  }

  static inline uint64_t packCell(int32_t ix, int32_t iy)
  {
    return (static_cast<uint64_t>(static_cast<uint32_t>(ix)) << 32) |
           static_cast<uint64_t>(static_cast<uint32_t>(iy));
  }

  static inline size_t hashKey(uint64_t k)
  {
    k ^= k >> 33;
    k *= 0xff51afd7ed558ccdULL;
    k ^= k >> 33;
    return static_cast<size_t>(k) & kTableMask;
  }

  // Returns true if cell (ix, iy) was newly inserted in the current generation.
  bool tryInsert(int32_t ix, int32_t iy)
  {
    const uint64_t key = packCell(ix, iy);
    size_t slot = hashKey(key);
    for (size_t probe = 0; probe < kTableSize; ++probe) {
      if (gens[slot] != cur_gen) {
        gens[slot] = cur_gen;
        keys[slot] = key;
        return true;
      }
      if (keys[slot] == key) {return false;}
      slot = (slot + 1) & kTableMask;
    }
    // Table unexpectedly saturated: fall back to keeping the point conservatively.
    return true;
  }
};

// Deduplicates world-frame 2D obstacle points into voxel cell centers and sets
// conservative voxel_radius_m = 0.5 * sqrt(2) * voxel_size_m so no raw point can be missed.
inline void deduplicateLidarWorldFrame(
  LidarWorldFrame & frame, double voxel_size_m, LidarVoxelDedupWorkspace & ws)
{
  if (!(voxel_size_m > 0.0) || !std::isfinite(voxel_size_m) || frame.points.empty()) {
    frame.voxel_radius_m = 0.0;
    return;
  }
  const double inv = 1.0 / voxel_size_m;
  ws.nextGeneration();
  size_t write_idx = 0;
  for (size_t i = 0; i < frame.points.size(); ++i) {
    const double wx = frame.points[i][0];
    const double wy = frame.points[i][1];
    if (!std::isfinite(wx) || !std::isfinite(wy)) {continue;}
    const int32_t ix = static_cast<int32_t>(std::floor(wx * inv));
    const int32_t iy = static_cast<int32_t>(std::floor(wy * inv));
    if (ws.tryInsert(ix, iy)) {
      frame.points[write_idx++] = {
        (static_cast<double>(ix) + 0.5) * voxel_size_m,
        (static_cast<double>(iy) + 0.5) * voxel_size_m};
    }
  }
  frame.points.resize(write_idx);
  frame.voxel_radius_m = 0.5 * std::sqrt(2.0) * voxel_size_m;
}

// Keep at most one discarded point buffer without changing which frames are retained.
inline void discardOldestLidarFrame(
  std::deque<LidarWorldFrame> & frames, LidarWorldFrame::Points * recycled_points)
{
  if (recycled_points && frames.front().points.capacity() > recycled_points->capacity()) {
    recycled_points->swap(frames.front().points);
    recycled_points->clear();
  }
  frames.pop_front();
}

// 1D polar-azimuth free-ray depth envelope for clearing stale dynamic-obstacle
// points in rolling LiDAR memory while strictly preserving blind-ring and occluded points.
struct LidarRayClearEnvelope
{
  static constexpr int kBins = 360;
  static constexpr double kTwoPi = 6.28318530717958647692;
  static constexpr double kPi = 3.14159265358979323846;

  std::array<double, kBins> min_obs_r{};
  std::array<double, kBins> max_free_r{};
  std::array<double, kBins> r_clear{};

  LidarRayClearEnvelope() {reset();}

  void reset()
  {
    min_obs_r.fill(std::numeric_limits<double>::infinity());
    max_free_r.fill(0.0);
    r_clear.fill(0.0);
  }

  static inline int azimuthBin(double rx, double ry)
  {
    double theta = std::atan2(ry, rx);
    if (theta < 0.0) {theta += kTwoPi;}
    int bin = static_cast<int>(std::floor(theta * (static_cast<double>(kBins) / kTwoPi)));
    if (bin < 0) {bin = 0;}
    if (bin >= kBins) {bin = kBins - 1;}
    return bin;
  }

  // Record a valid return vector (rx, ry) from the sensor origin in horizontal body-yaw frame.
  // Only obstacle hits or ground/low-altitude returns (<= h_top + h_margin) establish free rays;
  // overhead rays above the robot height envelope never clear ground-level memory.
  void observeReturn(
    double rx, double ry, double world_z, bool blocks, const LidarSafetyParams & lp)
  {
    if (!std::isfinite(rx) || !std::isfinite(ry) || !std::isfinite(world_z)) {return;}
    const double r = std::hypot(rx, ry);
    if (!(r > 0.0)) {return;}
    const int bin = azimuthBin(rx, ry);
    if (blocks) {
      if (r < min_obs_r[bin]) {min_obs_r[bin] = r;}
      if (r > max_free_r[bin]) {max_free_r[bin] = r;}
      return;
    }
    const double hi = std::max(lp.h_min_m, lp.h_top_m) + std::max(0.0, lp.h_margin_m);
    if (world_z >= -0.25 && world_z <= hi) {
      if (r > max_free_r[bin]) {max_free_r[bin] = r;}
    }
  }

  // Compute per-bin conservative clearing range. When an obstacle hit exists in a bin,
  // never clear at or behind the nearest obstacle hit even if a higher ring passed over it.
  void finalize(double clear_margin_m)
  {
    const double margin = std::max(0.0, std::isfinite(clear_margin_m) ? clear_margin_m : 0.0);
    for (int b = 0; b < kBins; ++b) {
      if (std::isfinite(min_obs_r[b])) {
        r_clear[b] = std::max(0.0, min_obs_r[b] - margin);
      } else if (max_free_r[b] > 0.0) {
        r_clear[b] = std::max(0.0, max_free_r[b] - margin);
      } else {
        r_clear[b] = 0.0;
      }
    }
  }
};

// Remove historical world-frame LiDAR memory points strictly penetrated by the new frame's
// free-ray envelope. Points inside [0, blind_min_m] are never cleared (protects near-field poles).
// Returns the number of historical points removed.
inline size_t clearPenetratedLidarMemory(
  std::deque<LidarWorldFrame> & frames,
  double sensor_x, double sensor_y, double sensor_yaw,
  const LidarRayClearEnvelope & envelope,
  double blind_min_m)
{
  if (frames.empty() || !std::isfinite(sensor_x) || !std::isfinite(sensor_y) ||
    !std::isfinite(sensor_yaw))
  {
    return 0;
  }
  const double blind = std::max(0.0, std::isfinite(blind_min_m) ? blind_min_m : 0.0);
  const double c = std::cos(sensor_yaw);
  const double s = std::sin(sensor_yaw);
  size_t removed = 0;
  for (auto & frame : frames) {
    const double pad = std::max(0.0, frame.voxel_radius_m);
    size_t write_idx = 0;
    for (size_t i = 0; i < frame.points.size(); ++i) {
      const auto & q = frame.points[i];
      const double dx = q[0] - sensor_x;
      const double dy = q[1] - sensor_y;
      const double rx = c * dx + s * dy;
      const double ry = -s * dx + c * dy;
      const double r_q = std::hypot(rx, ry);
      if (r_q > blind) {
        const int bin = LidarRayClearEnvelope::azimuthBin(rx, ry);
        if (r_q + pad < envelope.r_clear[bin]) {
          ++removed;
          continue;
        }
      }
      frame.points[write_idx++] = q;
    }
    frame.points.resize(write_idx);
  }
  return removed;
}

inline void rememberLidarFrame(
  std::deque<LidarWorldFrame> & frames, LidarWorldFrame frame, double voxel_size_m,
  LidarVoxelDedupWorkspace & workspace, LidarWorldFrame::Points * recycled_points = nullptr)
{
  if (voxel_size_m > 0.0) {deduplicateLidarWorldFrame(frame, voxel_size_m, workspace);}
  frames.push_back(std::move(frame));
  if (frames.size() > 24) {discardOldestLidarFrame(frames, recycled_points);}
}

// Reusable local 2D occupancy grid workspace for O(N_poses * K_footprint) swept checks.
// Generation-stamped for O(1) per-tick reset and zero heap allocations on steady-state ticks.
struct LidarSweepWorkspace
{
  struct SweptPose
  {
    double c;
    double s;
    double travel_x;
    double travel_y;
  };

  struct CellBox
  {
    double min_x{0.0};
    double max_x{0.0};
    double min_y{0.0};
    double max_y{0.0};
    double max_pad{0.0};
  };

  std::vector<SweptPose> poses;
  std::vector<uint32_t> cell_gen;
  std::vector<CellBox> cells;
  std::vector<int> active_cells;
  int grid_dim{0};
  uint32_t cur_gen{0};

  void prepareGrid(int dim)
  {
    const size_t total = static_cast<size_t>(dim) * static_cast<size_t>(dim);
    if (grid_dim != dim || cell_gen.size() != total) {
      grid_dim = dim;
      cell_gen.assign(total, 0);
      cells.resize(total);
      cur_gen = 1;
    } else if (++cur_gen == 0) {
      std::fill(cell_gen.begin(), cell_gen.end(), 0);
      cur_gen = 1;
    }
    active_cells.clear();
  }
};

// Indexed swept collision check over rolling LiDAR frames.
// Exact when frames have voxel_radius_m == 0 and cells hold a single point;
// strictly conservative (zero false negatives) when multiple points share a 0.05 m cell
// or frames were voxel-deduplicated on ingest.
inline bool lidarFramesSweepBlocked(
  const std::deque<LidarWorldFrame> & lidar_frames,
  double body_x, double body_y, double body_yaw,
  double v, double w, double distance, double stop_time,
  double half_length, double half_width, double margin, int steps,
  double cell_size_m, LidarSweepWorkspace & ws, Point2 direction = {1.0, 0.0})
{
  if (lidar_frames.empty()) {return false;}
  const double angle = w * stop_time;
  const double travel = std::copysign(distance, v);
  const int n = std::max(1, steps);
  const double fp_diag = std::hypot(half_length, half_width);
  const double band = margin + (distance + std::abs(angle) * (distance + fp_diag)) / n;

  double max_frame_pad = 0.0;
  for (const auto & frame : lidar_frames) {
    if (frame.voxel_radius_m > max_frame_pad) {max_frame_pad = frame.voxel_radius_m;}
  }
  const double r_max_base = distance + fp_diag + 2.0 * band;
  const double r_max = r_max_base + max_frame_pad;

  const double c_body = std::cos(body_yaw), s_body = std::sin(body_yaw);

  // Configure local ego-frame 2D occupancy grid covering [-r_max, +r_max]^2.
  const double base_cell = (cell_size_m > 0.0 && std::isfinite(cell_size_m)) ? cell_size_m : 0.05;
  const double grid_half = std::max(r_max + 2.0 * base_cell, 0.5);
  const double eff_cell = std::max(base_cell, (2.0 * grid_half) / 510.0);
  const double inv_cell = 1.0 / eff_cell;
  const int dim = std::max(4, static_cast<int>(std::ceil((2.0 * grid_half) * inv_cell)) + 2);
  ws.prepareGrid(dim);

  for (const auto & frame : lidar_frames) {
    const double fpad = std::max(0.0, frame.voxel_radius_m);
    const double fr_max = r_max_base + fpad;
    const double fr_max_sq = fr_max * fr_max;
    for (const auto & q : frame.points) {
      const double dx = q[0] - body_x;
      const double dy = q[1] - body_y;
      if (std::abs(dx) > fr_max || std::abs(dy) > fr_max) {continue;}
      if (dx * dx + dy * dy > fr_max_sq) {continue;}
      const double bx = c_body * dx + s_body * dy;
      const double by = -s_body * dx + c_body * dy;
      const int gx = static_cast<int>(std::floor((bx + grid_half) * inv_cell));
      const int gy = static_cast<int>(std::floor((by + grid_half) * inv_cell));
      if (gx < 0 || gx >= dim || gy < 0 || gy >= dim) {continue;}
      const int idx = gy * dim + gx;
      if (ws.cell_gen[idx] != ws.cur_gen) {
        ws.cell_gen[idx] = ws.cur_gen;
        ws.cells[idx] = {bx, bx, by, by, fpad};
        ws.active_cells.push_back(idx);
      } else {
        auto & box = ws.cells[idx];
        if (bx < box.min_x) {box.min_x = bx;}
        if (bx > box.max_x) {box.max_x = bx;}
        if (by < box.min_y) {box.min_y = by;}
        if (by > box.max_y) {box.max_y = by;}
        if (fpad > box.max_pad) {box.max_pad = fpad;}
      }
    }
  }
  if (ws.active_cells.empty()) {return false;}

  // Precompute all n + 1 swept poses once per tick.
  ws.poses.resize(static_cast<size_t>(n + 1));
  for (int i = 0; i <= n; ++i) {
    const double f = static_cast<double>(i) / n;
    const double offset = travel * f;
    ws.poses[static_cast<size_t>(i)] = {
      std::cos(angle * f), std::sin(angle * f), offset * direction.x, offset * direction.y};
  }

  auto cellHitsPose = [&](const LidarSweepWorkspace::CellBox & box,
      const LidarSweepWorkspace::SweptPose & pose) -> bool {
      const double hx = half_length + band + box.max_pad;
      const double hy = half_width + band + box.max_pad;
      const double cx = 0.5 * (box.min_x + box.max_x);
      const double cy = 0.5 * (box.min_y + box.max_y);
      const double ex = 0.5 * (box.max_x - box.min_x);
      const double ey = 0.5 * (box.max_y - box.min_y);
      const double proj_x = pose.c * cx + pose.s * cy - pose.travel_x;
      const double proj_y = -pose.s * cx + pose.c * cy - pose.travel_y;
      const double abs_c = std::abs(pose.c);
      const double abs_s = std::abs(pose.s);
      return std::abs(proj_x) <= hx + abs_c * ex + abs_s * ey &&
             std::abs(proj_y) <= hy + abs_s * ex + abs_c * ey;
    };

  // Sparse fast path: few occupied local cells -> direct check against precomputed poses.
  constexpr size_t kSparseThreshold = 256;
  if (ws.active_cells.size() <= kSparseThreshold) {
    for (int idx : ws.active_cells) {
      const auto & box = ws.cells[idx];
      for (const auto & pose : ws.poses) {
        if (cellHitsPose(box, pose)) {return true;}
      }
    }
    return false;
  }

  // Dense fast path: O(N_poses * K_footprint) grid-lookup over the swept footprint cells.
  const double hx_max = half_length + band + max_frame_pad;
  const double hy_max = half_width + band + max_frame_pad;
  for (const auto & pose : ws.poses) {
    // Rotate the travel vector into the initial ego frame.
    const double ox = pose.c * pose.travel_x - pose.s * pose.travel_y;
    const double oy = pose.s * pose.travel_x + pose.c * pose.travel_y;
    const double abs_c = std::abs(pose.c);
    const double abs_s = std::abs(pose.s);
    const double aabb_hx = abs_c * hx_max + abs_s * hy_max + 1e-9;
    const double aabb_hy = abs_s * hx_max + abs_c * hy_max + 1e-9;
    const int gx0 = std::max(0, static_cast<int>(std::floor((ox - aabb_hx + grid_half) * inv_cell)));
    const int gx1 = std::min(dim - 1, static_cast<int>(std::floor((ox + aabb_hx + grid_half) * inv_cell)));
    const int gy0 = std::max(0, static_cast<int>(std::floor((oy - aabb_hy + grid_half) * inv_cell)));
    const int gy1 = std::min(dim - 1, static_cast<int>(std::floor((oy + aabb_hy + grid_half) * inv_cell)));
    for (int gy = gy0; gy <= gy1; ++gy) {
      const int row = gy * dim;
      for (int gx = gx0; gx <= gx1; ++gx) {
        const int idx = row + gx;
        if (ws.cell_gen[idx] != ws.cur_gen) {continue;}
        if (cellHitsPose(ws.cells[idx], pose)) {return true;}
      }
    }
  }
  return false;
}

inline void evaluateBrakingEnvelope(
  const SafetyInputs & in, const SafetyParams & p, const DualSourceSafetyConfig & cfg,
  const MapSourceStatusRecord & source, const std::deque<LidarWorldFrame> & frames,
  double lidar_stamp_s, double candidate_v, double candidate_w, DualSourceSafetyResult & result)
{
  const double map_age = in.now_s - in.map.stamp_s;
  const double body_age = std::max(0.0, in.now_s - in.body.stamp_s);
  constexpr double kMaxChassisAccelMps2 = 5.0;
  const double a_bound = std::max(
    std::isfinite(p.a_brake) && p.a_brake > 0.0 ? p.a_brake : kMaxChassisAccelMps2,
    kMaxChassisAccelMps2);
  const double fp_diag_unc = std::hypot(p.footprint_half_length, p.footprint_half_width);
  double pose_uncertainty = p.v_cap * body_age;
  if (std::isfinite(in.body.speed_mps)) {
    const double rot_speed_unc = std::isfinite(in.body.wz_radps) ?
      std::abs(in.body.wz_radps) * fp_diag_unc : 0.0;
    pose_uncertainty = std::min(
      pose_uncertainty,
      (std::abs(in.body.speed_mps) + rot_speed_unc) * body_age +
      0.5 * a_bound * body_age * body_age);
  }
  double evidence_age = map_age;
  double trust = 1.0;
  const auto accountForSource = [&](double age, double max_age) {
      const double source_age = map_age + age;
      evidence_age = std::max(evidence_age, source_age);
      trust = std::min(trust, std::clamp(
        1.0 - source_age / (max_age + cfg.map_publish_window_s), 0.0, 1.0));
    };
  if (result.effective_mode != MapSourceMode::kLidarOnly) {
    accountForSource(source.cam_age_s, source.cam_max_age_s);
  }
  if (result.effective_mode != MapSourceMode::kCamOnly) {
    accountForSource(source.lidar_age_s, source.lidar_max_age_s);
  }

  const auto & settings = cfg.braking_envelope;
  const bool use_lidar = cfg.expect_lidar_source && !result.lidar_stale;
  const bool lidar_runtime_degraded = cfg.expect_lidar_source && result.lidar_stale;
  if (use_lidar) {
    evidence_age = std::max(evidence_age, in.now_s - lidar_stamp_s);
  }
  const double base_age = std::max(evidence_age, body_age);
  const double tau_stop = p.t_react + base_age;
  const double tau_cmd = tau_stop + settings.period_s;
  const double eps_v = settings.tracking_speed_error_mps;

  result.envelope_yaw_cap_radps = -1.0;
  result.envelope_release_yaw_radps = -1.0;
  result.envelope_stop_yaw_radps = -1.0;
  result.envelope_current_hold_safe = false;

  if (effectiveBrakingEnvelopeMode(cfg) == BrakingEnvelopeMode::kDirectional) {
    const double fp_diag = std::hypot(p.footprint_half_length, p.footprint_half_width);
    const double max_req = BrakingEnvelope{
      tau_cmd, p.a_brake, settings.margin_m + pose_uncertainty, settings.obstacle_speed_mps
    }.requiredClearance(p.v_cap);
    const double requested_r = std::max(p.d_safety, fp_diag + max_req + 0.5);

    PolarFreeProfile map_profile = verifiedMapPolarProfile(in.map, in.body, p, requested_r);
    PolarFreeProfile lidar_profile;
    const PolarFreeProfile * lidar_ptr = nullptr;
    if (lidar_runtime_degraded) {
      map_profile = scaleProfileClearance(
        map_profile, in.body.yaw, p.footprint_half_length, p.footprint_half_width, trust);
    } else if (use_lidar) {
      if (frames.empty() || frames.back().stamp != lidar_stamp_s ||
        !std::isfinite(frames.back().sensor_origin.x) ||
        !std::isfinite(frames.back().sensor_origin.y))
      {
        result.effective_radius_m = 0.0;
        result.envelope_speed_mps = 0.0;
        result.envelope_release_speed_mps = 0.0;
        result.envelope_stop_speed_mps = 0.0;
        return;
      }
      const auto & frame = frames.back();
      lidar_profile.origin = frame.sensor_origin;
      if (frame.visible_sector_radii_m) {
        lidar_profile.radii = *frame.visible_sector_radii_m;
      } else {
        lidar_profile = PolarFreeProfile::uniform(frame.sensor_origin, frame.visible_radius_m);
      }
      lidar_ptr = &lidar_profile;
    }

    DirectionalEnvelopeQuery query;
    query.body_x = in.body.x;
    query.body_y = in.body.y;
    query.body_yaw = in.body.yaw;
    query.half_length = p.footprint_half_length;
    query.half_width = p.footprint_half_width;
    query.decel_mps2 = p.a_brake;
    query.obstacle_speed_mps = settings.obstacle_speed_mps;
    query.margin_m = settings.margin_m;
    query.pose_uncertainty_m = pose_uncertainty;
    query.pose_samples = p.sweep_pose_samples;
    query.rear_passive_clip = settings.rear_passive_clip;

    const bool body_speed_finite = std::isfinite(in.body.speed_mps);
    const double body_speed = body_speed_finite ? std::abs(in.body.speed_mps) :
      std::numeric_limits<double>::infinity();
    const bool pure_rotation =
      std::abs(candidate_v) <= 1e-6 && std::abs(candidate_w) > 1e-6 && body_speed <= 1e-3;
    double sign_cmd = 1.0;
    if (std::abs(candidate_v) > 1e-6) {
      sign_cmd = candidate_v < 0.0 ? -1.0 : 1.0;
    } else if (std::isfinite(in.body.vx_mps) && std::abs(in.body.vx_mps) > 1e-6) {
      sign_cmd = in.body.vx_mps < 0.0 ? -1.0 : 1.0;
    }
    const double sign_body = (std::isfinite(in.body.vx_mps) && std::abs(in.body.vx_mps) > 1e-6) ?
      (in.body.vx_mps < 0.0 ? -1.0 : 1.0) : sign_cmd;
    const double kappa_cmd = (std::abs(candidate_v) > 1e-6) ? (candidate_w / candidate_v) : 0.0;
    const double kappa_body = (body_speed_finite && body_speed > 1e-3 &&
      std::isfinite(in.body.wz_radps)) ? (in.body.wz_radps / (sign_body * body_speed)) : 0.0;

    result.effective_radius_m = activeFootprintClearance(
      query, sign_cmd, map_profile, lidar_ptr);
    // A stale LiDAR source shrinks the map profile. The raw cells cannot prove
    // containment in that reduced trust region.
    const DirectionalFreeSpace free_space{
      map_profile, lidar_ptr,
      settings.refine_map_cells && !lidar_runtime_degraded ? &in.map : nullptr,
      p.sweep_cell_limit};

    if (pure_rotation) {
      const double w_stop = solveDirectionalYawLimit(
        query, tau_stop, p.w_cap, candidate_w, free_space);
      const double w_hold = solveDirectionalYawLimit(
        query, tau_cmd, p.w_cap, candidate_w, free_space);
      result.envelope_stop_yaw_radps = w_stop;
      result.envelope_release_yaw_radps = w_hold;
      result.envelope_yaw_cap_radps = w_hold;
      result.envelope_stop_speed_mps = 0.0;
      result.envelope_release_speed_mps = 0.0;
      result.envelope_speed_mps = 0.0;
      const double measured_w = std::isfinite(in.body.wz_radps) ?
        std::abs(in.body.wz_radps) : 0.0;
      result.envelope_current_hold_safe = (measured_w <= w_hold) && (w_hold > 0.0);
      return;
    }

    // Immediate braking invariant and one-step release gate for the current physical motion,
    // plus one-step admissible command cap along the proposed candidate curvature.
    const double v_stop = solveDirectionalSpeedLimit(
      query, tau_stop, p.v_cap, p.w_cap, sign_body, kappa_body, free_space);
    const double v_hold_cmd = solveDirectionalSpeedLimit(
      query, tau_cmd, p.v_cap, p.w_cap, sign_cmd, kappa_cmd, free_space);
    bool current_hold_safe = false;
    if (body_speed_finite) {
      const auto current_tube = buildTranslationBrakingTube(
        query, tau_cmd, body_speed, sign_body, kappa_body);
      current_hold_safe = free_space.contains(current_tube);
    }
    const double v_cmd = std::max(0.0, v_hold_cmd - eps_v);
    const bool translation_blocked =
      !current_hold_safe || v_hold_cmd == 0.0 ||
      (v_cmd == 0.0 && (eps_v == 0.0 || std::abs(candidate_v) > 1e-6));
    if (translation_blocked && body_speed_finite && body_speed <= 1e-3 &&
      std::abs(candidate_w) > 1e-6)
    {
      const double w_stop = solveDirectionalYawLimit(
        query, tau_stop, p.w_cap, candidate_w, free_space);
      const double w_hold = solveDirectionalYawLimit(
        query, tau_cmd, p.w_cap, candidate_w, free_space);
      const double measured_w = std::isfinite(in.body.wz_radps) ?
        std::abs(in.body.wz_radps) : 0.0;
      if (w_hold > 0.0 && measured_w <= w_hold) {
        result.envelope_stop_yaw_radps = w_stop;
        result.envelope_release_yaw_radps = w_hold;
        result.envelope_yaw_cap_radps = w_hold;
        result.envelope_stop_speed_mps = v_stop;
        result.envelope_release_speed_mps = v_hold_cmd;
        result.envelope_speed_mps = v_cmd;
        result.envelope_current_hold_safe = true;
        return;
      }
    }
    result.envelope_stop_speed_mps = v_stop;
    result.envelope_release_speed_mps = v_hold_cmd;
    result.envelope_speed_mps = v_cmd;
    result.envelope_current_hold_safe = current_hold_safe;
    return;
  }

  const double footprint_radius = std::hypot(p.footprint_half_length, p.footprint_half_width);
  const bool include_inscribed_99 = (cfg.safety_mode == SafetyMode::kLegacy);
  double clearance =
    verifiedMapRadius(in.map, in.body, p, include_inscribed_99) - footprint_radius - pose_uncertainty;
  if (lidar_runtime_degraded) {
    clearance *= trust;
  } else if (use_lidar) {
    if (frames.empty() || frames.back().stamp != lidar_stamp_s) {
      clearance = 0.0;
    } else {
      const auto & frame = frames.back();
      const double offset = std::hypot(
        in.body.x - frame.sensor_origin.x, in.body.y - frame.sensor_origin.y);
      clearance = std::isfinite(offset) && std::isfinite(frame.visible_radius_m) ?
        std::min(clearance, frame.visible_radius_m - offset - footprint_radius - pose_uncertainty) :
        0.0;
    }
  }
  result.effective_radius_m = std::max(0.0, clearance);
  const BrakingEnvelope stop_env{
    tau_stop, p.a_brake, settings.margin_m, settings.obstacle_speed_mps};
  const BrakingEnvelope hold_env{
    tau_cmd, p.a_brake, settings.margin_m, settings.obstacle_speed_mps};
  const double v_stop = std::min(p.v_cap, stop_env.speedLimit(result.effective_radius_m));
  const double v_hold = std::min(p.v_cap, hold_env.speedLimit(result.effective_radius_m));
  const double v_cmd = std::max(0.0, v_hold - eps_v);
  result.envelope_stop_speed_mps = v_stop;
  result.envelope_release_speed_mps = v_hold;
  result.envelope_speed_mps = v_cmd;
  result.envelope_current_hold_safe =
    (std::abs(in.body.speed_mps) <= v_hold) && (v_hold > 0.0);
}

// Shared dual-source freshness check and LiDAR memory pruning across all safety modes.
inline DualSourceSafetyResult evaluateDualSourceLiveness(
  const SafetyInputs & in,
  const DualSourceSafetyConfig & cfg,
  const DualSourceSafetyInputs & ds_in,
  const std::optional<MapSourceStatusRecord> & source,
  std::deque<LidarWorldFrame> & lidar_frames,
  LidarWorldFrame::Points * recycled_points = nullptr)
{
  DualSourceSafetyResult res;
  if (!cfg.expect_lidar_source) {
    // Configured CAM-only arm: purge any direct LiDAR frames so the safety layer
    // consumes zero ground LiDAR evidence, and do not flag an absent LiDAR as stale.
    while (!lidar_frames.empty()) {
      discardOldestLidarFrame(lidar_frames, recycled_points);
    }
    res.lidar_stale = false;
  } else {
    const double age = in.now_s - ds_in.last_lidar_stamp_s;
    res.lidar_stale = ds_in.last_lidar_stamp_s < 0.0 ||
      !(age >= 0.0 && age <= cfg.lidar_max_age_s) ||
      !(ds_in.lidar_rx_age_s >= 0.0 && ds_in.lidar_rx_age_s <= cfg.lidar_max_age_s);

    while (!lidar_frames.empty() && (in.now_s < lidar_frames.front().stamp ||
      in.now_s - lidar_frames.front().stamp > cfg.lidar_memory_s))
    {
      discardOldestLidarFrame(lidar_frames, recycled_points);
    }
  }

  uint8_t mode = static_cast<uint8_t>(MapSourceMode::kInvalid);
  if (source && source->stamp_ns == ds_in.map_stamp_ns && source->frame_ok) {
    const auto & status = *source;
    const double elapsed = in.now_s - in.map.stamp_s;
    const bool cam = status.cam_valid && status.cam_age_s >= 0.0 && elapsed >= 0.0 &&
      status.cam_max_age_s > 0.0 &&
      status.cam_age_s + elapsed <= status.cam_max_age_s + cfg.map_publish_window_s;
    const bool lidar = status.lidar_valid && status.lidar_age_s >= 0.0 && elapsed >= 0.0 &&
      status.lidar_max_age_s > 0.0 &&
      status.lidar_age_s + elapsed <= status.lidar_max_age_s + cfg.map_publish_window_s;
    if (status.mode == static_cast<uint8_t>(MapSourceMode::kFull) && cam) {
      mode = lidar ? static_cast<uint8_t>(MapSourceMode::kFull)
                   : static_cast<uint8_t>(MapSourceMode::kCamOnly);
    }
    if (status.mode == static_cast<uint8_t>(MapSourceMode::kCamOnly) && cam) {
      mode = static_cast<uint8_t>(MapSourceMode::kCamOnly);
    }
    if (status.mode == static_cast<uint8_t>(MapSourceMode::kLidarOnly) && lidar) {
      mode = static_cast<uint8_t>(MapSourceMode::kLidarOnly);
    }
  }

  res.effective_mode = static_cast<MapSourceMode>(mode);
  res.cam_degraded = cfg.expect_overhead_source && (res.effective_mode == MapSourceMode::kLidarOnly);
  return res;
}

inline DualSourceSafetyResult applyDualSourceSafety(
  const SafetyPolicy & policy,
  const SafetyInputs & in,
  const DualSourceSafetyConfig & cfg,
  const DualSourceSafetyInputs & ds_in,
  const std::optional<MapSourceStatusRecord> & source,
  std::deque<LidarWorldFrame> & lidar_frames,
  SafetyDecision & decision,
  LidarSweepWorkspace & ws,
  LidarWorldFrame::Points * recycled_points = nullptr)
{
  DualSourceSafetyResult res = evaluateDualSourceLiveness(
    in, cfg, ds_in, source, lidar_frames, recycled_points);
  const auto & p = policy.params();
  if (!isDrivingState(decision.state)) {return res;}

  const auto stop = [&](const char * reason) {
    decision.state = SafetyState::kStopCollision;
    decision.reason = reason;
    if (p.enforce) {decision.out_v = 0.0; decision.out_w = 0.0;}
  };

  if (!(ds_in.goal_valid && in.now_s >= ds_in.goal_update_s &&
    in.now_s - ds_in.goal_update_s <= cfg.goal_max_age_s))
  {
    stop("goal_invalid");
    return res;
  }
  if (res.effective_mode == MapSourceMode::kInvalid ||
    (res.effective_mode == MapSourceMode::kLidarOnly &&
     (!cfg.expect_lidar_source || res.lidar_stale)))
  {
    stop("lidar_or_source_status_missing");
    return res;
  }

  const auto motion = brakingSweepMotion(in, p.v_cap, p.w_cap);
  const double speed = motion.speed_mps;
  const double distance = policy.brakingDistance(speed) + speed * cfg.lidar_max_age_s;
  const double stop_time = p.t_react + speed / p.a_brake + cfg.lidar_max_age_s;
  if (!cfg.simulation_skip_lidar_veto && lidarFramesSweepBlocked(
      lidar_frames, in.body.x, in.body.y, in.body.yaw, speed, motion.yaw_rate_radps,
      distance, stop_time,
      p.footprint_half_length, p.footprint_half_width, cfg.lidar_sweep_margin_m,
      p.sweep_pose_samples, cfg.lidar_voxel_size_m, ws, motion.direction))
  {
    stop("lidar_braking_sweep");
    return res;
  }

  double cap = p.v_cap;
  const bool envelope_enabled = usesBrakingEnvelope(cfg);
  if (envelope_enabled) {
    if (!cfg.braking_envelope.valid()) {
      stop("braking_envelope_config");
      return res;
    }
    evaluateBrakingEnvelope(
      in, p, cfg, *source, lidar_frames, ds_in.last_lidar_stamp_s,
      decision.out_v, decision.out_w, res);
    if (res.envelope_yaw_cap_radps >= 0.0) {
      if (!res.envelope_current_hold_safe || res.envelope_yaw_cap_radps == 0.0) {
        stop("braking_envelope_stop");
        return res;
      }
      const bool zeroed_v = std::abs(decision.out_v) > 1e-6;
      if (zeroed_v || res.envelope_yaw_cap_radps < std::abs(decision.out_w)) {
        decision.state = SafetyState::kSlow;
        decision.reason = "braking_envelope_speed_cap";
        if (p.enforce) {
          decision.out_v = 0.0;
          decision.out_w = std::copysign(
            std::min(std::abs(decision.out_w), res.envelope_yaw_cap_radps), decision.out_w);
        }
      }
      return res;
    }
    const double hold_cap = res.envelope_release_speed_mps;
    cap = res.envelope_speed_mps;
    const bool need_stop = !res.envelope_current_hold_safe || hold_cap == 0.0 ||
      (cap == 0.0 && (cfg.braking_envelope.tracking_speed_error_mps == 0.0 ||
      std::abs(decision.out_v) > 1e-6));
    if (need_stop) {
      stop("braking_envelope_stop");
      return res;
    }
  } else {
    const bool lidar_degraded =
      cfg.expect_lidar_source &&
      (res.lidar_stale || res.effective_mode == MapSourceMode::kCamOnly);
    if (res.cam_degraded) {cap = std::min(cap, cfg.camera_stale_cap_mps);}
    if (lidar_degraded) {
      cap = std::min(cap, cfg.lidar_stale_cap_mps);
    }
  }
  if (cap < std::abs(decision.out_v)) {
    decision.reason = envelope_enabled ? "braking_envelope_speed_cap" :
      (res.cam_degraded ? "camera_degraded_speed_cap" : "lidar_degraded_speed_cap");
    if (p.enforce) {
      decision.out_w *= cap / std::abs(decision.out_v);
      decision.out_v = std::copysign(cap, decision.out_v);
    }
  }
  return res;
}

inline SafetyDecision stepSafety(
  SafetyPolicy & policy,
  const SafetyInputs & in,
  const DualSourceSafetyConfig & cfg,
  const DualSourceSafetyInputs & ds_in,
  const std::optional<MapSourceStatusRecord> & source,
  std::deque<LidarWorldFrame> & lidar_frames,
  LidarSweepWorkspace & workspace,
  DualSourceSafetyResult & source_result,
  LidarWorldFrame::Points * recycled_points = nullptr)
{
  if (effectiveSafetyMode(cfg) == SafetyMode::kCbfQp) {
    SafetyDecision decision;
    const bool inputs_ok = policy.validateInputsAndPermit(in, decision);
    source_result = evaluateDualSourceLiveness(
      in, cfg, ds_in, source, lidar_frames, recycled_points);
    if (!inputs_ok) {return decision;}

    if (!(ds_in.goal_valid && in.now_s >= ds_in.goal_update_s &&
      in.now_s - ds_in.goal_update_s <= cfg.goal_max_age_s))
    {
      decision.state = SafetyState::kStopCollision;
      decision.reason = "goal_invalid";
      return policy.commitExternalDecision(std::move(decision), in);
    }
    if (source_result.effective_mode == MapSourceMode::kInvalid ||
      (source_result.effective_mode == MapSourceMode::kLidarOnly &&
       (!cfg.expect_lidar_source || source_result.lidar_stale)))
    {
      decision.state = SafetyState::kStopCollision;
      decision.reason = "lidar_or_source_status_missing";
      return policy.commitExternalDecision(std::move(decision), in);
    }
    const auto & p = policy.params();
    if (!cfg.cbf.validForFootprint(p.footprint_half_length)) {
      decision.state = SafetyState::kStopCollision;
      decision.reason = "cbf_qp_config";
      return policy.commitExternalDecision(std::move(decision), in);
    }

    const double base_map_age = std::max(0.0, in.now_s - in.map.stamp_s);
    double map_age_s = base_map_age;
    if (source) {
      if (source_result.effective_mode != MapSourceMode::kLidarOnly && source->cam_age_s > 0.0) {
        map_age_s = std::max(map_age_s, base_map_age + source->cam_age_s);
      }
      if (source_result.effective_mode != MapSourceMode::kCamOnly && source->lidar_age_s > 0.0) {
        map_age_s = std::max(map_age_s, base_map_age + source->lidar_age_s);
      }
    }
    double lidar_age_s = 0.0;
    if (cfg.expect_lidar_source) {
      if (ds_in.last_lidar_stamp_s >= 0.0) {
        lidar_age_s = std::clamp(in.now_s - ds_in.last_lidar_stamp_s, 0.0, cfg.lidar_memory_s);
      } else if (source && source->lidar_age_s > 0.0) {
        lidar_age_s = std::max(0.0, base_map_age + source->lidar_age_s);
      }
    }

    const auto cbf = evaluateCbfSafety(in, p, cfg.cbf, lidar_frames, map_age_s, lidar_age_s);
    decision.diag.d_min_m = cbf.min_clearance_m;
    source_result.effective_radius_m = cbf.min_clearance_m;
    if (!cbf.feasible) {
      decision.state = SafetyState::kStopCollision;
      decision.reason = "cbf_qp_infeasible";
      decision.out_v = 0.0;
      decision.out_w = 0.0;
    } else if (cbf.modified) {
      decision.state = SafetyState::kSlow;
      decision.reason = "cbf_qp_filter";
      decision.out_v = cbf.out_v;
      decision.out_w = cbf.out_w;
    } else {
      decision.state = SafetyState::kPass;
      decision.reason = "cbf_qp_pass";
      decision.out_v = cbf.out_v;
      decision.out_w = cbf.out_w;
    }
    return policy.commitExternalDecision(std::move(decision), in);
  }

  if (cfg.safety_mode == SafetyMode::kEnvelopeIsotropic ||
    cfg.safety_mode == SafetyMode::kEnvelopeDirectional)
  {
    SafetyDecision decision;
    const bool inputs_ok = policy.validateInputsAndPermit(in, decision);
    source_result = evaluateDualSourceLiveness(
      in, cfg, ds_in, source, lidar_frames, recycled_points);
    if (!inputs_ok) {return decision;}

    const auto fail_stop = [&](const char * reason) {
      decision.state = SafetyState::kStopCollision;
      decision.reason = reason;
      decision.out_v = 0.0;
      decision.out_w = 0.0;
      return policy.commitExternalDecision(std::move(decision), in);
    };

    if (!(ds_in.goal_valid && in.now_s >= ds_in.goal_update_s &&
      in.now_s - ds_in.goal_update_s <= cfg.goal_max_age_s))
    {
      return fail_stop("goal_invalid");
    }
    if (source_result.effective_mode == MapSourceMode::kInvalid ||
      (source_result.effective_mode == MapSourceMode::kLidarOnly &&
       (!cfg.expect_lidar_source || source_result.lidar_stale)))
    {
      return fail_stop("lidar_or_source_status_missing");
    }
    if (!cfg.braking_envelope.valid()) {
      return fail_stop("braking_envelope_config");
    }

    const auto & p = policy.params();
    const auto motion = brakingSweepMotion(in, p.v_cap, p.w_cap);
    const double speed = motion.speed_mps;
    const double distance = policy.brakingDistance(speed) + speed * cfg.lidar_max_age_s;
    const double stop_time = p.t_react + speed / p.a_brake + cfg.lidar_max_age_s;
    if (!cfg.simulation_skip_lidar_veto && lidarFramesSweepBlocked(
        lidar_frames, in.body.x, in.body.y, in.body.yaw, speed, motion.yaw_rate_radps,
        distance, stop_time,
        p.footprint_half_length, p.footprint_half_width, cfg.lidar_sweep_margin_m,
        p.sweep_pose_samples, cfg.lidar_voxel_size_m, workspace, motion.direction))
    {
      return fail_stop("lidar_braking_sweep");
    }

    const double cand_v = std::clamp(in.command.v, -p.v_cap, p.v_cap);
    const double cand_w = std::clamp(in.command.w, -p.w_cap, p.w_cap);
    evaluateBrakingEnvelope(
      in, p, cfg, *source, lidar_frames, ds_in.last_lidar_stamp_s,
      cand_v, cand_w, source_result);
    decision.diag.d_min_m = source_result.effective_radius_m;

    if (source_result.envelope_yaw_cap_radps >= 0.0) {
      if (!source_result.envelope_current_hold_safe ||
        source_result.envelope_yaw_cap_radps == 0.0)
      {
        return fail_stop("braking_envelope_stop");
      }
      decision.out_v = 0.0;
      if (std::abs(cand_v) > 1e-6 || source_result.envelope_yaw_cap_radps < std::abs(cand_w)) {
        decision.state = SafetyState::kSlow;
        decision.reason = "braking_envelope_speed_cap";
        decision.out_w = std::copysign(
          std::min(std::abs(cand_w), source_result.envelope_yaw_cap_radps), cand_w);
      } else {
        decision.state = SafetyState::kPass;
        decision.reason = "braking_envelope_pass";
        decision.out_w = cand_w;
      }
      return policy.commitExternalDecision(std::move(decision), in);
    }

    const double hold_cap = source_result.envelope_release_speed_mps;
    const double cap = source_result.envelope_speed_mps;
    const bool need_stop = !source_result.envelope_current_hold_safe || hold_cap == 0.0 ||
      (cap == 0.0 && (cfg.braking_envelope.tracking_speed_error_mps == 0.0 ||
      std::abs(cand_v) > 1e-6));
    if (need_stop) {
      return fail_stop("braking_envelope_stop");
    }
    if (cap < std::abs(cand_v)) {
      decision.state = SafetyState::kSlow;
      decision.reason = "braking_envelope_speed_cap";
      decision.out_w = cand_w * (cap / std::abs(cand_v));
      decision.out_v = std::copysign(cap, cand_v);
    } else {
      decision.state = SafetyState::kPass;
      decision.reason = "braking_envelope_pass";
      decision.out_v = cand_v;
      decision.out_w = cand_w;
    }
    return policy.commitExternalDecision(std::move(decision), in);
  }

  auto decision = policy.step(in, cfg.simulation_skip_map_release);
  source_result = applyDualSourceSafety(
    policy, in, cfg, ds_in, source, lidar_frames, decision, workspace, recycled_points);
  return decision;
}

}  // namespace agc_ground

#endif  // AGC_GROUND__LIDAR_SAFETY_FILTER_HPP_
