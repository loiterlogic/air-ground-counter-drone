// nadir_projection_core —— 正下视深度几何投影、自车配准与足迹紧凑化纯核（零 ROS 依赖）。
//
// 从 nadir_projection.cpp 抽离，复用预分配缓冲与每帧预计算 3x3 投影矩阵，
// 将 1152^2 深度帧的多遍全图四元数扫描压缩为「576 点地面估计 → 车体 ROI 配准 → 单遍融合投影」，
// 并在保持 ADR-0035 / ADR-0064 全部语义前提下按证据格紧凑化足迹点流。

#ifndef AGC_PERCEPTION__NADIR_PROJECTION_CORE_HPP_
#define AGC_PERCEPTION__NADIR_PROJECTION_CORE_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <utility>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include "agc_perception/camera_geometry.hpp"
#include "agc_perception/depth_ground.hpp"
#include "agc_perception/episode_noise.hpp"
#include "agc_perception/footprint_geometry.hpp"
#include "agc_perception/nadir_geometry.hpp"
#include "agc_perception/nadir_self_occlusion.hpp"
#include "agc_perception/point_uncertainty.hpp"

namespace agc_perception
{

struct Mat3
{
  double m[3][3]{{1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}};

  inline Vec3 mul(const Vec3 & v) const
  {
    return {
      m[0][0] * v.x + m[0][1] * v.y + m[0][2] * v.z,
      m[1][0] * v.x + m[1][1] * v.y + m[1][2] * v.z,
      m[2][0] * v.x + m[2][1] * v.y + m[2][2] * v.z};
  }

  inline Vec3 mulTranspose(const Vec3 & v) const
  {
    return {
      m[0][0] * v.x + m[1][0] * v.y + m[2][0] * v.z,
      m[0][1] * v.x + m[1][1] * v.y + m[2][1] * v.z,
      m[0][2] * v.x + m[1][2] * v.y + m[2][2] * v.z};
  }
};

inline Mat3 quatToMat3(const Quat & q)
{
  const double x2 = q.x + q.x, y2 = q.y + q.y, z2 = q.z + q.z;
  const double xx = q.x * x2, xy = q.x * y2, xz = q.x * z2;
  const double yy = q.y * y2, yz = q.y * z2, zz = q.z * z2;
  const double wx = q.w * x2, wy = q.w * y2, wz = q.w * z2;
  Mat3 r;
  r.m[0][0] = 1.0 - (yy + zz); r.m[0][1] = xy - wz;         r.m[0][2] = xz + wy;
  r.m[1][0] = xy + wz;         r.m[1][1] = 1.0 - (xx + zz); r.m[1][2] = yz - wx;
  r.m[2][0] = xz - wy;         r.m[2][1] = yz + wx;         r.m[2][2] = 1.0 - (xx + yy);
  return r;
}

inline Mat3 mat3Mul(const Mat3 & a, const Mat3 & b)
{
  Mat3 out;
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      out.m[i][j] = a.m[i][0] * b.m[0][j] + a.m[i][1] * b.m[1][j] + a.m[i][2] * b.m[2][j];
    }
  }
  return out;
}

// Per-frame linear pixel-to-world projector:
//   p(u, v, d) = origin + d * (base_ray + u * u_step + v * v_step)
// Mathematically identical to pixelDepthToWorld() (and optionally composed with leveling).
struct FastCameraProjector
{
  Vec3 origin;
  Vec3 u_step;
  Vec3 v_step;
  Vec3 base_ray;

  static FastCameraProjector make(
    const CamIntrinsics & k, const Mat3 & r_body_to_world, const Vec3 & cam_origin)
  {
    FastCameraProjector proj;
    proj.origin = cam_origin;
    const double inv_fx = 1.0 / k.fx;
    const double inv_fy = 1.0 / k.fy;
    // opticalRayToBody((u-cx)/fx, (v-cy)/fy, 1) = (-(v-cy)/fy, -(u-cx)/fx, -1)
    proj.u_step = {
      -r_body_to_world.m[0][1] * inv_fx,
      -r_body_to_world.m[1][1] * inv_fx,
      -r_body_to_world.m[2][1] * inv_fx};
    proj.v_step = {
      -r_body_to_world.m[0][0] * inv_fy,
      -r_body_to_world.m[1][0] * inv_fy,
      -r_body_to_world.m[2][0] * inv_fy};
    proj.base_ray = {
      -r_body_to_world.m[0][2] - k.cx * proj.u_step.x - k.cy * proj.v_step.x,
      -r_body_to_world.m[1][2] - k.cx * proj.u_step.y - k.cy * proj.v_step.y,
      -r_body_to_world.m[2][2] - k.cx * proj.u_step.z - k.cy * proj.v_step.z};
    return proj;
  }

  inline Vec3 rowRay(int v) const
  {
    const double vd = static_cast<double>(v);
    return {
      base_ray.x + vd * v_step.x,
      base_ray.y + vd * v_step.y,
      base_ray.z + vd * v_step.z};
  }

  inline Vec3 project(int u, int v, double depth) const
  {
    const double ud = static_cast<double>(u);
    const double vd = static_cast<double>(v);
    const double rx = base_ray.x + ud * u_step.x + vd * v_step.x;
    const double ry = base_ray.y + ud * u_step.y + vd * v_step.y;
    const double rz = base_ray.z + ud * u_step.z + vd * v_step.z;
    return {origin.x + depth * rx, origin.y + depth * ry, origin.z + depth * rz};
  }
};

// Precomputed 4096-entry inverse-CDF standard normal N(0,1) LUT (16 KB, L1-cache resident).
// Eliminates 660k+ per-frame log/sqrt/sin/cos calls while preserving zero-mean unit-variance
// deterministic Gaussian depth noise (ADR-0064).
inline double acklamNormInv(double p)
{
  // Peter John Acklam's rational approximation to Phi^-1(p), relative error < 1.15e-9.
  constexpr double a1 = -3.969683028665376e+01, a2 =  2.209460984245205e+02;
  constexpr double a3 = -2.759285104469687e+02, a4 =  1.383577518672690e+02;
  constexpr double a5 = -3.066479806614716e+01, a6 =  2.506628277459239e+00;
  constexpr double b1 = -5.447609879822406e+01, b2 =  1.615858368580409e+02;
  constexpr double b3 = -1.556989798598866e+02, b4 =  6.680131188771972e+01;
  constexpr double b5 = -1.328068155288572e+01;
  constexpr double c1 = -7.784894002430293e-03, c2 = -3.223964580411365e-01;
  constexpr double c3 = -2.400758277161838e+00, c4 = -2.549732539343734e+00;
  constexpr double c5 =  4.374664141464968e+00, c6 =  2.938163982698783e+00;
  constexpr double d1 =  7.784695709041462e-03, d2 =  3.224671290700398e-01;
  constexpr double d3 =  2.445134137142996e+00, d4 =  3.754408661907416e+00;
  constexpr double p_low = 0.02425;
  constexpr double p_high = 1.0 - p_low;

  if (p < p_low) {
    const double q = std::sqrt(-2.0 * std::log(p));
    return (((((c1 * q + c2) * q + c3) * q + c4) * q + c5) * q + c6) /
           ((((d1 * q + d2) * q + d3) * q + d4) * q + 1.0);
  }
  if (p <= p_high) {
    const double q = p - 0.5;
    const double r = q * q;
    return (((((a1 * r + a2) * r + a3) * r + a4) * r + a5) * r + a6) * q /
           (((((b1 * r + b2) * r + b3) * r + b4) * r + b5) * r + 1.0);
  }
  const double q = std::sqrt(-2.0 * std::log(1.0 - p));
  return -(((((c1 * q + c2) * q + c3) * q + c4) * q + c5) * q + c6) /
          ((((d1 * q + d2) * q + d3) * q + d4) * q + 1.0);
}

inline const std::array<float, 4096> & gaussianLut()
{
  static const std::array<float, 4096> lut = []() {
      std::array<float, 4096> table{};
      for (size_t i = 0; i < table.size(); ++i) {
        const double p = (static_cast<double>(i) + 0.5) / static_cast<double>(table.size());
        table[i] = static_cast<float>(acklamNormInv(p));
      }
      return table;
    }();
  return lut;
}

// Four independent standard normal samples for pixels (quad_u*4 + 0..3, v) from one hash.
inline uint64_t pixelNoiseQuadBits(uint64_t frame_seed, int quad_u, int v)
{
  const uint64_t key =
    (static_cast<uint64_t>(static_cast<uint32_t>(v)) << 32) |
    static_cast<uint64_t>(static_cast<uint32_t>(quad_u));
  return splitmix64(frame_seed ^ key);
}

inline double pixelGaussianAt(uint64_t frame_seed, int u, int v)
{
  const uint64_t bits = pixelNoiseQuadBits(frame_seed, u >> 2, v);
  const size_t idx = static_cast<size_t>((bits >> ((u & 3) * 12)) & 0xfffULL);
  return static_cast<double>(gaussianLut()[idx]);
}

struct PixelRoi
{
  int u0{0}, u1{-1};
  int v0{0}, v1{-1};
  bool empty() const {return u0 > u1 || v0 > v1;}
};

// Projects a world-frame sphere (center, radius) into conservative camera pixel bounds.
// Guaranteed superset of every pixel whose 3D point lies within radius of center.
inline PixelRoi projectSphereToPixelRoi(
  const Vec3 & center_world, double radius,
  const Vec3 & cam_origin_world, const Mat3 & r_body_to_world,
  const CamIntrinsics & k, int cols, int rows)
{
  if (cols <= 0 || rows <= 0 || !(k.fx > 0.0) || !(k.fy > 0.0) || !(radius >= 0.0)) {
    return {};
  }
  const Vec3 rel_world{
    center_world.x - cam_origin_world.x,
    center_world.y - cam_origin_world.y,
    center_world.z - cam_origin_world.z};
  const Vec3 rel_body = r_body_to_world.mulTranspose(rel_world);
  // Inverse of opticalRayToBody(ox, oy, oz) = (-oy, -ox, -oz) is itself.
  const Vec3 opt{-rel_body.y, -rel_body.x, -rel_body.z};
  if (opt.z + radius <= 0.1) {return {};}
  if (opt.z - radius <= 0.1) {return {0, cols - 1, 0, rows - 1};}

  const double z_lo = opt.z - radius;
  const double z_hi = opt.z + radius;
  const double x_lo = opt.x - radius;
  const double x_hi = opt.x + radius;
  const double y_lo = opt.y - radius;
  const double y_hi = opt.y + radius;

  const double u_min = k.cx + k.fx * std::min(x_lo / z_lo, x_lo / z_hi);
  const double u_max = k.cx + k.fx * std::max(x_hi / z_lo, x_hi / z_hi);
  const double v_min = k.cy + k.fy * std::min(y_lo / z_lo, y_lo / z_hi);
  const double v_max = k.cy + k.fy * std::max(y_hi / z_lo, y_hi / z_hi);

  constexpr int kPad = 2;
  const int iu0 = std::max(0, static_cast<int>(std::floor(u_min)) - kPad);
  const int iu1 = std::min(cols - 1, static_cast<int>(std::ceil(u_max)) + kPad);
  const int iv0 = std::max(0, static_cast<int>(std::floor(v_min)) - kPad);
  const int iv1 = std::min(rows - 1, static_cast<int>(std::ceil(v_max)) + kPad);
  return {iu0, iu1, iv0, iv1};
}

// Generation-stamped local 2D cell table for O(1) footprint compaction aligned to world cells.
struct FootprintCellQuotaGrid
{
  std::vector<uint32_t> gen;
  std::vector<uint8_t> count;
  std::vector<uint8_t> quad_mask;
  int origin_ix{0};
  int origin_iy{0};
  int dim{0};
  double cell_size{0.25};
  double inv_cell{4.0};
  uint32_t cur_gen{0};

  void reset(double center_x, double center_y, double max_radius_m, double cell_size_m)
  {
    cell_size = (cell_size_m > 0.0 && std::isfinite(cell_size_m)) ? cell_size_m : 0.25;
    inv_cell = 1.0 / cell_size;
    const int half_cells = std::max(
      8, std::min(512, static_cast<int>(std::ceil(max_radius_m * inv_cell)) + 4));
    const int new_dim = 2 * half_cells + 1;
    const int c_ix = worldToGrid(center_x, 0.0, cell_size);
    const int c_iy = worldToGrid(center_y, 0.0, cell_size);
    origin_ix = c_ix - half_cells;
    origin_iy = c_iy - half_cells;
    const size_t total = static_cast<size_t>(new_dim) * static_cast<size_t>(new_dim);
    if (dim != new_dim || gen.size() != total) {
      dim = new_dim;
      gen.assign(total, 0);
      count.assign(total, 0);
      quad_mask.assign(total, 0);
      cur_gen = 1;
    } else if (++cur_gen == 0) {
      std::fill(gen.begin(), gen.end(), 0);
      cur_gen = 1;
    }
  }

  // Accepts at most max_per_cell points per world cell.
  inline bool acceptCapped(double wx, double wy, uint8_t max_per_cell)
  {
    const int ix = worldToGrid(wx, 0.0, cell_size) - origin_ix;
    const int iy = worldToGrid(wy, 0.0, cell_size) - origin_iy;
    if (ix < 0 || ix >= dim || iy < 0 || iy >= dim) {return true;}
    const size_t idx = static_cast<size_t>(iy) * static_cast<size_t>(dim) + static_cast<size_t>(ix);
    if (gen[idx] != cur_gen) {
      gen[idx] = cur_gen;
      count[idx] = 1;
      quad_mask[idx] = 0;
      return true;
    }
    if (count[idx] >= max_per_cell) {return false;}
    ++count[idx];
    return true;
  }

  // Two-tier obstacle quota:
  //   1) Always accept the first point in each 2x2 sub-quadrant (uniform spatial coverage).
  //   2) Also accept until count reaches min_per_cell (preserves min_hit_area_m2 support).
  inline bool acceptObstacle(double wx, double wy, uint8_t min_per_cell)
  {
    const double qx = wx * inv_cell;
    const double qy = wy * inv_cell;
    const double fx = std::floor(qx);
    const double fy = std::floor(qy);
    const int ix = static_cast<int>(fx) - origin_ix;
    const int iy = static_cast<int>(fy) - origin_iy;
    if (ix < 0 || ix >= dim || iy < 0 || iy >= dim) {return true;}
    const int sub_x = (qx - fx) >= 0.5 ? 1 : 0;
    const int sub_y = (qy - fy) >= 0.5 ? 1 : 0;
    const uint8_t bit = static_cast<uint8_t>(1u << ((sub_y << 1) | sub_x));
    const size_t idx = static_cast<size_t>(iy) * static_cast<size_t>(dim) + static_cast<size_t>(ix);
    if (gen[idx] != cur_gen) {
      gen[idx] = cur_gen;
      count[idx] = 1;
      quad_mask[idx] = bit;
      return true;
    }
    const bool new_quad = (quad_mask[idx] & bit) == 0;
    if (!new_quad && count[idx] >= min_per_cell) {return false;}
    quad_mask[idx] |= bit;
    if (count[idx] < 255) {++count[idx];}
    return true;
  }
};

struct NadirProjectionConfig
{
  double h_min_m{0.15};
  double depth_noise_base_m{0.01};
  double depth_noise_ratio{0.005};
  int depth_noise_seed{0};
  int32_t epoch_id{-1};
  double depth_edge_m{0.5};
  double target_occlusion_floor_m{0.0};
  double min_obstacle_side_m{0.24};
  double fragment_merge_gap_m{1.5};
  double fragment_merge_dz_m{1.0};
  // Footprint compaction: <= 0 disables compaction (raw legacy behavior).
  double footprint_cell_size_m{0.25};
  int max_ground_points_per_cell{2};
  double obstacle_min_hit_area_m2{0.012};
  std::vector<CarVisualBox> car_visual_boxes;
  CarVisualBox car_visual_bounds;
  double car_visual_radius{0.0};
};

struct NadirProjectionScratch
{
  cv::Mat depth;
  cv::Mat mask;
  cv::Mat local_support;
  cv::Mat xs;
  cv::Mat ys;
  cv::Mat zs;
  std::vector<DepthGroundSample> ground_samples;
  std::vector<Vec3> car_support;
  std::vector<std::optional<Vec3>> ground_returns;
  std::vector<uint8_t> ground_block_boundary;
  std::vector<Vec3> free_points;
  std::vector<Vec3> occluded_points;
  std::vector<Vec3> self_points;
  FootprintCellQuotaGrid free_quota;
  FootprintCellQuotaGrid obs_quota;
  std::vector<size_t> selected_obstacle_indices;

  void ensureImageSize(int rows, int cols)
  {
    if (mask.rows != rows || mask.cols != cols) {
      mask.create(rows, cols, CV_8UC1);
      local_support.create(rows, cols, CV_8UC1);
      depth.create(rows, cols, CV_32FC1);
      xs.create(rows, cols, CV_32FC1);
      ys.create(rows, cols, CV_32FC1);
      zs.create(rows, cols, CV_32FC1);
    }
    mask.setTo(0);
    const size_t half_cols = static_cast<size_t>((cols + 1) / 2);
    if (ground_returns.size() != half_cols) {
      ground_returns.resize(half_cols);
      ground_block_boundary.assign(half_cols, 0);
    } else {
      for (auto & slot : ground_returns) {slot.reset();}
      std::fill(ground_block_boundary.begin(), ground_block_boundary.end(), static_cast<uint8_t>(0));
    }
  }
};

struct NadirCarHoldState
{
  double last_depth_stamp_s{-1.0};
  double last_car_registration_s{-1.0};
  std::optional<Vec3> last_car_offset_world;
  double last_full_registration_s{-1.0};
  std::optional<Vec3> last_full_offset_world;
};

struct NadirFrameResult
{
  bool ok{false};
  DepthGroundPlane ground;
  std::optional<Vec3> car_offset;
  bool registration_held{false};
  long depth_edge_rejected{0};
  int min_area_px{1};
  double cam_h_m{0.0};
  double max_publish_radius_m{0.0};
  Vec3 observer;
  CamPose leveled_pose;
  ComponentPoints comp_points;
  std::vector<Obb> obbs;
  std::vector<int> obb_labels;
};

inline bool validDepthWithEdge(
  const cv::Mat & raw, int u, int v, double depth_edge_m, float & d_out, long * edge_rejected = nullptr)
{
  const float d = raw.ptr<float>(v)[u];
  if (!(d >= 0.10f && d <= 100.0f)) {return false;}
  if (depth_edge_m > 0.0) {
    const float dr = raw.ptr<float>(v)[std::min(u + 1, raw.cols - 1)];
    const float dd = raw.ptr<float>(std::min(v + 1, raw.rows - 1))[u];
    if (std::abs(static_cast<double>(d) - static_cast<double>(dr)) > depth_edge_m ||
      std::abs(static_cast<double>(d) - static_cast<double>(dd)) > depth_edge_m)
    {
      if (edge_rejected != nullptr) {++(*edge_rejected);}
      return false;
    }
  }
  d_out = d;
  return true;
}

// Processes one nadir depth frame end-to-end (ground fit, car visual registration, fused
// leveling/classification pass, 3x3 local height support, CC + roof-band, and OBB aggregation).
// Output free/occluded/self points are stored in scratch.{free,occluded,self}_points.
inline NadirFrameResult processNadirDepthFrame(
  const cv::Mat & raw,
  int32_t stamp_sec, uint32_t stamp_nanosec, uint64_t frame_sequence,
  const CamIntrinsics & k,
  const CamPose & pose,
  bool have_car, const CamPose & car,
  const std::optional<Vec3> & target, double target_radius,
  const NadirProjectionConfig & cfg,
  NadirCarHoldState & hold_state,
  NadirProjectionScratch & scratch)
{
  NadirFrameResult out;
  if (raw.empty() || raw.type() != CV_32FC1 || !(k.fx > 0.0) || !(k.fy > 0.0)) {return out;}

  const double stamp = static_cast<double>(stamp_sec) + 1e-9 * static_cast<double>(stamp_nanosec);
  if (stamp < hold_state.last_depth_stamp_s) {hold_state = {};}
  hold_state.last_depth_stamp_s = stamp;

  const Mat3 r_body = quatToMat3(pose.body_q);
  const Vec3 camera = cameraWorldOrigin(pose);
  const FastCameraProjector raw_proj = FastCameraProjector::make(k, r_body, camera);

  const bool add_noise = (cfg.depth_noise_base_m > 0.0 || cfg.depth_noise_ratio > 0.0);
  const uint64_t frame_seed = add_noise ?
    makeFrameNoiseSeed(cfg.depth_noise_seed, cfg.epoch_id, frame_sequence) : 0ULL;

  // Stage 1: Fit ground plane using ONLY the 24x24 = 576 sampled pixels (no full-frame pass!).
  const int sample_rows = std::min(raw.rows, 24);
  const int sample_cols = std::min(raw.cols, 24);
  scratch.ground_samples.clear();
  scratch.ground_samples.reserve(static_cast<size_t>(sample_rows * sample_cols));
  for (int row = 0; row < sample_rows; ++row) {
    const int v = (2 * row + 1) * raw.rows / (2 * sample_rows);
    for (int col = 0; col < sample_cols; ++col) {
      const int u = (2 * col + 1) * raw.cols / (2 * sample_cols);
      float d_raw = 0.0f;
      if (!validDepthWithEdge(raw, u, v, cfg.depth_edge_m, d_raw)) {continue;}
      const double d = static_cast<double>(d_raw);
      const double sigma = cfg.depth_noise_base_m + cfg.depth_noise_ratio * d;
      const double sample = d + (add_noise && sigma > 0.0
        ? sigma * pixelGaussianAt(frame_seed, u, v) : 0.0);
      if (!(sample > 0.0) || !std::isfinite(sample)) {continue;}
      const Vec3 p = raw_proj.project(u, v, sample);
      const double sigma_z = std::abs((p.z - camera.z) / sample) *
        (cfg.depth_noise_base_m + cfg.depth_noise_ratio * sample);
      const int tile = 4 * (4 * row / sample_rows) + 4 * col / sample_cols;
      scratch.ground_samples.push_back({{p.x - camera.x, p.y - camera.y, p.z}, sigma_z, tile});
    }
  }

  const auto ground = estimateDepthGround(scratch.ground_samples);
  if (!ground) {return out;}
  out.ground = *ground;

  const auto registration = registerDepthGround(*ground, camera);
  const Mat3 r_level = quatToMat3(registration.leveling);
  const Mat3 r_lvl_body = mat3Mul(r_level, r_body);
  const FastCameraProjector lvl_proj = FastCameraProjector::make(
    k, r_lvl_body, registration.world_camera);

  const Quat to_car{-car.body_q.x, -car.body_q.y, -car.body_q.z, car.body_q.w};
  const Mat3 r_to_car = quatToMat3(to_car);
  const Mat3 r_car_body = quatToMat3(car.body_q);
  auto carLocal = [&](const Vec3 & world) -> Vec3 {
      return r_to_car.mul({
        world.x - car.body_pos.x, world.y - car.body_pos.y, world.z - car.body_pos.z});
    };
  const Vec3 car_camera = carLocal(registration.world_camera);

  const double max_slant = std::hypot(1.0,
    std::max(std::abs(k.cx), std::abs(raw.cols - 1 - k.cx)) / k.fx,
    std::max(std::abs(k.cy), std::abs(raw.rows - 1 - k.cy)) / k.fy);
  // Isometry identity: ||p - toProjected(car)|| == ||toWorld(p) - car||.
  auto nearCarLeveled = [&](const Vec3 & leveled, double noise_m) -> bool {
      const double dx = leveled.x - car.body_pos.x;
      const double dy = leveled.y - car.body_pos.y;
      const double dz = leveled.z - car.body_pos.z;
      const double r = cfg.car_visual_radius + kCarRegistrationLimitM + max_slant * noise_m;
      return dx * dx + dy * dy + dz * dz <= r * r;
    };

  // Stage 2: Estimate car visual offset within the projected 2D pixel ROI of the car sphere.
  PixelRoi car_roi;
  std::optional<CarVisualRegistration> car_registration;
  if (have_car) {
    const double car_dist_est = std::hypot(
      car.body_pos.x - registration.world_camera.x,
      car.body_pos.y - registration.world_camera.y,
      car.body_pos.z - registration.world_camera.z);
    const double max_sigma_est = kCarDepthSigma *
      (cfg.depth_noise_base_m + cfg.depth_noise_ratio * (car_dist_est + cfg.car_visual_radius + 3.0));
    const double roi_radius =
      cfg.car_visual_radius + kCarRegistrationLimitM + max_slant * max_sigma_est + 0.25;
    car_roi = projectSphereToPixelRoi(
      car.body_pos, roi_radius, registration.world_camera, r_lvl_body, k, raw.cols, raw.rows);

    scratch.car_support.clear();
    if (!car_roi.empty()) {
      for (int v = car_roi.v0; v <= car_roi.v1; ++v) {
        const Vec3 rrow = lvl_proj.rowRay(v);
        for (int u = car_roi.u0; u <= car_roi.u1; ++u) {
          float d_raw = 0.0f;
          if (!validDepthWithEdge(raw, u, v, cfg.depth_edge_m, d_raw)) {continue;}
          const double d = static_cast<double>(d_raw);
          const double sigma_raw = cfg.depth_noise_base_m + cfg.depth_noise_ratio * d;
          const double sample = d + (add_noise && sigma_raw > 0.0
            ? sigma_raw * pixelGaussianAt(frame_seed, u, v) : 0.0);
          if (!(sample > 0.0) || !std::isfinite(sample)) {continue;}
          const double ud = static_cast<double>(u);
          const Vec3 leveled{
            lvl_proj.origin.x + sample * (rrow.x + ud * lvl_proj.u_step.x),
            lvl_proj.origin.y + sample * (rrow.y + ud * lvl_proj.u_step.y),
            lvl_proj.origin.z + sample * (rrow.z + ud * lvl_proj.u_step.z)};
          const double sigma = cfg.depth_noise_base_m + cfg.depth_noise_ratio * sample;
          if (!nearCarLeveled(leveled, kCarDepthSigma * sigma)) {continue;}
          const Vec3 local = carLocal(leveled);
          const double band = std::clamp(1.5 * sigma, 0.07, 0.18);
          if (std::abs(local.z - cfg.car_visual_bounds.max.z) <= band) {
            scratch.car_support.push_back(local);
          }
        }
      }
      const double longitudinal_prior = hold_state.last_full_offset_world &&
        stamp - hold_state.last_full_registration_s <= kCarRegistrationHoldS
        ? r_to_car.mul(*hold_state.last_full_offset_world).x : 0.0;
      const auto previous_offset = hold_state.last_car_offset_world
        ? std::optional<Vec3>{r_to_car.mul(*hold_state.last_car_offset_world)} : std::nullopt;
      car_registration = estimateCarVisualOffset(
        scratch.car_support, cfg.car_visual_bounds, car_camera, longitudinal_prior, previous_offset);
    }
  }

  Vec3 world_offset{};
  if (car_registration) {
    out.car_offset = car_registration->offset;
    world_offset = r_car_body.mul(*out.car_offset);
    world_offset.z = 0.0;
    hold_state.last_car_offset_world = world_offset;
    hold_state.last_car_registration_s = stamp;
    if (car_registration->full) {
      hold_state.last_full_offset_world = world_offset;
      hold_state.last_full_registration_s = stamp;
    }
  } else if (have_car && hold_state.last_car_offset_world &&
    stamp >= hold_state.last_car_registration_s &&
    stamp - hold_state.last_car_registration_s <= kCarRegistrationHoldS)
  {
    world_offset = *hold_state.last_car_offset_world;
    out.registration_held = true;
  }

  const Vec3 offset = out.car_offset.value_or(r_to_car.mul(world_offset));
  const double car_lateral_tolerance = (out.car_offset || out.registration_held)
    ? kCarRegistrationResolutionM : 0.0;
  const Vec3 shifted_camera{car_camera.x - offset.x, car_camera.y - offset.y, car_camera.z};
  const Vec3 observer{
    registration.world_camera.x - world_offset.x,
    registration.world_camera.y - world_offset.y,
    registration.world_camera.z};
  out.observer = observer;

  const double cam_h = camera.z - ground->height_at_camera;
  out.cam_h_m = cam_h;
  const double gsd = gsdFromHeightAndFocal(cam_h, k.fx);
  out.min_area_px = (gsd > 0.0)
    ? minAreaPxForPhysicalSize(cfg.min_obstacle_side_m, gsd) : 1;

  // Conservative publish radius: strictly covers map_adapter's trustedRadius(camera.z).
  const double max_cam_h = std::max(cam_h, camera.z);
  const double max_pub_r = trustedRadius(max_cam_h, k.fx, raw.cols) + 0.35;
  out.max_publish_radius_m = max_pub_r;
  const bool compact_free =
    cfg.footprint_cell_size_m > 0.0 && cfg.max_ground_points_per_cell > 0 && max_pub_r > 0.0;
  const double max_pub_r_sq = max_pub_r * max_pub_r;
  if (compact_free) {
    scratch.free_quota.reset(observer.x, observer.y, max_pub_r, cfg.footprint_cell_size_m);
  }

  // Stage 3: Single fused full-image pass (edge filter + noise + leveled projection +
  // car/target occlusion + obstacle mask + compacted 2x2 ground returns).
  scratch.ensureImageSize(raw.rows, raw.cols);
  scratch.free_points.clear();
  scratch.occluded_points.clear();
  scratch.self_points.clear();
  if (scratch.free_points.capacity() < 40960) {scratch.free_points.reserve(40960);}

  const bool have_target = target.has_value();
  const Vec3 target_pos = have_target ? *target : Vec3{};
  const double target_r_sq = target_radius * target_radius;
  const double h_min = cfg.h_min_m;
  const double half_h_min = 0.5 * h_min;
  const double depth_edge = cfg.depth_edge_m;
  const double noise_base = cfg.depth_noise_base_m;
  const double noise_ratio = cfg.depth_noise_ratio;
  const double stale_target_floor = cfg.target_occlusion_floor_m;
  const uint8_t max_free_cell = static_cast<uint8_t>(
    std::clamp(cfg.max_ground_points_per_cell, 1, 255));
  const bool check_car = have_car && !car_roi.empty();
  const auto & g_lut = gaussianLut();

  long edge_rejected = 0;
  const int rows = raw.rows;
  const int cols = raw.cols;
  const int cols_m1 = cols - 1;
  const int rows_m1 = rows - 1;

  for (int v = 0; v < rows; ++v) {
    const float * raw_row = raw.ptr<float>(v);
    const float * raw_next = raw.ptr<float>(v < rows_m1 ? v + 1 : rows_m1);
    uint8_t * mrow = scratch.mask.ptr<uint8_t>(v);
    float * xrow = scratch.xs.ptr<float>(v);
    float * yrow = scratch.ys.ptr<float>(v);
    float * zrow = scratch.zs.ptr<float>(v);
    float * drow = scratch.depth.ptr<float>(v);

    const bool in_car_v = check_car && v >= car_roi.v0 && v <= car_roi.v1;
    const Vec3 rrow = lvl_proj.rowRay(v);
    double rx = rrow.x, ry = rrow.y, rz = rrow.z;
    const double ux = lvl_proj.u_step.x, uy = lvl_proj.u_step.y, uz = lvl_proj.u_step.z;

    int cached_quad = -1;
    uint64_t quad_bits = 0ULL;

    for (int u = 0; u < cols; ++u, rx += ux, ry += uy, rz += uz) {
      const size_t blk = static_cast<size_t>(u >> 1);
      const float d_f = raw_row[u];
      if (!(d_f >= 0.10f && d_f <= 100.0f)) {
        scratch.ground_block_boundary[blk] = 1;
        continue;
      }
      const double d = static_cast<double>(d_f);
      if (depth_edge > 0.0) {
        const float dr = raw_row[u < cols_m1 ? u + 1 : cols_m1];
        const float dd = raw_next[u];
        if (std::abs(d - static_cast<double>(dr)) > depth_edge ||
          std::abs(d - static_cast<double>(dd)) > depth_edge)
        {
          ++edge_rejected;
          scratch.ground_block_boundary[blk] = 1;
          continue;
        }
      }

      double sample = d;
      if (add_noise) {
        const double sigma_raw = noise_base + noise_ratio * d;
        if (sigma_raw > 0.0) {
          const int quad_u = u >> 2;
          if (quad_u != cached_quad) {
            quad_bits = pixelNoiseQuadBits(frame_seed, quad_u, v);
            cached_quad = quad_u;
          }
          const size_t lut_idx = static_cast<size_t>((quad_bits >> ((u & 3) * 12)) & 0xfffULL);
          sample = d + sigma_raw * static_cast<double>(g_lut[lut_idx]);
        }
      }
      if (!(sample > 0.0) || !std::isfinite(sample)) {
        scratch.ground_block_boundary[blk] = 1;
        continue;
      }

      const Vec3 leveled{
        lvl_proj.origin.x + sample * rx,
        lvl_proj.origin.y + sample * ry,
        lvl_proj.origin.z + sample * rz};

      bool is_self = false;
      if (in_car_v && u >= car_roi.u0 && u <= car_roi.u1) {
        const double tol = kCarDepthSigma * (noise_base + noise_ratio * sample);
        if (nearCarLeveled(leveled, tol)) {
          const Vec3 local = carLocal(leveled);
          const auto self = matchCarVisualReturn(
            {local.x - offset.x, local.y - offset.y, local.z}, shifted_camera,
            tol / sample, cfg.car_visual_boxes, car_lateral_tolerance);
          if (self) {
            is_self = true;
            const Vec3 anchor = r_car_body.mul(*self);
            scratch.self_points.push_back({
              car.body_pos.x + anchor.x, car.body_pos.y + anchor.y, car.body_pos.z + anchor.z});
          }
        }
      }

      const Vec3 aligned{
        leveled.x - world_offset.x, leveled.y - world_offset.y, leveled.z};

      bool moving_target = false;
      if (have_target) {
        const double tdx = aligned.x - target_pos.x;
        const double tdy = aligned.y - target_pos.y;
        const double tdz = aligned.z - target_pos.z;
        moving_target = (tdx * tdx + tdy * tdy + tdz * tdz) <= target_r_sq;
      }
      const bool stale_target_candidate = !have_target && stale_target_floor > 0.0 &&
        aligned.z >= stale_target_floor && sample < 6.0;

      if (is_self || moving_target || stale_target_candidate) {
        scratch.occluded_points.push_back(aligned);
        scratch.ground_block_boundary[blk] = 1;
      } else if (aligned.z > h_min) {
        mrow[u] = 255;
        xrow[u] = static_cast<float>(aligned.x);
        yrow[u] = static_cast<float>(aligned.y);
        zrow[u] = static_cast<float>(aligned.z);
        drow[u] = static_cast<float>(sample);
        scratch.ground_block_boundary[blk] = 1;
      } else if (std::abs(aligned.z) <= half_h_min) {
        auto & slot = scratch.ground_returns[blk];
        if (!slot) {slot = aligned;}
      }
    }

    // Flush 2x2 ground-return blocks with adaptive O(1) spatial compaction:
    // open ground needs 1 point per 0.25 m cell; boundary/mixed blocks keep up to max_free_cell (2).
    if ((v & 1) != 0 || v + 1 == rows) {
      const size_t n_blks = scratch.ground_returns.size();
      for (size_t blk = 0; blk < n_blks; ++blk) {
        auto & slot = scratch.ground_returns[blk];
        const uint8_t is_boundary = scratch.ground_block_boundary[blk];
        scratch.ground_block_boundary[blk] = 0;
        if (!slot) {continue;}
        const Vec3 pt = *slot;
        slot.reset();
        if (compact_free) {
          const double dx = pt.x - observer.x;
          const double dy = pt.y - observer.y;
          if (dx * dx + dy * dy > max_pub_r_sq) {continue;}
          const uint8_t quota = is_boundary ? max_free_cell : static_cast<uint8_t>(1);
          if (!scratch.free_quota.acceptCapped(pt.x, pt.y, quota)) {continue;}
        }
        scratch.free_points.push_back(pt);
      }
    }
  }
  out.depth_edge_rejected = edge_rejected;

  // Stage 4: Local 3x3 height support within depth-noise band (ADR-0064).
  cv::medianBlur(scratch.mask, scratch.local_support, 3);
  const double world_cam_z = registration.world_camera.z;
  for (int v = 0; v < rows; ++v) {
    uint8_t * mrow = scratch.mask.ptr<uint8_t>(v);
    const uint8_t * srow = scratch.local_support.ptr<uint8_t>(v);
    const float * zrow = scratch.zs.ptr<float>(v);
    const float * drow = scratch.depth.ptr<float>(v);
    for (int u = 0; u < cols; ++u) {
      if (!mrow[u] || srow[u]) {continue;}
      const double dv = static_cast<double>(drow[u]);
      const double zv = static_cast<double>(zrow[u]);
      const double sigma_z = std::abs((zv - world_cam_z) / dv) *
        (noise_base + noise_ratio * dv);
      if (zv - h_min <= 3.0 * sigma_z) {mrow[u] = 0;}
    }
  }

  FragmentMergeParams merge;
  merge.max_gap_m = cfg.fragment_merge_gap_m;
  merge.max_dz_m = cfg.fragment_merge_dz_m;
  merge.min_fragment_area_px = minAreaPxForPhysicalSize(0.5 * cfg.min_obstacle_side_m, gsd);
  out.comp_points = collectComponentPoints(
    scratch.mask, scratch.xs, scratch.ys, scratch.zs, out.min_area_px, merge, &scratch.depth);
  out.obbs = aggregateObbs(out.comp_points, out.min_area_px, &out.obb_labels);

  out.leveled_pose = CamPose{registration.world_camera, quatMul(registration.leveling, pose.body_q)};
  out.ok = true;
  return out;
}

// Selects kept obstacle point indices from comp_points with optional two-tier 0.25 m cell
// compaction (preserving min_hit_area_m2 support and 4-quadrant geometric coverage).
inline void selectObstacleFootprintIndices(
  const ComponentPoints & comp_points,
  const Vec3 & observer,
  double cam_h_m,
  const CamIntrinsics & k,
  double max_publish_radius_m,
  const NadirProjectionConfig & cfg,
  NadirProjectionScratch & scratch)
{
  scratch.selected_obstacle_indices.clear();
  const size_t n = comp_points.points.size();
  const bool compact = cfg.footprint_cell_size_m > 0.0 && max_publish_radius_m > 0.0;
  const double max_r_sq = max_publish_radius_m * max_publish_radius_m;

  uint8_t min_per_cell = 4;
  if (compact && cam_h_m > 0.0 && k.fx > 0.0 && k.fy > 0.0) {
    const double pixels_m2 = (cam_h_m * cam_h_m) / (k.fx * k.fy);
    if (pixels_m2 > 0.0 && std::isfinite(pixels_m2)) {
      const int needed = static_cast<int>(std::ceil(cfg.obstacle_min_hit_area_m2 / pixels_m2));
      min_per_cell = static_cast<uint8_t>(std::clamp(needed, 4, 64));
    }
    scratch.obs_quota.reset(observer.x, observer.y, max_publish_radius_m, cfg.footprint_cell_size_m);
  }

  scratch.selected_obstacle_indices.reserve(compact ? std::min<size_t>(n, 65536) : n);
  for (size_t idx = 0; idx < n; ++idx) {
    if (!comp_points.isKept(idx)) {continue;}
    const auto & cp = comp_points.points[idx];
    if (!std::isfinite(cp.x) || !std::isfinite(cp.y)) {continue;}
    if (compact) {
      const double dx = static_cast<double>(cp.x) - observer.x;
      const double dy = static_cast<double>(cp.y) - observer.y;
      if (dx * dx + dy * dy > max_r_sq) {continue;}
      if (!scratch.obs_quota.acceptObstacle(cp.x, cp.y, min_per_cell)) {continue;}
    }
    scratch.selected_obstacle_indices.push_back(idx);
  }
}

}  // namespace agc_perception

#endif  // AGC_PERCEPTION__NADIR_PROJECTION_CORE_HPP_
