// map_adapter_core —— 零 ROS 依赖的感知地图纯核（证据融合 / 实例跟踪 / 双源降级仲裁 / 规划风险派生）。
// 见 ADR-0035 / ADR-0063 / ADR-0064。
#ifndef AGC_PERCEPTION__MAP_ADAPTER_CORE_HPP_
#define AGC_PERCEPTION__MAP_ADAPTER_CORE_HPP_

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <limits>
#include <optional>
#include <set>
#include <sstream>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "agc_perception/camera_geometry.hpp"
#include "agc_perception/car_lidar_geometry.hpp"
#include "agc_perception/footprint_geometry.hpp"
#include "agc_perception/log_odds_grid.hpp"
#include "agc_perception/map_adapter_types.hpp"
#include "agc_perception/multi_res_grid.hpp"
#include "agc_perception/obstacle_instances.hpp"
#include "agc_perception/point_uncertainty.hpp"

namespace agc_perception
{

class MapAdapterCore
{
public:
  explicit MapAdapterCore(const MapAdapterConfig & cfg, bool map_file_missing = false)
  : cfg_(cfg)
  {
    cfg_.validateOrThrow(map_file_missing);
    InstanceParams ip;
    ip.confirm_hits = std::max(1, cfg_.instance_confirm_hits);
    ip.expire_misses = std::max(0, cfg_.instance_expire_misses);
    ip.associate_gate_m = std::max(0.0, cfg_.instance_associate_gate_m);
    ip.max_track_points = static_cast<size_t>(std::max(0, cfg_.instance_track_points));
    instances_.setParams(ip);
  }

  const MapAdapterConfig & config() const {return cfg_;}
  const PlanningGridOutput & planningGrid() const {return grid_;}
  const std::vector<int8_t> & evidenceData() const {return evidence_data_;}
  const MultiResGeometry & perceptionGeo() const {return perception_geo_;}
  const GroundSnapshotOutput & groundSnapshot() const {return ground_snapshot_;}
  const CellMetaOutput & cellMeta() const {return cell_meta_;}
  uint64_t updateSeq() const {return update_seq_;}
  long unchangedRebuilds() const {return unchanged_rebuilds_;}
  long selfRejected() const {return self_rejected_;}
  const InstanceTracker & instanceTracker() const {return instances_;}
  const std::vector<uint8_t> & evidenceSources() const {return evidence_sources_;}

  bool cameraCurrent(double time) const
  {
    const double age = time - last_source_s_;
    return have_source_ && age >= 0.0 && age <= cfg_.source_max_age_s;
  }

  bool lidarCurrent(double time) const
  {
    const double age = time - last_lidar_s_;
    return last_lidar_s_ >= 0.0 && age >= 0.0 && age <= cfg_.lidar_source_max_age_s;
  }

  void onSelfOdom(
    double stamp_s, int64_t stamp_ns, double x, double y, double z,
    const Quat & q, bool frame_ok)
  {
    if (!cfg_.self_filter_enabled) {return;}
    self_x_ = x;
    self_y_ = y;
    const double q_norm = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
    self_yaw_ = std::atan2(
      2.0 * (q.w * q.z + q.x * q.y),
      1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    if (stamp_ns < 0) {
      have_self_ = false;
      return;
    }
    self_stamp_s_ = stamp_s;
    self_stamp_ns_ = stamp_ns;
    have_self_ = frame_ok && stamp_ns > 0 &&
      std::isfinite(self_x_) && std::isfinite(self_y_) && std::isfinite(z) &&
      std::isfinite(self_yaw_) &&
      std::fabs(q_norm - 1.0) <= 1e-2;
  }

  void onCameraInfo(const CamIntrinsics & intr, int width, int height)
  {
    if (!(intr.fx > 0.0) || !(intr.fy > 0.0) || width <= 0 || height <= 0) {return;}
    if (!std::isfinite(intr.cx) || !std::isfinite(intr.cy)) {return;}
    cam_intrinsics_ = intr;
    cam_w_ = width;
    cam_h_ = height;
    have_cam_info_ = true;
  }

  // 返回 true 表示 ground_snapshot 已刷新、调用方可立即发布。
  bool onFootprints(const FootprintFrameInput & msg, double arrival_s)
  {
    if (!cfg_.sourceEnabled(kOverheadSourceId) || !msg.frame_ok || msg.stamp_ns < 0 ||
      !cfg_.cameraFrameSizeOk(msg.points.size(), msg.self_occlusion_points.size())) {return false;}
    const bool depth_source = msg.is_depth;
    if (depth_source && (msg.point_class.size() != msg.points.size() ||
      msg.point_instance_id.size() != msg.points.size())) {return false;}
    const double frame_stamp_s = msg.stamp_s;
    if (!(frame_stamp_s > 0.0 && (!have_source_ || frame_stamp_s > last_source_s_) &&
      arrival_s >= frame_stamp_s &&
      arrival_s - frame_stamp_s <= cfg_.source_max_age_s)) {return false;}

    if (last_fp_arrival_s_ > 0.0) {
      const double dt = arrival_s - last_fp_arrival_s_;
      if (dt > 1e-3 && dt < 1.0) {
        const double inst = 1.0 / dt;
        observed_frame_hz_ = 0.9 * observed_frame_hz_ + 0.1 * inst;
      }
    }
    last_fp_arrival_s_ = arrival_s;
    ensureAccum();
    if (accum_.empty() || cfg_.resolution <= 0.0) {return false;}
    accum_.beginFrame(++frame_idx_);

    if (!perceptionGeometry()) {return false;}
    const int width = perception_geo_.fine_width;
    const int height = perception_geo_.fine_height;
    if (width <= 0 || height <= 0) {return false;}
    const double fres = cfg_.perception_resolution;

    const auto & pose = msg.camera_pose;
    bool have_car_pose = cfg_.self_filter_enabled && msg.car_pose.has_value();
    double car_x = self_x_, car_y = self_y_, car_yaw = self_yaw_;
    if (have_car_pose) {
      car_x = msg.car_pose->body_pos.x;
      car_y = msg.car_pose->body_pos.y;
      const auto & q = msg.car_pose->body_q;
      car_yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    }
    if (!have_car_pose && have_self_) {
      const double self_age = arrival_s - self_stamp_s_;
      have_car_pose = self_age >= 0.0 && self_age <= cfg_.self_filter_odom_max_age_s;
      car_x = self_x_;
      car_y = self_y_;
      car_yaw = self_yaw_;
    }

    Vec3 cam_origin;
    if (!cameraGroundPoint(pose, cam_origin)) {
      ++hit_skipped_frames_;
      accum_.markStale(frame_idx_, staleAfterFrames());
      ++evidence_frames_;
      return false;
    }
    const Vec3 cam_world = cameraWorldOrigin(pose);
    const double trusted_r = trustedRadius(cam_world.z, cam_intrinsics_.fx, cam_w_);
    last_trusted_r_ = trusted_r;
    if (depth_source && (!have_cam_info_ || !(trusted_r > 0.0) ||
      !footprintPlausible(
        footprintFromCamera(pose, cam_intrinsics_, cam_w_, cam_h_),
        cam_world.z, cam_intrinsics_.fx, cam_w_))) {return false;}
    if (depth_source && std::isfinite(msg.observer_origin.x) &&
      std::isfinite(msg.observer_origin.y) && std::isfinite(msg.observer_origin.z) &&
      msg.observer_origin.z > 0.0)
    {
      cam_origin.x += msg.observer_origin.x - cam_world.x;
      cam_origin.y += msg.observer_origin.y - cam_world.y;
    }
    if (have_source_ && (frame_stamp_s - last_source_s_ > 30.0 ||
      depth_source != last_camera_is_depth_)) {instances_.clear();}
    if (!cameraCurrent(arrival_s)) {
      cam_contiguous_s_ = arrival_s;
    }
    have_source_ = true;
    last_camera_is_depth_ = depth_source;
    last_source_s_ = frame_stamp_s;
    self_observed_cells_.clear();
    self_rejected_ = 0;
    self_observation_stamp_s_ = frame_stamp_s;
    self_observation_stamp_ns_ = msg.stamp_ns;

    long hit_raw = 0;
    long hit_dup = 0;
    long hit_rejected = 0;
    long hit_weak = 0;
    long sigma_rejected_cells = 0;
    const size_t n_cells = static_cast<size_t>(width) * height;
    auto & patch = overhead_patch_;
    patch.stamp_s = frame_stamp_s;
    auto & obstacle_mask = patch.self_occlusion_mask;
    obstacle_mask.assign(n_cells, 0);
    patch.hits.clear();
    patch.free_rays.clear();
    candidate_cells_.clear();

    const size_t n_pts_msg = msg.points.size();
    const bool have_cov = msg.point_cov_xx.size() == n_pts_msg &&
      msg.point_cov_xy.size() == n_pts_msg && msg.point_cov_yy.size() == n_pts_msg;
    if (have_cov) {++frames_with_cov_;}

    const auto add_point = [&](const Point3 & p, double sigma_m, bool self) {
      if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {return;}
      if (trusted_r > 0.0 &&
        std::hypot(p.x - cam_origin.x, p.y - cam_origin.y) > trusted_r)
      {
        ++hit_rejected;
        return;
      }
      int ix, iy;
      if (!worldToGridChecked(p.x, cfg_.origin_x, fres, ix) ||
        !worldToGridChecked(p.y, cfg_.origin_y, fres, iy) ||
        ix < 0 || iy < 0 || ix >= width || iy >= height) {return;}
      const size_t idx = static_cast<size_t>(iy) * width + ix;
      if (self && cfg_.self_filter_enabled) {
        if (!have_car_pose || !insideSelfFootprint(
            p.x, p.y, car_x, car_y, car_yaw,
            cfg_.self_filter_half_length_m, cfg_.self_filter_half_width_m))
        {
          ++self_rejected_;
          return;
        }
        if (!obstacle_mask[idx] && msg.frame_ok) {
          self_observed_cells_.push_back(idx);
        }
        obstacle_mask[idx] |= kCameraSelfOcclusion;
        return;
      }
      ++hit_raw;
      accum_.addFramePoint(idx, p.z, sigma_m);
      if (obstacle_mask[idx]) {++hit_dup; return;}
      obstacle_mask[idx] = kCameraObstacleCandidate;
      candidate_cells_.push_back(idx);
    };

    for (size_t pi = 0; pi < n_pts_msg; ++pi) {
      if (depth_source && msg.point_class[pi] >= 4) {continue;}
      double sigma_m = -1.0;
      if (have_cov) {
        Cov2 c;
        c.xx = static_cast<double>(msg.point_cov_xx[pi]);
        c.xy = static_cast<double>(msg.point_cov_xy[pi]);
        c.yy = static_cast<double>(msg.point_cov_yy[pi]);
        sigma_m = c.sigmaMajor();
      }
      add_point(msg.points[pi], sigma_m, false);
    }
    for (const auto & point : msg.self_occlusion_points) {
      add_point(point, -1.0, true);
    }

    const double pixels_m2 = cam_world.z * cam_world.z /
      (cam_intrinsics_.fx * cam_intrinsics_.fy);
    for (size_t idx : candidate_cells_) {
      const int n_pts = accum_.framePoints(idx);
      const int x = static_cast<int>(idx % width), y = static_cast<int>(idx / width);
      int support = 0;
      for (int ny = std::max(0, y - 1); ny <= std::min(height - 1, y + 1); ++ny) {
        for (int nx = std::max(0, x - 1); nx <= std::min(width - 1, x + 1); ++nx) {
          support += accum_.framePoints(static_cast<size_t>(ny) * width + nx);
        }
      }
      if (depth_source && !(n_pts > 0 && support * pixels_m2 >= cfg_.min_hit_area_m2)) {
        ++hit_weak;
        continue;
      }
      const double z_spread = accum_.frameZSpread(idx);
      if (!accum_.frameDepthConsistent(idx)) {
        ++hit_weak;
        continue;
      }
      if (cfg_.sigma_reject_ratio > 0.0 && cfg_.perception_resolution > 0.0) {
        const double s = accum_.frameSigmaMax(idx);
        if (s >= 0.0 && s > cfg_.sigma_reject_ratio * cfg_.perception_resolution) {
          ++sigma_rejected_cells;
          ++hit_weak;
          continue;
        }
      }
      if (cfg_.max_hit_z_spread_m > 0.0 && z_spread > cfg_.max_hit_z_spread_m) {
        ++hit_weak;
        continue;
      }
      patch.hits.push_back(idx);
    }

    updateInstances(msg);
    const long hit_n = static_cast<long>(patch.hits.size());
    footprint_points_ += hit_raw;
    footprint_hits_ += hit_n;
    footprint_dups_ += hit_dup;
    hit_rejected_ = hit_rejected;
    hit_weak_cells_ = hit_weak;
    sigma_rejected_cells_ = sigma_rejected_cells;

    if (!visible_mask_.empty()) {
      std::fill(visible_mask_.begin(), visible_mask_.end(), static_cast<char>(0));
    }
    if (cfg_.carve_enabled && depth_source) {
      visible_mask_.resize(n_cells, 0);
      std::vector<size_t> ground_cells;
      for (size_t pi = 0; pi < msg.points.size(); ++pi) {
        if (msg.point_class[pi] != 5) {continue;}
        const auto & p = msg.points[pi];
        if (!std::isfinite(p.z) || std::abs(p.z) > 0.6 ||
          !(trusted_r > 0.0) || std::hypot(p.x - cam_origin.x, p.y - cam_origin.y) > trusted_r)
        {
          continue;
        }
        int ix, iy;
        if (!worldToGridChecked(p.x, cfg_.origin_x, fres, ix) ||
          !worldToGridChecked(p.y, cfg_.origin_y, fres, iy) ||
          ix < 0 || iy < 0 || ix >= width || iy >= height) {continue;}
        const size_t idx = static_cast<size_t>(iy) * width + ix;
        if (!visible_mask_[idx]) {ground_cells.push_back(idx);}
        if (visible_mask_[idx] < 2) {++visible_mask_[idx];}
      }
      for (size_t idx : ground_cells) {
        const auto mask = obstacle_mask[idx];
        if ((mask & kCameraSelfOcclusion) ||
          ((mask & kCameraObstacleCandidate) &&
          (visible_mask_[idx] < 2 || accum_.framePoints(idx) != 1))) {continue;}
        patch.free_rays.push_back(idx);
      }
    }
    applyEvidencePatch(patch);
    if (cfg_.carve_enabled && depth_source) {
      for (size_t idx : patch.hits) {visible_mask_[idx] = 1;}
    } else if (cfg_.carve_enabled) {
      // Legacy synthetic footprints retain their prior ray model (not used by nadir_depth).
      carveNegativeEvidence(msg.points, msg.self_occlusion_points, pose);
    }

    accum_.markStale(frame_idx_, staleAfterFrames());
    if (!depth_source && cfg_.decay_inside_footprint_only && have_cam_info_) {
      const auto fp = footprintFromCamera(pose, cam_intrinsics_, cam_w_, cam_h_);
      if (fp.valid) {
        const Vec3 deco = cameraWorldOrigin(pose);
        const double dec_trusted_r = trustedRadius(deco.z, cam_intrinsics_.fx, cam_w_);
        const int i0 = std::max(0, worldToGrid(
          std::min({fp.corners[0].x, fp.corners[1].x,
            fp.corners[2].x, fp.corners[3].x}), cfg_.origin_x, fres));
        const int i1 = std::min(width - 1, worldToGrid(
          std::max({fp.corners[0].x, fp.corners[1].x,
            fp.corners[2].x, fp.corners[3].x}), cfg_.origin_x, fres));
        const int j0 = std::max(0, worldToGrid(
          std::min({fp.corners[0].y, fp.corners[1].y,
            fp.corners[2].y, fp.corners[3].y}), cfg_.origin_y, fres));
        const int j1 = std::min(height - 1, worldToGrid(
          std::max({fp.corners[0].y, fp.corners[1].y,
            fp.corners[2].y, fp.corners[3].y}), cfg_.origin_y, fres));
        accum_.decayMissInBox(i0, j0, i1, j1,
          [&](size_t, int i, int j) {
            const double wx = cfg_.origin_x + (i + 0.5) * fres;
            const double wy = cfg_.origin_y + (j + 0.5) * fres;
            if (!footprintContains(fp, wx, wy)) {return false;}
            if (dec_trusted_r > 0.0 &&
              std::hypot(wx - deco.x, wy - deco.y) > dec_trusted_r)
            {
              return false;
            }
            return true;
          });
      } else {
        ++decay_skipped_frames_;
      }
    } else if (!depth_source) {
      ++decay_skipped_frames_;
    }

    ++evidence_frames_;
    if (cfg_.self_filter_enabled && grid_.valid) {
      const int factor = perception_geo_.factor;
      const int coarse_width = perception_geo_.coarseWidth();
      for (const size_t idx : candidate_cells_) {
        const size_t coarse = (idx / width / factor) * coarse_width + idx % width / factor;
        if (coarse < grid_.data.size()) {pending_external_.insert(coarse);}
      }
    }
    return refreshGroundSnapshot(arrival_s);
  }

  // 返回 true 表示 ground_snapshot 已刷新、调用方可立即发布。
  bool onLidar(const LidarScanInput & scan, double arrival_s)
  {
    if (!cfg_.sourceEnabled(kGroundNearfieldSourceId) ||
      scan.points.size() > static_cast<size_t>(cfg_.lidar_max_points)) {return false;}
    const double stamp = scan.stamp_s;
    const double age = arrival_s - stamp;
    if (!(stamp > 0.0) || stamp <= last_lidar_s_ || !(age >= 0.0 && age <= cfg_.lidar_source_max_age_s)) {
      return false;
    }
    if (!(scan.base_world_z >= 0.0 && scan.base_world_z <= 0.25)) {return false;}
    const auto & lidar_origin = scan.world_from_lidar.body_pos;
    const double fres = cfg_.perception_resolution;
    ensureAccum();
    if (lidar_accum_.empty()) {return false;}

    CarLidarParams params;
    params.h_min_m = cfg_.lidar_h_min_m;
    params.h_top_m = cfg_.lidar_h_top_m;
    params.self_half_length_m = cfg_.self_filter_half_length_m;
    params.self_half_width_m = cfg_.self_filter_half_width_m;
    std::set<size_t> hits, clears;
    const auto cell = [&](double px, double py) -> std::optional<size_t> {
      int gx, gy;
      if (!worldToGridChecked(lidar_origin.x + px, cfg_.origin_x, fres, gx) ||
        !worldToGridChecked(lidar_origin.y + py, cfg_.origin_y, fres, gy) ||
        gx < 0 || gy < 0 || gx >= perception_geo_.fine_width || gy >= perception_geo_.fine_height)
      {return std::nullopt;}
      return static_cast<size_t>(gy) * perception_geo_.fine_width + gx;
    };

    bool have_finite_return = false;
    for (const auto & pt : scan.points) {
      const double range = std::hypot(pt.x, pt.y, pt.z);
      if (!(range >= 0.2 && range <= 20.0)) {continue;}
      have_finite_return = true;
      const auto body = rotateByQuat(scan.body_from_lidar.body_q, {pt.x, pt.y, pt.z});
      const auto & mount = scan.body_from_lidar.body_pos;
      const LidarPoint p{body.x + mount.x, body.y + mount.y, body.z + mount.z};
      if (insideSelfEnvelope(p, params)) {continue;}
      const auto ray = rotateByQuat(scan.world_from_lidar.body_q, {pt.x, pt.y, pt.z});
      const double endpoint_h = lidar_origin.z + ray.z;
      const LidarPoint world_return{ray.x, ray.y, endpoint_h};
      if (inObstacleHeightBand(world_return, params)) {
        if (const auto idx = cell(ray.x, ray.y)) {hits.insert(*idx);}
        continue;
      }
      const double horizontal = std::hypot(ray.x, ray.y);
      if (!(horizontal > 0.0) || ray.z >= 0.0 || std::abs(endpoint_h) > params.ground_tol_m) {
        continue;
      }
      const auto segment = freeSegmentFromGroundReturn(
        lidar_origin.z, std::atan2(-ray.z, horizontal), endpoint_h,
        std::max(0.0, params.h_min_m - endpoint_h), horizontal + 1e-6);
      if (!segment) {continue;}
      for (double d = segment->start_m; d < horizontal; d += 0.25 * fres) {
        if (const auto idx = cell(d / horizontal * ray.x, d / horizontal * ray.y)) {
          clears.insert(*idx);
        }
      }
    }
    if (!have_finite_return) {return false;}
    const ObstacleEvidencePatch patch{kGroundNearfieldSourceId, ObstacleSourceRole::kGroundNearfield,
      stamp, {hits.begin(), hits.end()}, {clears.begin(), clears.end()}, {}};
    applyEvidencePatch(patch);
    if (!hits.empty() || !cameraCurrent(arrival_s)) {
      return refreshGroundSnapshot(arrival_s);
    }
    return false;
  }

private:
  void applyEvidencePatch(const ObstacleEvidencePatch & patch)
  {
    if (!cfg_.sourceEnabled(patch.source_id)) {return;}
    if (patch.role == ObstacleSourceRole::kOverhead) {
      for (const auto idx : patch.hits) {accum_.observeHit(idx);}
      for (const auto idx : patch.free_rays) {
        if (!accum_.hitThisFrame(idx) && !(patch.self_occlusion_mask[idx] & kCameraSelfOcclusion)) {
          accum_.observeMiss(idx);
          ++carve_cells_;
        }
      }
      return;
    }

    last_lidar_s_ = patch.stamp_s;
    lidar_accum_.beginFrame(++lidar_frame_idx_);
    for (const auto idx : patch.hits) {
      lidar_accum_.observeHit(idx);
      lidar_last_hit_s_[idx] = patch.stamp_s;
      const size_t width = perception_geo_.fine_width, factor = perception_geo_.factor;
      const size_t cx = idx % width / factor, cy = idx / width / factor;
      if (cx < static_cast<size_t>(perception_geo_.coarseWidth()) &&
        cy < static_cast<size_t>(perception_geo_.coarseHeight()))
      {
        const size_t coarse = cy * perception_geo_.coarseWidth() + cx;
        if (cfg_.self_filter_enabled && grid_.valid && coarse < grid_.data.size()) {
          pending_external_.insert(coarse);
        }
      }
    }
    for (const auto idx : patch.free_rays) {
      if (lidar_accum_.hitThisFrame(idx)) {continue;}
      lidar_accum_.observeMiss(idx);
      lidar_last_clear_s_[idx] = patch.stamp_s;
    }
  }

public:
  void resetObservations()
  {
    have_source_ = have_self_ = false;
    last_source_s_ = last_lidar_s_ = last_fp_arrival_s_ = -1.0;
    accum_ = {};
    lidar_accum_ = {};
    instances_.clear();
    instance_cells_.clear();
    instance_cell_owner_.clear();
    instance_cell_confidence_.clear();
    evidence_data_.clear();
    ground_base_fine_.clear();
    self_observed_cells_.clear();
    ground_snapshot_ = {};
    pending_external_.clear();
  }

  MapTickOutput tick(
    double time_s, int64_t stamp_ns, bool check_clock_jump = true, bool build_cell_meta = true)
  {
    MapTickOutput out;
    if (check_clock_jump && time_s < previous_tick_s_) {
      out.clock_moved_backward = true;
      out.previous_tick_s = previous_tick_s_;
      resetObservations();
    }
    if (check_clock_jump) {
      previous_tick_s_ = time_s;
    }

    (void)stamp_ns;
    out.changed = rebuild(time_s, &out.diag, &out.error_message);
    out.geometry_ok = geometry_ok_;
    out.grid_valid = grid_.valid;
    if (!grid_.valid) {
      out.valid = false;
      return out;
    }

    auto & src = out.source_status;
    src.cam_valid = geometry_ok_ && cameraCurrent(time_s);
    src.lidar_valid = geometry_ok_ && lidarCurrent(time_s);
    src.cam_age_s = have_source_ && time_s >= last_source_s_ ? time_s - last_source_s_ : -1.0;
    src.lidar_age_s = last_lidar_s_ >= 0.0 && time_s >= last_lidar_s_ ? time_s - last_lidar_s_ : -1.0;
    const bool recovered = !src.lidar_valid || (time_s - cam_contiguous_s_ >= 1.0);
    src.mode =
      (src.cam_valid && recovered ? static_cast<uint8_t>(MapSourceMode::kCamOnly)
                                  : static_cast<uint8_t>(MapSourceMode::kInvalid)) |
      (src.lidar_valid ? static_cast<uint8_t>(MapSourceMode::kLidarOnly)
                       : static_cast<uint8_t>(MapSourceMode::kInvalid));
    out.valid = src.cam_valid || src.lidar_valid;

    if (cfg_.self_filter_enabled) {
      updateExternalCandidates();
      pending_external_.clear();
    }

    out.has_evidence = !evidence_data_.empty() && perception_geo_.valid();
    out.has_cell_meta = build_cell_meta ? buildCellMeta(time_s) : false;
    return out;
  }

private:
  void updateInstances(const FootprintFrameInput & msg)
  {
    instances_.setClock(msg.stamp_s);
    instances_.beginFrame();
    instance_group_xs_.clear();
    instance_group_ys_.clear();
    instance_group_zs_.clear();
    instance_ids_.clear();

    const size_t n = msg.points.size();
    const bool have_ids = (msg.point_instance_id.size() == n);
    if (!have_ids) {
      for (size_t i = 0; i < instances_.instances().size(); ++i) {
        instances_.miss(static_cast<int>(i));
      }
      instance_tracked_ = 0;
      return;
    }

    std::unordered_map<std::string, size_t> slot;
    for (size_t i = 0; i < n; ++i) {
      const std::string & id = msg.point_instance_id[i];
      if (id.empty()) {continue;}
      auto it = slot.find(id);
      size_t gi = 0;
      if (it == slot.end()) {
        gi = instance_ids_.size();
        slot.emplace(id, gi);
        instance_ids_.push_back(id);
        instance_group_xs_.emplace_back();
        instance_group_ys_.emplace_back();
        instance_group_zs_.emplace_back();
      } else {
        gi = it->second;
      }
      instance_group_xs_[gi].push_back(msg.points[i].x);
      instance_group_ys_[gi].push_back(msg.points[i].y);
      instance_group_zs_[gi].push_back(msg.points[i].z);
    }

    std::vector<int> matched(instances_.instances().size(), -1);
    InstanceFitParams fit;
    for (size_t gi = 0; gi < instance_ids_.size(); ++gi) {
      InstanceObservation obs;
      if (!fitInstanceObservation(
          instance_group_xs_[gi], instance_group_ys_[gi], instance_group_zs_[gi], fit, obs))
      {
        continue;
      }
      const int idx = instances_.associate(obs.cx, obs.cy);
      if (idx >= 0) {
        instances_.absorb(idx, obs);
        matched[static_cast<size_t>(idx)] = static_cast<int>(gi);
      } else {
        instances_.spawn(obs);
        matched.push_back(static_cast<int>(gi));
      }
    }
    for (size_t i = 0; i < matched.size(); ++i) {
      if (matched[i] < 0) {instances_.miss(static_cast<int>(i));}
    }
    instance_tracked_ = static_cast<long>(instance_ids_.size());
    instance_confirmed_ = static_cast<long>(instances_.confirmedCount());
  }

  void updateSelfOcclusion(std::vector<int8_t> & fine, double stamp_s)
  {
    ground_snapshot_.coarse_indices.clear();
    ground_snapshot_.self_masks.clear();
    if (!have_self_) {return;}
    const double age = stamp_s - self_stamp_s_;
    if (!(age >= 0.0 && age <= cfg_.self_filter_odom_max_age_s)) {return;}
    const bool have_observation = !self_observed_cells_.empty() &&
      self_observation_stamp_ns_ > 0 &&
      (stamp_s - self_observation_stamp_s_) <= cfg_.self_filter_odom_max_age_s;
    const std::vector<size_t> no_observation;
    const int8_t positive_threshold = static_cast<int8_t>(std::clamp<long>(
      std::lround(accum_.params().p_init * 100.0), 0, 99));
    const auto candidates = markObservedSelfOcclusion(
      fine, perception_geo_,
      have_observation ? self_observed_cells_ : no_observation,
      self_x_, self_y_, self_yaw_,
      cfg_.self_filter_half_length_m, cfg_.self_filter_half_width_m, false,
      cfg_.self_filter_margin_m, positive_threshold);
    ground_snapshot_.odom_stamp_ns = self_stamp_ns_;
    ground_snapshot_.observation_stamp_ns =
      have_observation ? self_observation_stamp_ns_ : self_stamp_ns_;
    ground_snapshot_.half_length_m = cfg_.self_filter_half_length_m;
    ground_snapshot_.half_width_m = cfg_.self_filter_half_width_m;
    ground_snapshot_.margin_m = cfg_.self_filter_margin_m;
    ground_snapshot_.fine_factor = static_cast<uint8_t>(perception_geo_.factor);
    for (const auto & [index, mask] : candidates) {
      ground_snapshot_.coarse_indices.push_back(index);
      ground_snapshot_.self_masks.push_back(mask);
    }
  }

  void updateExternalCandidates()
  {
    auto & candidates = ground_snapshot_.external_candidates;
    candidates.assign(pending_external_.begin(), pending_external_.end());
    std::sort(candidates.begin(), candidates.end());
  }

  bool refreshGroundSnapshot(double now_s)
  {
    if (!cfg_.self_filter_enabled || !geometry_ok_ || !grid_.valid || grid_.data.empty()) {
      return false;
    }
    self_refresh_fine_ = ground_base_fine_;
    updateSelfOcclusion(self_refresh_fine_, now_s);
    updateExternalCandidates();
    return true;
  }

  void stampConfirmedInstances()
  {
    const double fres = cfg_.perception_resolution;
    if (!(fres > 0.0)) {return;}
    instance_cells_.clear();
    const int w = perception_geo_.fine_width;
    const int h = perception_geo_.fine_height;
    if (instance_cell_owner_.size() != static_cast<size_t>(w) * h) {
      instance_cell_owner_.assign(static_cast<size_t>(w) * h, -1);
      instance_cell_confidence_.assign(static_cast<size_t>(w) * h, 0.0f);
    } else {
      std::fill(instance_cell_owner_.begin(), instance_cell_owner_.end(), -1);
      std::fill(instance_cell_confidence_.begin(), instance_cell_confidence_.end(), 0.0f);
    }
    for (const auto & inst : instances_.instances()) {
      if (!inst.confirmed) {continue;}
      double hx = inst.half_x_m;
      double hy = inst.half_y_m;
      if (!(hx > 0.0) || !(hy > 0.0)) {
        hx = hy = inst.radius_m;
      }
      if (!(hx > 0.0) || !(hy > 0.0)) {continue;}
      const double rmax = std::max(hx, hy);
      const int i0 = worldToGrid(inst.cx - rmax, cfg_.origin_x, fres);
      const int i1 = worldToGrid(inst.cx + rmax, cfg_.origin_x, fres);
      const int j0 = worldToGrid(inst.cy - rmax, cfg_.origin_y, fres);
      const int j1 = worldToGrid(inst.cy + rmax, cfg_.origin_y, fres);
      const double ca = std::cos(inst.yaw);
      const double sa = std::sin(inst.yaw);
      for (int j = std::max(0, j0); j <= std::min(h - 1, j1); ++j) {
        for (int i = std::max(0, i0); i <= std::min(w - 1, i1); ++i) {
          const double wx = cfg_.origin_x + (i + 0.5) * fres;
          const double wy = cfg_.origin_y + (j + 0.5) * fres;
          const double dx = wx - inst.cx;
          const double dy = wy - inst.cy;
          const double u = dx * ca + dy * sa;
          const double v = -dx * sa + dy * ca;
          if ((u * u) / (hx * hx) + (v * v) / (hy * hy) > 1.0) {continue;}
          const size_t cidx = static_cast<size_t>(j) * w + i;
          if (last_camera_is_depth_ && !accum_.hitThisFrame(cidx)) {continue;}
          instance_cells_.push_back(cidx);
          instance_cell_owner_[cidx] = inst.id;
          instance_cell_confidence_[cidx] = static_cast<float>(inst.confidence);
        }
      }
    }
  }

  long staleAfterFrames() const
  {
    const double hz = std::max(1.0, observed_frame_hz_);
    return static_cast<long>(std::lround(cfg_.stale_after_s * hz));
  }

  long expireFrames() const
  {
    const double hz = std::max(1.0, observed_frame_hz_);
    return static_cast<long>(std::lround(cfg_.occupied_expire_s * hz));
  }

  void carveNegativeEvidence(
    const std::vector<Point3> & points,
    const std::vector<Point3> & self_points,
    const CamPose & pose)
  {
    const Vec3 cam_origin = cameraWorldOrigin(pose);
    const double cam_h = cam_origin.z;
    last_cam_h_ = cam_h;

    const auto fp = footprintFromCamera(pose, cam_intrinsics_, cam_w_, cam_h_);
    const bool have_fp = fp.valid && footprintPlausible(
      fp, cam_h, cam_intrinsics_.fx, cam_w_);
    if (fp.valid && !have_fp) {++implausible_fp_frames_;}
    last_fp_half_x_ = fp.half_x;
    last_fp_half_y_ = fp.half_y;
    Vec3 origin;
    if (!cameraGroundPoint(pose, origin)) {
      ++carve_calls_;
      last_rays_hit_ = 0;
      last_rays_edge_ = 0;
      last_shadow_skipped_ = 0;
      return;
    }
    const double cam_gx = origin.x, cam_gy = origin.y;

    const double trusted_r = trustedRadius(cam_h, cam_intrinsics_.fx, cam_w_);
    double user_max = trusted_r;
    if (cfg_.carve_max_range_m > 0.0) {
      user_max = (user_max > 0.0) ? std::min(user_max, cfg_.carve_max_range_m) : cfg_.carve_max_range_m;
    }
    last_trusted_r_ = user_max;

    const double fres = cfg_.perception_resolution;
    const int cx = worldToGrid(cam_gx, cfg_.origin_x, fres);
    const int cy = worldToGrid(cam_gy, cfg_.origin_y, fres);

    int n_bins = 360;
    if (have_fp) {
      const double perim = 2.0 * (fp.half_x + fp.half_y) * 2.0;
      n_bins = static_cast<int>(std::ceil(perim / std::max(fres, 1e-6)));
      n_bins = std::max(64, std::min(n_bins, 2048));
    }
    std::vector<double> best_d2(static_cast<size_t>(n_bins),
      std::numeric_limits<double>::infinity());
    std::vector<double> best_x(static_cast<size_t>(n_bins), 0.0);
    std::vector<double> best_y(static_cast<size_t>(n_bins), 0.0);
    std::vector<double> best_z(static_cast<size_t>(n_bins), 0.0);
    std::vector<std::vector<double>> bin_z(static_cast<size_t>(n_bins));
    const double two_pi = 2.0 * M_PI;
    const auto add_occluder = [&](const Point3 & p) {
      if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {return;}
      const double dx = p.x - cam_gx, dy = p.y - cam_gy;
      const double d2 = dx * dx + dy * dy;
      if (!(d2 > 0.0)) {return;}
      double ang = std::atan2(dy, dx);
      if (ang < 0.0) {ang += two_pi;}
      int b = static_cast<int>(ang / two_pi * n_bins);
      b = std::max(0, std::min(b, n_bins - 1));
      const size_t bi = static_cast<size_t>(b);
      bin_z[bi].push_back(p.z);
      if (d2 < best_d2[bi]) {
        best_d2[bi] = d2;
        best_x[bi] = p.x;
        best_y[bi] = p.y;
        best_z[bi] = p.z;
      }
    };
    for (const auto & point : points) {add_occluder(point);}
    (void)self_points;

    long rays_hit = 0, rays_edge = 0, shadow_skipped = 0;
    for (int b = 0; b < n_bins; ++b) {
      const size_t bi = static_cast<size_t>(b);
      const bool has_obs = std::isfinite(best_d2[bi]);
      double ux, uy, dist;
      if (has_obs) {
        ux = best_x[bi] - cam_gx;
        uy = best_y[bi] - cam_gy;
        dist = std::sqrt(best_d2[bi]);
      } else {
        const double ang = (b + 0.5) / n_bins * two_pi;
        ux = std::cos(ang);
        uy = std::sin(ang);
        dist = have_fp ? footprintEdgeDistance(fp, ux, uy) : 0.0;
        if (!(dist > 0.0)) {continue;}
      }
      if (user_max > 0.0) {dist = std::min(dist, user_max);}

      double shadow_end = 0.0;
      if (has_obs) {
        const double obs_h = binRobustZ(bin_z[bi], best_z[bi]);
        const double far = shadowFarEdge(cam_h, obs_h, dist);
        if (std::isfinite(far)) {
          shadow_end = far;
        } else {
          ++shadow_skipped;
          continue;
        }
        if (user_max > 0.0) {shadow_end = std::min(shadow_end, user_max);}
        if (shadow_end < dist) {shadow_end = dist;}
        ++rays_hit;
      } else {
        ++rays_edge;
      }

      double end_dist = dist;
      if (has_obs) {
        end_dist = std::max(dist, shadow_end);
      }
      if (have_fp) {
        const double edge = footprintEdgeDistance(fp, ux, uy);
        if (edge > 0.0) {end_dist = std::min(end_dist, edge);}
      }
      if (user_max > 0.0) {end_dist = std::min(end_dist, user_max);}
      if (end_dist <= 0.0) {continue;}
      const double ulen = std::max(1e-9, std::hypot(ux, uy));
      const double ex = cam_gx + ux / ulen * end_dist;
      const double ey = cam_gy + uy / ulen * end_dist;
      const int ix = worldToGrid(ex, cfg_.origin_x, fres);
      const int iy = worldToGrid(ey, cfg_.origin_y, fres);

      const bool weak = have_fp && isFootprintEdgeAt(fp, ex, ey);
      const double shadow_cells = shadow_end / std::max(fres, 1e-6);
      carve_cells_ += accum_.carveRay(cx, cy, ix, iy, weak, shadow_cells, &overhead_patch_.self_occlusion_mask);
      if (!weak) {
        markVisibleAlongRay(cx, cy, ix, iy, shadow_cells);
      }
    }

    ++carve_calls_;
    last_rays_hit_ = rays_hit;
    last_rays_edge_ = rays_edge;
    last_shadow_skipped_ = shadow_skipped;
  }

  void markVisibleAlongRay(int x0, int y0, int x1, int y1, double shadow_cells)
  {
    const int gw = perception_geo_.fine_width;
    const int gh = perception_geo_.fine_height;
    if (gw <= 0 || gh <= 0) {return;}
    if (visible_mask_.size() != static_cast<size_t>(gw) * gh) {
      visible_mask_.assign(static_cast<size_t>(gw) * gh, 0);
    }
    int dx = std::abs(x1 - x0), sx = (x0 < x1) ? 1 : -1;
    int dy = -std::abs(y1 - y0), sy = (y0 < y1) ? 1 : -1;
    int err = dx + dy;
    int x = x0, y = y0;
    long steps = 0;
    const long shadow_from = static_cast<long>(std::ceil(shadow_cells));
    while (true) {
      if (x == x1 && y == y1) {break;}
      if (steps >= shadow_from && shadow_from > 0) {break;}
      if (x >= 0 && y >= 0 && x < gw && y < gh) {
        visible_mask_[static_cast<size_t>(y) * gw + x] = 1;
      }
      const int e2 = 2 * err;
      if (e2 >= dy) {err += dy; x += sx;}
      if (e2 <= dx) {err += dx; y += sy;}
      ++steps;
      if (steps > 4L * (gw + gh)) {break;}
    }
  }

  bool perceptionGeometry()
  {
    if (!(cfg_.resolution > 0.0) || !(cfg_.perception_resolution > 0.0)) {return false;}
    const double ratio = cfg_.resolution / cfg_.perception_resolution;
    const int factor = static_cast<int>(std::lround(ratio));
    if (factor < 1 || std::fabs(ratio - static_cast<double>(factor)) > 1e-6) {return false;}
    const int fw = static_cast<int>(std::lround(cfg_.size_x / cfg_.perception_resolution));
    const int fh = static_cast<int>(std::lround(cfg_.size_y / cfg_.perception_resolution));
    if (fw <= 0 || fh <= 0) {return false;}
    perception_geo_.fine_resolution = cfg_.perception_resolution;
    perception_geo_.fine_width = fw;
    perception_geo_.fine_height = fh;
    perception_geo_.fine_origin_x = cfg_.origin_x;
    perception_geo_.fine_origin_y = cfg_.origin_y;
    perception_geo_.factor = factor;
    res_factor_ = factor;
    return perception_geo_.valid();
  }

  void ensureAccum()
  {
    if (!perceptionGeometry()) {return;}
    const int gw = perception_geo_.fine_width;
    const int gh = perception_geo_.fine_height;
    if (gw <= 0 || gh <= 0) {return;}
    if (!accum_.empty() && accum_.width() == gw && accum_.height() == gh) {return;}
    LogOddsParams lp;
    lp.p_hit = cfg_.log_odds_p_hit;
    lp.p_miss = cfg_.log_odds_p_miss;
    lp.p_decay = cfg_.log_odds_p_decay;
    lp.occupied_threshold = cfg_.log_odds_occ_thr;
    lp.min_hit_points_per_cell = 1;
    lp.max_hit_z_spread_m = cfg_.max_hit_z_spread_m;
    lp.depth_mad_k = cfg_.depth_mad_k;
    lp.depth_consistency_floor_m = cfg_.depth_consistency_floor_m;
    lp.min_hits_for_occupied = cfg_.min_hits_for_occupied;
    lp.occluder_min_confidence = cfg_.occluder_min_confidence;
    lp.unknown_floor_p = cfg_.unknown_floor_p;
    lp.occupied_expire_frames = expireFrames();
    lp.cell_size_m = cfg_.perception_resolution;
    lp.sigma_reject_ratio = cfg_.sigma_reject_ratio;
    accum_.reset(gw, gh, lp);

    LogOddsParams lidar_params;
    lidar_params.cell_size_m = cfg_.perception_resolution;
    lidar_params.min_hits_for_occupied = cfg_.lidar_min_hits_for_occupied;
    lidar_accum_.reset(gw, gh, lidar_params);
    lidar_last_hit_s_.assign(lidar_accum_.size(), -1.0);
    lidar_last_clear_s_.assign(lidar_accum_.size(), -1.0);
  }

  bool rebuild(
    double snapshot_s, RebuildDiag * diag_out, std::string * err_out)
  {
    const int width = static_cast<int>(std::lround(cfg_.size_x / cfg_.resolution));
    const int height = static_cast<int>(std::lround(cfg_.size_y / cfg_.resolution));
    if (cfg_.resolution <= 0.0 || width <= 0 || height <= 0) {
      geometry_ok_ = false;
      grid_.valid = false;
      if (err_out != nullptr) {
        std::ostringstream oss;
        oss << "地图几何无效：res=" << cfg_.resolution
            << " size=(" << cfg_.size_x << "," << cfg_.size_y << ")";
        *err_out = oss.str();
      }
      return false;
    }
    geometry_ok_ = true;

    ground_snapshot_.coarse_indices.clear();
    ground_snapshot_.self_masks.clear();
    std::vector<int8_t> data;
    long occ_logodds = -1;
    long inst_added = 0;
    if (!accum_.empty() && perception_geo_.valid()) {
      accum_.beginMapFrame(++map_frame_idx_);
      lidar_accum_.beginMapFrame(map_frame_idx_);
      auto & fine = evidence_data_;
      long inst_added_n = 0;
      if (cfg_.instances_enabled && cameraCurrent(snapshot_s)) {
        stampConfirmedInstances();
        if (!last_camera_is_depth_) {
          inst_added_n = static_cast<long>(instance_cells_.size());
          for (size_t idx : instance_cells_) {accum_.observeInstanceHit(idx);}
        }
      }
      accum_.writeSnapshot(fine);
      lidar_accum_.writeSnapshot(lidar_fine_);
      const double cam_age = snapshot_s - last_source_s_;
      const bool lidar_current = lidarCurrent(snapshot_s);
      evidence_sources_.assign(fine.size(), 0);
      for (size_t i = 0; i < fine.size(); ++i) {
        if (fine[i] >= 0) {
          if (!have_source_ || cam_age < 0.0 || cam_age > 30.0) {
            accum_.forgetCell(i);
            fine[i] = -1;
          } else if (fine[i] != 100 && cam_age > 5.0) {
            // 相机短时静默（5–30 s，如 camera_dropout 或无人机大倾角过境）期间对外按未知 -1
            // 保守遮蔽，但不销毁 log-odds 历史：相机恢复后视野内格立即刷新、高障碍几何阴影里
            // 已验证过的静态自由格不再在单源 cam_only 模式下永久沦为不可逃脱的 -1 死锁。
            fine[i] = -1;
          }
        }
        if (fine[i] >= 0) {evidence_sources_[i] |= 1;}
        if (lidar_fine_[i] < 0) {continue;}
        const bool free = lidar_fine_[i] == 0;
        const double observed = free ? lidar_last_clear_s_[i] : lidar_last_hit_s_[i];
        const double age = snapshot_s - observed;
        if (observed < 0.0 || age < 0.0 || age > (free ? cfg_.lidar_free_hold_s : 30.0)) {
          lidar_accum_.forgetCell(i);
          lidar_last_hit_s_[i] = lidar_last_clear_s_[i] = -1.0;
          continue;
        }
        if (free && !lidar_current) {continue;}
        evidence_sources_[i] |= 2;
        fine[i] = mergeEvidenceCell(fine[i], lidar_fine_[i]);
      }

      const int step = std::max(1, std::min(99, cfg_.publish_deadband));
      for (auto & v : fine) {
        if (v <= 0 || v >= 100) {continue;}
        v = static_cast<int8_t>(((v + step / 2) / step) * step);
        v = static_cast<int8_t>(std::min(99, std::max(1, static_cast<int>(v))));
      }
      const long occ_logodds_n = static_cast<long>(std::count(
        fine.begin(), fine.end(), static_cast<int8_t>(100)));
      if (diag_prev_fine_.size() == fine.size()) {
        diag_add_cells_.clear();
        diag_rm_cells_.clear();
        for (size_t i = 0; i < fine.size(); ++i) {
          const bool now_occ = fine[i] == 100;
          const bool was_occ = diag_prev_fine_[i] == 100;
          if (now_occ && !was_occ) {diag_add_cells_.push_back(i);}
          else if (!now_occ && was_occ) {diag_rm_cells_.push_back(i);}
        }
      }
      diag_prev_fine_ = fine;
      const int fw = perception_geo_.fine_width;
      diag_add_blocks_ = touchedBlocks(diag_add_cells_, fw, &diag_add_span_i_, &diag_add_span_j_);
      diag_rm_blocks_ = touchedBlocks(diag_rm_cells_, fw, &diag_rm_span_i_, &diag_rm_span_j_);
      occ_logodds = occ_logodds_n;
      inst_added = inst_added_n;
      if (cfg_.self_filter_enabled) {ground_base_fine_ = fine;}
      updateSelfOcclusion(fine, snapshot_s);
      data = planningSnapshot(perception_geo_, fine);

      if (data.size() != static_cast<size_t>(width) * height) {
        if (err_out != nullptr) {
          std::ostringstream oss;
          oss << "证据层 → 规划层派生失败（fine=" << perception_geo_.fine_width << "x"
              << perception_geo_.fine_height << " factor=" << res_factor_
              << " coarse=" << perception_geo_.coarseWidth() << "x"
              << perception_geo_.coarseHeight() << " 期望=" << width << "x" << height
              << "）；perception_resolution=" << cfg_.perception_resolution
              << " 必须是 resolution=" << cfg_.resolution << " 的整数分之一";
          *err_out = oss.str();
        }
        geometry_ok_ = false;
        return false;
      }
    } else {
      data.assign(static_cast<size_t>(width) * height, -1);
    }

    if (built_ && data == grid_.data) {
      ++unchanged_rebuilds_;
      return false;
    }

    grid_.resolution = cfg_.resolution;
    grid_.width = width;
    grid_.height = height;
    grid_.origin_x = cfg_.origin_x;
    grid_.origin_y = cfg_.origin_y;
    grid_.data = std::move(data);
    grid_.occupied = std::count(grid_.data.begin(), grid_.data.end(), static_cast<int8_t>(100));
    grid_.hash = contentIdentityHash(
      cfg_.world_frame, cfg_.obstacle_source, cfg_.scenario_version,
      cfg_.resolution, width, height, cfg_.origin_x, cfg_.origin_y, grid_.data);
    grid_.valid = true;
    built_ = true;
    ++update_seq_;

    const long occ_now = static_cast<long>(grid_.occupied);
    const long occ_prev = last_logged_occupied_;
    const long d_up = (occ_prev >= 0) ? std::max(0L, occ_now - occ_prev) : 0;
    const long d_down = (occ_prev >= 0) ? std::max(0L, occ_prev - occ_now) : 0;
    const long lo_prev = last_logged_occ_logodds_;
    const long lo_up = (lo_prev >= 0 && occ_logodds >= 0)
      ? std::max(0L, occ_logodds - lo_prev) : 0;
    const long lo_down = (lo_prev >= 0 && occ_logodds >= 0)
      ? std::max(0L, lo_prev - occ_logodds) : 0;
    const long inst_prev = last_logged_inst_added_;
    const long inst_up = (inst_prev >= 0 && inst_added >= 0)
      ? std::max(0L, inst_added - inst_prev) : 0;
    const long inst_down = (inst_prev >= 0 && inst_added >= 0)
      ? std::max(0L, inst_prev - inst_added) : 0;
    const double carve_ratio = (footprint_hits_ > 0)
      ? static_cast<double>(carve_cells_) / static_cast<double>(footprint_hits_) : 0.0;

    if (diag_out != nullptr) {
      RebuildDiag d;
      d.occ_now = occ_now;
      d.d_up = d_up;
      d.d_down = d_down;
      d.occ_logodds = occ_logodds;
      d.lo_up = lo_up;
      d.lo_down = lo_down;
      d.inst_added = inst_added;
      d.inst_up = inst_up;
      d.inst_down = inst_down;
      d.footprint_hits = footprint_hits_;
      d.footprint_points = footprint_points_;
      d.footprint_dups = footprint_dups_;
      d.carve_cells = carve_cells_;
      d.carve_ratio = carve_ratio;
      d.evidence_count = accum_.evidenceCount();
      d.last_rays_hit = last_rays_hit_;
      d.last_rays_edge = last_rays_edge_;
      d.last_shadow_skipped = last_shadow_skipped_;
      d.last_cam_h = last_cam_h_;
      d.last_fp_half_x = last_fp_half_x_;
      d.last_fp_half_y = last_fp_half_y_;
      d.last_trusted_r = last_trusted_r_;
      d.hit_rejected = hit_rejected_;
      d.hit_weak_cells = hit_weak_cells_;
      d.hit_skipped_frames = hit_skipped_frames_;
      d.implausible_fp_frames = implausible_fp_frames_;
      d.evidence_frames = evidence_frames_;
      d.self_rejected = self_rejected_;
      d.frames_with_cov = frames_with_cov_;
      d.sigma_rejected_cells = sigma_rejected_cells_;
      d.instance_tracked = instance_tracked_;
      d.instance_confirmed = instance_confirmed_;
      d.diag_add_blocks = diag_add_blocks_;
      d.diag_add_span_i = diag_add_span_i_;
      d.diag_add_span_j = diag_add_span_j_;
      d.diag_rm_blocks = diag_rm_blocks_;
      d.diag_rm_span_i = diag_rm_span_i_;
      d.diag_rm_span_j = diag_rm_span_j_;
      *diag_out = d;
    }

    last_logged_occupied_ = occ_now;
    last_logged_occ_logodds_ = occ_logodds;
    last_logged_inst_added_ = inst_added;
    return true;
  }

  bool buildCellMeta(double stamp_s)
  {
    const auto & evidence = evidence_data_;
    if (!perception_geo_.valid() || evidence.empty()) {return false;}
    const int w = perception_geo_.fine_width;
    const int h = perception_geo_.fine_height;
    const size_t n = static_cast<size_t>(w) * h;
    if (evidence.size() != n) {return false;}

    auto & msg = cell_meta_;
    msg.width = w;
    msg.height = h;
    msg.resolution = perception_geo_.fine_resolution;
    msg.origin_x = perception_geo_.fine_origin_x;
    msg.origin_y = perception_geo_.fine_origin_y;
    msg.occupancy_ratio.resize(n);
    msg.confidence.resize(n);
    msg.last_seen_s.resize(n);
    msg.source_instance_id.resize(n);
    msg.fully_visible.resize(n);
    msg.evidence_sources = evidence_sources_;
    msg.visible_instance_id.clear();

    auto fine_occupied = [&evidence](size_t idx) {return evidence[idx] >= 100;};
    const int f = std::max(1, perception_geo_.factor);
    const bool camera_visible = cameraCurrent(stamp_s) && visible_mask_.size() == n;
    std::vector<float> coarse_ratio;
    if (f > 1) {
      coarse_ratio = occupancyRatioMap(perception_geo_, fine_occupied);
    }
    for (int y = 0; y < h; ++y) {
      for (int x = 0; x < w; ++x) {
        const size_t idx = static_cast<size_t>(y) * w + x;
        if (f > 1 && !coarse_ratio.empty()) {
          const int cx = x / f, cy = y / f;
          const size_t cidx = static_cast<size_t>(cy) * perception_geo_.coarseWidth() + cx;
          msg.occupancy_ratio[idx] = cidx < coarse_ratio.size() ? coarse_ratio[cidx] : 0.0f;
        } else {
          msg.occupancy_ratio[idx] = fine_occupied(idx) ? 1.0f : 0.0f;
        }
        const auto sources = evidence_sources_[idx];
        const double conf_lodds = sources & 1 ? accum_.confidenceAt(idx) : 0.0;
        const double conf_lidar = sources & 2 ? lidar_accum_.confidenceAt(idx) : 0.0;
        const double conf_inst = (idx < instance_cell_confidence_.size())
          ? static_cast<double>(instance_cell_confidence_[idx]) : 0.0;
        msg.confidence[idx] = static_cast<float>(
          std::max({conf_lodds, conf_lidar, sources & 1 ? conf_inst : 0.0}));
        const long lf = accum_.lastSeenFrameAt(idx);
        if (lf >= 0 && observed_frame_hz_ > 0.0) {
          const double age_frames = static_cast<double>(accum_.currentFrame() - lf);
          msg.last_seen_s[idx] = static_cast<float>(age_frames / observed_frame_hz_);
        } else {
          msg.last_seen_s[idx] = -1.0f;
        }
        const bool vis = camera_visible && visible_mask_[idx] != 0;
        msg.fully_visible[idx] = vis ? 1 : 0;
        msg.source_instance_id[idx] = idx < instance_cell_owner_.size()
          ? instance_cell_owner_[idx] : -1;
      }
    }
    for (const auto & inst : instances_.instances()) {
      if (inst.visible) {msg.visible_instance_id.push_back(inst.id);}
    }
    return true;
  }

  MapAdapterConfig cfg_;
  LogOddsGrid accum_, lidar_accum_;
  double last_lidar_s_{-1.0};
  long lidar_frame_idx_{0};
  std::vector<int8_t> lidar_fine_;
  std::vector<uint8_t> evidence_sources_;
  std::vector<double> lidar_last_hit_s_, lidar_last_clear_s_;

  long unchanged_rebuilds_{0};
  long decay_skipped_frames_{0};
  long hit_skipped_frames_{0};
  long implausible_fp_frames_{0};
  long hit_rejected_{0};

  CamIntrinsics cam_intrinsics_;
  int cam_w_{0}, cam_h_{0};
  bool have_cam_info_{false};

  long carve_calls_{0};
  long last_rays_hit_{0};
  long last_rays_edge_{0};
  long last_shadow_skipped_{0};
  long last_logged_occupied_{-1};
  long last_logged_occ_logodds_{-1};
  long last_logged_inst_added_{-1};
  std::vector<int8_t> diag_prev_fine_;
  std::vector<size_t> diag_add_cells_, diag_rm_cells_;
  size_t diag_add_blocks_{0}, diag_rm_blocks_{0};
  int diag_add_span_i_{0}, diag_add_span_j_{0}, diag_rm_span_i_{0}, diag_rm_span_j_{0};

  long hit_weak_cells_{0};
  long frame_idx_{0};
  long map_frame_idx_{0};
  double observed_frame_hz_{10.0};
  double last_fp_arrival_s_{-1.0};
  ObstacleEvidencePatch overhead_patch_{kOverheadSourceId, ObstacleSourceRole::kOverhead,
    0.0, {}, {}, {}};

  long self_rejected_{0};
  double self_x_{0.0}, self_y_{0.0}, self_yaw_{0.0};
  bool have_self_{false};
  double self_stamp_s_{0.0};
  int64_t self_stamp_ns_{0};
  double self_observation_stamp_s_{0.0};
  int64_t self_observation_stamp_ns_{0};
  std::vector<size_t> self_observed_cells_;
  GroundSnapshotOutput ground_snapshot_;
  std::vector<int8_t> ground_base_fine_, self_refresh_fine_;
  std::unordered_set<uint32_t> pending_external_;

  std::vector<size_t> candidate_cells_;
  double last_fp_half_x_{0.0}, last_fp_half_y_{0.0};
  double last_cam_h_{0.0};
  double last_trusted_r_{0.0};
  long carve_cells_{0};
  long footprint_hits_{0};
  long footprint_points_{0};
  long footprint_dups_{0};
  long evidence_frames_{0};

  int res_factor_{2};
  MultiResGeometry perception_geo_;
  InstanceTracker instances_;
  std::vector<std::string> instance_ids_;
  std::vector<std::vector<double>> instance_group_xs_;
  std::vector<std::vector<double>> instance_group_ys_;
  std::vector<std::vector<double>> instance_group_zs_;
  std::vector<size_t> instance_cells_;

  long frames_with_cov_{0};
  long sigma_rejected_cells_{0};
  long instance_tracked_{0};
  long instance_confirmed_{0};

  bool built_{false};
  bool geometry_ok_{false};
  double cam_contiguous_s_{0.0}, previous_tick_s_{-1.0};
  bool have_source_{false};
  bool last_camera_is_depth_{false};
  double last_source_s_{0.0};
  uint64_t update_seq_{0};
  PlanningGridOutput grid_;
  std::vector<int8_t> evidence_data_;
  CellMetaOutput cell_meta_;
  std::vector<char> visible_mask_;
  std::vector<int> instance_cell_owner_;
  std::vector<float> instance_cell_confidence_;
};

}  // namespace agc_perception

#endif  // AGC_PERCEPTION__MAP_ADAPTER_CORE_HPP_
