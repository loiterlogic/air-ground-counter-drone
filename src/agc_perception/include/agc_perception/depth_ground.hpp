#ifndef AGC_PERCEPTION__DEPTH_GROUND_HPP_
#define AGC_PERCEPTION__DEPTH_GROUND_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <optional>
#include <random>
#include <vector>

#include "agc_perception/camera_geometry.hpp"

namespace agc_perception
{

struct DepthGroundPlane
{
  double height_at_camera{};
  double slope_x{};
  double slope_y{};

  double heightAt(double dx, double dy) const
  {
    return height_at_camera + slope_x * dx + slope_y * dy;
  }
};

struct DepthGroundRegistration
{
  Vec3 projected_camera;
  Vec3 world_camera;
  Quat leveling;

  Vec3 toWorld(const Vec3 & point) const
  {
    const Vec3 ray{point.x - projected_camera.x, point.y - projected_camera.y,
      point.z - projected_camera.z};
    const Vec3 leveled = rotateByQuat(leveling, ray);
    return {world_camera.x + leveled.x, world_camera.y + leveled.y, world_camera.z + leveled.z};
  }

  Vec3 toProjected(const Vec3 & point) const
  {
    const Vec3 ray{point.x - world_camera.x, point.y - world_camera.y, point.z - world_camera.z};
    const Quat inverse{-leveling.x, -leveling.y, -leveling.z, leveling.w};
    const Vec3 unlevelled = rotateByQuat(inverse, ray);
    return {projected_camera.x + unlevelled.x, projected_camera.y + unlevelled.y,
      projected_camera.z + unlevelled.z};
  }
};

inline DepthGroundRegistration registerDepthGround(
  const DepthGroundPlane & plane, const Vec3 & camera)
{
  const double nz = 1.0 / std::sqrt(1.0 + plane.slope_x * plane.slope_x +
    plane.slope_y * plane.slope_y);
  // Minimum rotation from the observed ground normal to world +Z (ADR-0064).
  const Quat leveling = normalizeQuat({-plane.slope_y * nz, plane.slope_x * nz, 0.0, 1.0 + nz});
  return {camera, {camera.x, camera.y, nz * (camera.z - plane.height_at_camera)}, leveling};
}

struct DepthGroundSample
{
  Vec3 point;  // x/y relative to the camera, z in world coordinates.
  double sigma_z_m;
  int tile;

  double band() const {return std::clamp(2.0 * sigma_z_m, 0.06, 0.18);}
};

inline bool plausibleDepthGround(const DepthGroundPlane & plane)
{
  // Bound the correction to the flat-world prior (ADR-0064).
  return std::abs(plane.height_at_camera) <= 1.5 &&
         std::hypot(plane.slope_x, plane.slope_y) <= 0.25;
}

inline size_t depthGroundSupport(
  const std::vector<DepthGroundSample> & samples, const DepthGroundPlane & ground)
{
  std::array<int, 16> tile_counts{};
  size_t count = 0;
  for (const auto & sample : samples) {
    const auto & p = sample.point;
    if (std::abs(p.z - ground.heightAt(p.x, p.y)) <= sample.band()) {
      ++count;
      ++tile_counts[sample.tile];
    }
  }
  int rows = 0, cols = 0, tiles = 0;
  for (size_t i = 0; i < tile_counts.size(); ++i) {
    if (tile_counts[i] < 4) {continue;}
    ++tiles;
    rows |= 1 << (i / 4);
    cols |= 1 << (i % 4);
  }
  return tiles >= 4 && (rows & (rows - 1)) && (cols & (cols - 1)) ? count : 0;
}

inline std::optional<DepthGroundPlane> fitDepthGround(
  const std::vector<DepthGroundSample> & samples, size_t min_support)
{
  if (samples.size() < min_support) {return std::nullopt;}
  DepthGroundPlane best;
  size_t support = 0;
  std::mt19937 rng(0);
  std::uniform_int_distribution<size_t> pick(0, samples.size() - 1);
  for (int trial = 0; trial < 384; ++trial) {
    const Vec3 a = samples[pick(rng)].point;
    const Vec3 b = samples[pick(rng)].point;
    const Vec3 c = samples[pick(rng)].point;
    const double bx = b.x - a.x, by = b.y - a.y, bz = b.z - a.z;
    const double cx = c.x - a.x, cy = c.y - a.y, cz = c.z - a.z;
    const double det = bx * cy - by * cx;
    if (std::abs(det) < 1e-6) {continue;}
    const double sx = (bz * cy - by * cz) / det;
    const double sy = (bx * cz - bz * cx) / det;
    const DepthGroundPlane candidate{a.z - sx * a.x - sy * a.y, sx, sy};
    if (!plausibleDepthGround(candidate)) {continue;}
    const size_t count = depthGroundSupport(samples, candidate);
    if (count > support) {
      best = candidate;
      support = count;
    }
  }
  if (support < min_support) {return std::nullopt;}

  // Refine the consensus plane with ordinary least squares on its inliers.
  for (int iteration = 0; iteration < 2; ++iteration) {
    double x = 0.0, y = 0.0, z = 0.0;
    double xx = 0.0, yy = 0.0, xy = 0.0, xz = 0.0, yz = 0.0;
    double n = 0.0;
    for (const auto & sample : samples) {
      const auto & p = sample.point;
      if (!(std::abs(p.z - best.heightAt(p.x, p.y)) <= sample.band())) {continue;}
      ++n;
      x += p.x; y += p.y; z += p.z;
      xx += p.x * p.x; yy += p.y * p.y; xy += p.x * p.y;
      xz += p.x * p.z; yz += p.y * p.z;
    }
    xx -= x * x / n; yy -= y * y / n; xy -= x * y / n;
    xz -= x * z / n; yz -= y * z / n;
    const double det = xx * yy - xy * xy;
    if (det <= 1e-6) {return std::nullopt;}
    const double sx = (xz * yy - yz * xy) / det;
    const double sy = (yz * xx - xz * xy) / det;
    best = {(z - sx * x - sy * y) / n, sx, sy};
    if (!plausibleDepthGround(best) ||
      depthGroundSupport(samples, best) < min_support) {return std::nullopt;}
  }
  return best;
}

inline std::optional<DepthGroundPlane> estimateDepthGround(
  const std::vector<DepthGroundSample> & samples)
{
  const size_t min_support = std::max<size_t>(24, samples.size() / 8);
  const auto dominant = fitDepthGround(samples, min_support);
  if (!dominant) {return std::nullopt;}

  // A broad, lower surface takes precedence over a roof within the height prior.
  std::vector<DepthGroundSample> lower;
  for (const auto & sample : samples) {
    const auto & p = sample.point;
    if (dominant->heightAt(p.x, p.y) - p.z > std::max(0.20, 2.5 * sample.sigma_z_m)) {
      lower.push_back(sample);
    }
  }
  const auto floor = fitDepthGround(lower, min_support);
  return floor ? floor : dominant;
}

}  // namespace agc_perception

#endif  // AGC_PERCEPTION__DEPTH_GROUND_HPP_
