#ifndef AGC_PERCEPTION__CAR_LIDAR_GEOMETRY_HPP_
#define AGC_PERCEPTION__CAR_LIDAR_GEOMETRY_HPP_

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <optional>
#include <vector>

namespace agc_perception
{

struct CarLidarParams
{
  double self_half_length_m{0.5037};
  double self_half_width_m{0.28545};
  double self_margin_m{0.10};
  double h_min_m{0.15};
  double h_top_m{0.60};
  double h_margin_m{0.05};
  double ground_tol_m{0.08};
};

struct LidarPoint
{
  double x{0.0};
  double y{0.0};
  double z{0.0};
};

struct FreeSegment
{
  double start_m{0.0};
  double end_m{0.0};
  double beam_down_angle_rad{0.0};
};

inline bool finitePoint(const LidarPoint & p)
{
  return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z);
}

inline bool insideSelfEnvelope(const LidarPoint & p, const CarLidarParams & params)
{
  const double margin = std::max(0.0, params.self_margin_m);
  return std::fabs(p.x) <= std::max(0.0, params.self_half_length_m) + margin &&
         std::fabs(p.y) <= std::max(0.0, params.self_half_width_m) + margin;
}

inline bool inObstacleHeightBand(const LidarPoint & p, const CarLidarParams & params)
{
  const double lo = std::min(params.h_min_m, params.h_top_m);
  const double hi = std::max(params.h_min_m, params.h_top_m) +
    std::max(0.0, params.h_margin_m);
  return p.z >= lo && p.z <= hi;
}

inline bool isObstacleReturn(const LidarPoint & p, const CarLidarParams & params)
{
  return finitePoint(p) && !insideSelfEnvelope(p, params) && inObstacleHeightBand(p, params);
}

// A downward beam proves free space only in the interval where its ray is below h_min.
inline std::optional<FreeSegment> freeSegmentFromGroundReturn(
  double sensor_height_m, double down_angle_rad, double ground_z_m,
  double h_min_m, double range_m)
{
  if (!(sensor_height_m > ground_z_m) || !(down_angle_rad > 0.0) ||
    !(range_m > 0.0) || !std::isfinite(sensor_height_m) || !std::isfinite(ground_z_m) ||
    !std::isfinite(down_angle_rad) || !std::isfinite(h_min_m))
  {
    return std::nullopt;
  }
  const double tan_down = std::tan(down_angle_rad);
  if (!(tan_down > 0.0) || !std::isfinite(tan_down)) {return std::nullopt;}
  const double dg = (sensor_height_m - ground_z_m) / tan_down;
  if (!(dg > 0.0) || dg > range_m) {return std::nullopt;}
  const double clear_height = std::max(0.0, h_min_m);
  const double start = dg * (1.0 - clear_height / (sensor_height_m - ground_z_m));
  return FreeSegment{std::clamp(start, 0.0, dg), dg, down_angle_rad};
}

// Both sources describe the same cell; positive evidence cannot be cleared by the other source.
inline int8_t mergeEvidenceCell(int8_t camera, int8_t lidar)
{
  return std::max(camera, lidar);
}

inline std::vector<LidarPoint> filterObstacleReturns(
  const std::vector<LidarPoint> & points, const CarLidarParams & params)
{
  std::vector<LidarPoint> out;
  out.reserve(points.size());
  for (const auto & p : points) {
    if (isObstacleReturn(p, params)) {out.push_back(p);}
  }
  return out;
}

}  // namespace agc_perception

#endif  // AGC_PERCEPTION__CAR_LIDAR_GEOMETRY_HPP_
