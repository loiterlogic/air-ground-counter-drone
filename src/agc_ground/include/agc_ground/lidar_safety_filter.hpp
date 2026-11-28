#ifndef AGC_GROUND__LIDAR_SAFETY_FILTER_HPP_
#define AGC_GROUND__LIDAR_SAFETY_FILTER_HPP_

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace agc_ground
{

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

}  // namespace agc_ground

#endif  // AGC_GROUND__LIDAR_SAFETY_FILTER_HPP_
