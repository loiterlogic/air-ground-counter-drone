#ifndef AGC_PERCEPTION__NADIR_SELF_OCCLUSION_HPP_
#define AGC_PERCEPTION__NADIR_SELF_OCCLUSION_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <optional>
#include <vector>

#include <opencv2/imgproc.hpp>

#include "agc_perception/camera_geometry.hpp"

namespace agc_perception
{

struct CarVisualBox
{
  Vec3 min;
  Vec3 max;
};

inline constexpr double kCarRegistrationLimitM = 1.0;
inline constexpr double kCarRegistrationResolutionM = 0.05;
inline constexpr double kCarDepthSigma = 3.0;
// The 6 Hz depth stream may miss up to three fits before the correction expires.
inline constexpr double kCarRegistrationHoldS = 0.55;

struct CarVisualRegistration
{
  Vec3 offset;
  bool full;
};

inline std::optional<CarVisualRegistration> estimateCarVisualOffset(
  const std::vector<Vec3> & points, const CarVisualBox & bounds, const Vec3 & observer,
  double longitudinal_prior = 0.0, const std::optional<Vec3> & previous_offset = std::nullopt)
{
  // Seek one connected, car-sized return near the odometry prior (ADR-0064).
  constexpr double resolution = kCarRegistrationResolutionM;
  constexpr int side = 81;
  const auto cell = [](double x) {return static_cast<int>(std::floor(x / resolution + side / 2));};
  cv::Mat support(side, side, CV_8UC1, cv::Scalar(0));
  for (const auto & p : points) {
    const int x = cell(p.x), y = cell(p.y);
    if (x >= 0 && x < side && y >= 0 && y < side) {support.at<uint8_t>(y, x) = 255;}
  }
  cv::dilate(support, support, cv::Mat());
  cv::Mat labels, stats, centroids;
  const int count = cv::connectedComponentsWithStats(support, labels, stats, centroids, 8);
  const double expected_x = 0.5 * (bounds.min.x + bounds.max.x);
  const double expected_y = 0.5 * (bounds.min.y + bounds.max.y);
  const double length = bounds.max.x - bounds.min.x;
  const double width = bounds.max.y - bounds.min.y;
  const double forward = observer.x - expected_x;
  const double height_above_roof = observer.z - bounds.max.z;
  const bool end_view = std::abs(forward) >= length &&
    std::abs(forward) >= 2.0 * std::abs(observer.y - expected_y) &&
    height_above_roof > 0.0 && height_above_roof <= std::abs(forward);
  std::vector<std::vector<double>> xs(count), ys(count);
  for (const auto & p : points) {
    const int x = cell(p.x), y = cell(p.y);
    if (x < 0 || x >= side || y < 0 || y >= side) {continue;}
    const int label = labels.at<int>(y, x);
    xs[label].push_back(p.x);
    ys[label].push_back(p.y);
  }
  const auto interval = [](std::vector<double> & coordinates) {
      // Trim the silhouette edges independently of how densely each face is sampled.
      const auto low = coordinates.begin() + coordinates.size() / 20;
      const auto high = coordinates.end() - 1 - coordinates.size() / 20;
      std::nth_element(coordinates.begin(), low, coordinates.end());
      std::nth_element(low + 1, high, coordinates.end());
      return std::pair<double, double>{*low, *high};
    };
  std::optional<Vec3> match;
  std::optional<Vec3> end_match;
  bool prior_supported = false;
  bool prior_ambiguous = false;
  bool end_ambiguous = false;
  for (int i = 1; i < count; ++i) {
    const double x = (centroids.at<double>(i, 0) + 0.5 - side / 2) * resolution;
    const double y = (centroids.at<double>(i, 1) + 0.5 - side / 2) * resolution;
    if (std::hypot(x - expected_x, y - expected_y) > kCarRegistrationLimitM + resolution ||
      xs[i].size() < 12)
    {
      continue;
    }
    const auto [xlo, xhi] = interval(xs[i]);
    const auto [ylo, yhi] = interval(ys[i]);
    const double observed_length = xhi - xlo;
    const double observed_width = yhi - ylo;
    const double area = stats.at<int>(i, cv::CC_STAT_AREA) * resolution * resolution;
    const Vec3 offset{0.5 * (xlo + xhi) - expected_x, 0.5 * (ylo + yhi) - expected_y, 0.0};
    if (area >= 0.35 * length * width &&
      observed_length >= 0.55 * length && observed_length <= length + 0.35 &&
      observed_width >= 0.55 * width && observed_width <= width + 0.35 &&
      std::hypot(offset.x, offset.y) <= kCarRegistrationLimitM)
    {
      if (match) {return std::nullopt;}
      match = offset;
      continue;
    }

    // A partial component may not locate both silhouette edges. Its current roof returns
    // can still verify a previous alignment if they span the body and fit its shifted outline.
    if (previous_offset && observed_length >= 2.0 * resolution && observed_width >= 0.55 * width &&
      area >= 0.35 * observed_length * observed_width &&
      xlo >= bounds.min.x + previous_offset->x - resolution &&
      xhi <= bounds.max.x + previous_offset->x + resolution &&
      ylo >= bounds.min.y + previous_offset->y - resolution &&
      yhi <= bounds.max.y + previous_offset->y + resolution)
    {
      prior_ambiguous = prior_ambiguous || prior_supported;
      prior_supported = true;
    }

    // A low view from one end can see both sides while the far end is occluded.
    // Keep the longitudinal prior and use the width only when it agrees with the body.
    if (end_view && observed_length >= 2.0 * resolution &&
      area >= 0.35 * observed_length * width &&
      observed_width >= 0.8 * width && observed_width <= width + 2.0 * resolution &&
      xlo >= bounds.min.x + longitudinal_prior - resolution &&
      xhi <= bounds.max.x + longitudinal_prior + resolution &&
      std::copysign(1.0, forward) * (offset.x - longitudinal_prior) >= -resolution &&
      std::abs(offset.y) <= 0.5 * width + resolution &&
      std::hypot(longitudinal_prior, offset.y) <= kCarRegistrationLimitM)
    {
      end_ambiguous = end_ambiguous || end_match.has_value();
      end_match = Vec3{longitudinal_prior, offset.y, 0.0};
    }
  }
  if (match) {return CarVisualRegistration{*match, true};}
  if (!end_ambiguous && end_match) {return CarVisualRegistration{*end_match, false};}
  if (previous_offset && !end_ambiguous && prior_supported && !prior_ambiguous) {
    return CarVisualRegistration{*previous_offset, false};
  }
  return std::nullopt;
}

inline std::optional<Vec3> matchCarVisualReturn(
  const Vec3 & point, const Vec3 & origin, double fractional_depth_error,
  const std::vector<CarVisualBox> & boxes, double lateral_tolerance = 0.0)
{
  const std::array<double, 3> p{point.x, point.y, point.z};
  const std::array<double, 3> ray{point.x - origin.x, point.y - origin.y, point.z - origin.z};
  double best = fractional_depth_error;
  std::optional<Vec3> hit;
  for (const auto & box : boxes) {
    const std::array<double, 3> lo{
      box.min.x - lateral_tolerance, box.min.y - lateral_tolerance, box.min.z};
    const std::array<double, 3> hi{
      box.max.x + lateral_tolerance, box.max.y + lateral_tolerance, box.max.z};
    double enter = -fractional_depth_error, leave = fractional_depth_error;
    for (size_t j = 0; j < p.size(); ++j) {
      if (std::abs(ray[j]) < 1e-9) {
        if (p[j] < lo[j] || p[j] > hi[j]) {enter = 1.0; leave = 0.0; break;}
        continue;
      }
      const double a = (lo[j] - p[j]) / ray[j], b = (hi[j] - p[j]) / ray[j];
      enter = std::max(enter, std::min(a, b));
      leave = std::min(leave, std::max(a, b));
    }
    if (enter > leave) {continue;}
    const double t = std::clamp(0.0, enter, leave);
    if (std::abs(t) > best) {continue;}
    best = std::abs(t);
    hit = Vec3{
      std::clamp(p[0] + t * ray[0], box.min.x, box.max.x),
      std::clamp(p[1] + t * ray[1], box.min.y, box.max.y), p[2] + t * ray[2]};
  }
  return hit;
}

}  // namespace agc_perception

#endif  // AGC_PERCEPTION__NADIR_SELF_OCCLUSION_HPP_
