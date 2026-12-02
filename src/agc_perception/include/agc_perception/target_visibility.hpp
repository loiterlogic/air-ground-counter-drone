#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <optional>
#include <stdexcept>
#include <utility>
#include <vector>

namespace agc_perception
{
using VisibilityPoint = std::array<double, 3>;

struct VisibilityBox
{
  VisibilityPoint center;
  VisibilityPoint half_size;
  double yaw;
};

struct TargetCameraPose
{
  VisibilityPoint center;
  // Camera FLU basis expressed in world ENU.
  std::array<VisibilityPoint, 3> axes;
};

struct TargetVisibilityConfig
{
  double min_range;
  double max_range;
  double tan_half_hfov;
  double tan_half_vfov;
  double target_span;
  double min_visible_fraction;
  double cue_duration;
};

enum class TargetObservationMode {Truth, Geometry};
enum class TargetSample {Truth, Visible, Cue, NoOwnPose, Range, Fov, Occlusion};

inline constexpr std::array<const char *, 4> target_gate_reasons{
  "no_own_pose", "range", "fov", "occlusion"};

inline double dot(const VisibilityPoint & a, const VisibilityPoint & b)
{
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

inline VisibilityPoint relativeTo(const VisibilityPoint & point, const VisibilityPoint & origin)
{
  return {point[0] - origin[0], point[1] - origin[1], point[2] - origin[2]};
}

inline bool visibilitySegmentHitsBox(
  const VisibilityPoint & from, const VisibilityPoint & to, const VisibilityBox & box)
{
  const double c = std::cos(box.yaw), s = std::sin(box.yaw);
  const auto local = [&](const VisibilityPoint & point) -> VisibilityPoint {
      const auto p = relativeTo(point, box.center);
      return {c * p[0] + s * p[1], -s * p[0] + c * p[1], p[2]};
    };
  const auto start = local(from);
  const auto delta = relativeTo(local(to), start);
  double enter = 0.0, exit = 1.0;
  for (std::size_t axis = 0; axis < start.size(); ++axis) {
    const double half = box.half_size[axis];
    if (std::abs(delta[axis]) < 1e-12) {
      if (std::abs(start[axis]) > half) {return false;}
      continue;
    }
    double near = (-half - start[axis]) / delta[axis];
    double far = (half - start[axis]) / delta[axis];
    if (near > far) {std::swap(near, far);}
    if (near > enter) {enter = near;}
    if (far < exit) {exit = far;}
    if (enter > exit) {return false;}
  }
  return true;
}

class TargetObservationPolicy
{
public:
  TargetObservationPolicy() = default;

  TargetObservationPolicy(TargetVisibilityConfig config, std::vector<VisibilityBox> boxes)
  : mode_(TargetObservationMode::Geometry), config_(config), boxes_(std::move(boxes))
  {
    if (!(std::isfinite(config_.max_range) && config_.min_range >= 0.0 &&
      config_.min_range <= config_.max_range && config_.tan_half_hfov > 0.0 &&
      config_.tan_half_vfov > 0.0 && config_.target_span > 0.0 &&
      config_.min_visible_fraction > 0.0 && config_.min_visible_fraction <= 1.0 &&
      std::isfinite(config_.cue_duration) && config_.cue_duration >= 0.0))
    {
      throw std::invalid_argument("invalid target visibility configuration");
    }
  }

  bool geometryEnabled() const {return mode_ == TargetObservationMode::Geometry;}
  double maxRange() const {return config_.max_range;}
  std::optional<double> firstAcquireTime() const {return first_acquire_;}
  bool cueActive(double time) const
  {
    return geometryEnabled() && epoch_start_ && !first_acquire_ &&
           time >= *epoch_start_ && time - *epoch_start_ < config_.cue_duration;
  }

  void reset(double time)
  {
    epoch_start_ = time;
    first_acquire_.reset();
  }

  void invalidateClock() {epoch_start_.reset();}

  static bool admitted(TargetSample sample)
  {
    return sample <= TargetSample::Cue;
  }

  TargetSample assess(
    double time, const VisibilityPoint & target, const std::optional<TargetCameraPose> & camera) const
  {
    if (!geometryEnabled()) {return TargetSample::Truth;}
    const auto result = camera ? visibility(target, *camera) : TargetSample::NoOwnPose;
    return result != TargetSample::Visible && cueActive(time) ? TargetSample::Cue : result;
  }

  bool canRelease(TargetSample sample, double time) const
  {
    return sample != TargetSample::Cue || cueActive(time);
  }

  void published(TargetSample sample, double time)
  {
    if (sample == TargetSample::Visible && !first_acquire_) {first_acquire_ = time;}
  }

private:
  TargetSample visibility(const VisibilityPoint & target, const TargetCameraPose & camera) const
  {
    const auto delta = relativeTo(target, camera.center);
    const double distance = std::hypot(delta[0], delta[1], delta[2]);
    if (!(distance >= config_.min_range && distance <= config_.max_range)) {
      return TargetSample::Range;
    }
    const double forward = dot(delta, camera.axes[0]);
    if (!(forward > 0.0 &&
      std::abs(dot(delta, camera.axes[1])) <= forward * config_.tan_half_hfov &&
      std::abs(dot(delta, camera.axes[2])) <= forward * config_.tan_half_vfov))
    {
      return TargetSample::Fov;
    }
    const double half = config_.target_span / 2.0;
    const std::array<VisibilityPoint, 5> offsets{
      {{0.0, 0.0, 0.0}, {-half, -half, 0.0}, {-half, half, 0.0},
        {half, -half, 0.0}, {half, half, 0.0}}};
    int visible = 0;
    for (const auto & offset : offsets) {
      const VisibilityPoint point{target[0] + offset[0], target[1] + offset[1], target[2]};
      bool blocked = false;
      for (const auto & box : boxes_) {
        if (visibilitySegmentHitsBox(camera.center, point, box)) {
          blocked = true;
          break;
        }
      }
      if (!blocked) {++visible;}
    }
    return visible >= 5.0 * config_.min_visible_fraction ?
           TargetSample::Visible : TargetSample::Occlusion;
  }

  TargetObservationMode mode_{TargetObservationMode::Truth};
  TargetVisibilityConfig config_{};
  std::vector<VisibilityBox> boxes_;
  std::optional<double> epoch_start_, first_acquire_;
};
}  // namespace agc_perception
