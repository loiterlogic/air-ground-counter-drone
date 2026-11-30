#ifndef AGC_PERCEPTION__GROUND_ODOM_FRESHNESS_HPP_
#define AGC_PERCEPTION__GROUND_ODOM_FRESHNESS_HPP_

#include <cmath>

namespace agc_perception
{

enum class GroundOdomFreshness {kFresh, kMinorNegativeSkew, kClockAnomaly, kStale};

inline GroundOdomFreshness groundOdomFreshness(
  double now_s, double stamp_s, double max_age_s, double clock_skew_tolerance_s)
{
  if (!std::isfinite(now_s) || !std::isfinite(stamp_s) ||
    !(stamp_s > 0.0) || !(now_s >= 0.0) ||
    !(clock_skew_tolerance_s >= 0.0 && clock_skew_tolerance_s < max_age_s) ||
    !std::isfinite(max_age_s) || stamp_s > now_s + clock_skew_tolerance_s)
  {
    return GroundOdomFreshness::kClockAnomaly;
  }
  if (stamp_s > now_s) {return GroundOdomFreshness::kMinorNegativeSkew;}
  if (now_s - stamp_s > max_age_s) {return GroundOdomFreshness::kStale;}
  return GroundOdomFreshness::kFresh;
}

}  // namespace agc_perception

#endif  // AGC_PERCEPTION__GROUND_ODOM_FRESHNESS_HPP_
