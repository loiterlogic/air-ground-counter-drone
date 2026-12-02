#include "agc_perception/target_visibility.hpp"

#include <gtest/gtest.h>

namespace agc_perception
{
namespace
{
const TargetCameraPose camera{{0, 0, 0}, {{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}}};
const TargetVisibilityConfig config{0.5, 21.5, 1.0, 0.5, 0.32, 0.4, 30.0};

TEST(TargetVisibility, TruthRequiresNeitherCameraNorGeometry)
{
  TargetObservationPolicy truth;
  truth.reset(5.0);
  EXPECT_EQ(truth.assess(5.1, {-1000.0, 0.0, 0.0}, std::nullopt), TargetSample::Truth);
  EXPECT_FALSE(truth.cueActive(5.1));
}

TEST(TargetVisibility, GeometryChecksSlantRangeAndRectangularFrustum)
{
  TargetObservationPolicy policy(config, {});
  EXPECT_EQ(policy.assess(1.0, {0.499, 0, 0}, camera), TargetSample::Range);
  EXPECT_EQ(policy.assess(1.0, {0.5, 0, 0}, camera), TargetSample::Visible);
  EXPECT_EQ(policy.assess(1.0, {21.5, 0, 0}, camera), TargetSample::Visible);
  EXPECT_EQ(policy.assess(1.0, {21.501, 0, 0}, camera), TargetSample::Range);
  EXPECT_EQ(policy.assess(1.0, {-5, 0, 0}, camera), TargetSample::Fov);
  EXPECT_EQ(policy.assess(1.0, {5, 5, 2.5}, camera), TargetSample::Visible);
  for (double sign : {-1.0, 1.0}) {
    EXPECT_EQ(policy.assess(1.0, {5, sign * 5.01, 0}, camera), TargetSample::Fov);
    EXPECT_EQ(policy.assess(1.0, {5, 5, sign * 2.51}, camera), TargetSample::Fov);
  }
}

TEST(TargetVisibility, YardStandoffFitsThePitchedCamera)
{
  const double pi = std::acos(-1.0);
  const double c = std::cos(pi / 12.0), s = std::sin(pi / 12.0);
  const TargetCameraPose pitched{{0, 0, 14}, {{{c, 0, -s}, {0, 1, 0}, {s, 0, c}}}};
  const TargetVisibilityConfig yard{
    0.5, 640.0 * 0.32 / (8.0 * std::tan(50 * pi / 180.0)),
    std::tan(50 * pi / 180.0), std::tan(pi / 6.0), 0.32, 0.4, 0.0};
  TargetObservationPolicy policy(yard, {});
  EXPECT_NEAR(policy.maxRange(), 21.48, 0.03);
  EXPECT_EQ(policy.assess(1.0, {8, 0, 12}, pitched), TargetSample::Visible);
  EXPECT_EQ(policy.assess(1.0, {11.2, 0, 12}, pitched), TargetSample::Visible);
}

TEST(TargetVisibility, SlabsAccountForRotationTangencyAndSegmentEndpoints)
{
  const VisibilityBox box{{3, 0, 0}, {1, 1, 1}, 0};
  EXPECT_TRUE(visibilitySegmentHitsBox({0, 1, 0}, {6, 1, 0}, box));
  EXPECT_FALSE(visibilitySegmentHitsBox({0, 1.001, 0}, {6, 1.001, 0}, box));
  EXPECT_FALSE(visibilitySegmentHitsBox({0, 0, 0}, {1.99, 0, 0}, box));
  EXPECT_TRUE(visibilitySegmentHitsBox({0, 0, 0}, {3, 0, 0}, box));
  EXPECT_TRUE(visibilitySegmentHitsBox({3, 0, 0}, {6, 0, 0}, box));
  const VisibilityBox rotated{{3, 0, 0}, {1, 0.25, 1}, std::acos(-1.0) / 2};
  EXPECT_TRUE(visibilitySegmentHitsBox({0, 0.9, 0}, {6, 0.9, 0}, rotated));
  EXPECT_FALSE(visibilitySegmentHitsBox({0, 1.1, 0}, {6, 1.1, 0}, rotated));
}

TEST(TargetVisibility, TwoOutOfFiveUnobstructedRaysPass)
{
  const VisibilityBox partial{{2.5, -0.10, 0}, {0.1, 0.105, 1}, 0};
  const VisibilityBox full{{2.5, 0, 0}, {0.1, 0.25, 1}, 0};
  TargetObservationPolicy minimum(config, {partial});
  auto stricter = config;
  stricter.min_visible_fraction = 0.6;
  TargetObservationPolicy three_required(stricter, {partial});
  TargetObservationPolicy blocked(config, {full});
  const VisibilityPoint target{5, 0, 0};
  EXPECT_EQ(minimum.assess(1.0, target, camera), TargetSample::Visible);
  EXPECT_EQ(three_required.assess(1.0, target, camera), TargetSample::Occlusion);
  EXPECT_EQ(blocked.assess(1.0, target, camera), TargetSample::Occlusion);
}

TEST(TargetVisibility, CueEndsOnVisiblePublicationOrDeadlineAndResetsPerEpoch)
{
  TargetObservationPolicy policy(config, {});
  policy.reset(10.0);
  EXPECT_EQ(policy.assess(11.0, {5, 0, 0}, std::nullopt), TargetSample::Cue);
  EXPECT_EQ(policy.assess(11.0, {5, 0, 0}, camera), TargetSample::Visible);
  // The visible frame has not reached publication (e.g. it was dropped or is queued).
  EXPECT_FALSE(policy.firstAcquireTime());
  EXPECT_TRUE(policy.canRelease(TargetSample::Cue, 11.1));
  EXPECT_FALSE(policy.canRelease(TargetSample::Cue, 40.0));
  EXPECT_EQ(policy.assess(40.0, {5, 0, 0}, std::nullopt), TargetSample::NoOwnPose);
  policy.published(TargetSample::Visible, 40.2);
  EXPECT_EQ(policy.firstAcquireTime(), 40.2);
  EXPECT_FALSE(policy.canRelease(TargetSample::Cue, 40.3));
  EXPECT_EQ(policy.assess(40.3, {-5, 0, 0}, camera), TargetSample::Fov);

  policy.reset(41.0);
  EXPECT_FALSE(policy.firstAcquireTime());
  EXPECT_TRUE(policy.cueActive(41.1));
  policy.published(TargetSample::Visible, 41.2);
  EXPECT_FALSE(policy.canRelease(TargetSample::Cue, 41.3));
  policy.invalidateClock();
  EXPECT_FALSE(policy.cueActive(1.0));
}
}  // namespace
}  // namespace agc_perception
