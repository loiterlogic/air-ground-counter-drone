#include <cmath>
#include <vector>

#include <gtest/gtest.h>

#include "agc_perception/car_lidar_geometry.hpp"
#include "agc_perception/log_odds_grid.hpp"

using agc_perception::CarLidarParams;
using agc_perception::LidarPoint;

TEST(CarLidarGeometry, FiltersSelfAndHeightBand)
{
  CarLidarParams p;
  p.self_margin_m = 0.1;
  p.h_min_m = 0.15;
  p.h_top_m = 0.60;
  const auto out = agc_perception::filterObstacleReturns({
    {0.0, 0.0, 0.48}, {0.7, 0.0, 0.30}, {0.7, 0.0, 0.05},
    {0.7, 0.0, 0.80}, {NAN, 0.0, 0.3}}, p);
  ASSERT_EQ(out.size(), 1U);
  EXPECT_DOUBLE_EQ(out.front().x, 0.7);
}

TEST(CarLidarGeometry, GroundReturnProducesConservativeSegment)
{
  const auto s = agc_perception::freeSegmentFromGroundReturn(
    0.48, 15.0 * M_PI / 180.0, 0.0, 0.15, 20.0);
  ASSERT_TRUE(s.has_value());
  EXPECT_NEAR(s->start_m, 1.23, 0.02);
  EXPECT_NEAR(s->end_m, 1.79, 0.02);
}

TEST(CarLidarGeometry, OutOfRangeGroundReturnProvidesNoFreeEvidence)
{
  EXPECT_FALSE(agc_perception::freeSegmentFromGroundReturn(
    0.48, 1.0 * M_PI / 180.0, 0.0, 0.15, 20.0).has_value());
  EXPECT_FALSE(agc_perception::freeSegmentFromGroundReturn(
    0.48, 0.0, 0.0, 0.15, 20.0).has_value());
}

#include "agc_perception/depth_ground.hpp"

TEST(CarLidarGeometry, FusionDoesNotClearPositiveEvidence)
{
  EXPECT_EQ(agc_perception::mergeEvidenceCell(100, 0), 100);
  EXPECT_EQ(agc_perception::mergeEvidenceCell(0, 45), 45);
  EXPECT_EQ(agc_perception::mergeEvidenceCell(-1, 0), 0);
  EXPECT_EQ(agc_perception::mergeEvidenceCell(-1, -1), -1);
}

TEST(DepthGround, GroundSurvivesHigherRoofSamples)
{
  agc_perception::DepthGroundHistogram histogram;
  for (int y = 0; y < 40; ++y) {
    for (int x = 0; x < 40; ++x) {histogram.add(y, x, 40, 40, 3.0);}
  }
  EXPECT_FALSE(histogram.estimate());
  for (int y = 0; y < 40; ++y) {
    for (int x = 0; x < 40; ++x) {
      histogram.add(y, x, 40, 40, x % 3 ? 0.32 : -0.12);
    }
  }
  const auto ground = histogram.estimate();
  ASSERT_TRUE(ground);
  EXPECT_NEAR(*ground, -0.12, 0.025);
}

TEST(CarLidarGeometry, ExpiredFreeCellCannotBecomeFreeWithoutNewObservation)
{
  agc_perception::LogOddsGrid grid;
  grid.reset(1, 1, {});
  grid.beginFrame(1);
  grid.observeMiss(0);
  ASSERT_EQ(grid.snapshot()[0], 0);
  grid.forgetCell(0);
  grid.beginFrame(2);
  EXPECT_EQ(grid.snapshot()[0], -1);
  EXPECT_EQ(grid.hitsAt(0), 0);
}
