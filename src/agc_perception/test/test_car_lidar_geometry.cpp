#include <cmath>
#include <random>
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
  std::vector<agc_perception::DepthGroundSample> samples;
  for (int y = 0; y < 24; ++y) {
    for (int x = 0; x < 24; ++x) {
      samples.push_back({{x - 12.0, y - 12.0, 3.0}, 0.06, 4 * (y / 6) + x / 6});
    }
  }
  EXPECT_FALSE(agc_perception::estimateDepthGround(samples));
  for (auto & sample : samples) {
    sample.point.z = static_cast<int>(sample.point.x) % 3 ? 0.32 : -0.12;
  }
  const auto ground = agc_perception::estimateDepthGround(samples);
  ASSERT_TRUE(ground);
  EXPECT_NEAR(ground->height_at_camera, -0.12, 0.025);
}

TEST(DepthGround, TiltedYardFloorWithDepthNoiseDoesNotBecomeAnObstacle)
{
  std::mt19937 rng(71);
  std::normal_distribution<double> noise(0.0, 0.08);
  std::vector<agc_perception::DepthGroundSample> samples;
  for (int y = 0; y < 24; ++y) {
    for (int x = 0; x < 24; ++x) {
      const double dx = x - 12.0, dy = y - 12.0;
      const double roof = x >= 17 && y >= 17 ? 3.0 : 0.0;
      const double z = 0.90 - 0.10 * dx + 0.012 * dy + roof + noise(rng);
      samples.push_back({{dx, dy, z}, 0.08, 4 * (y / 6) + x / 6});
    }
  }
  const auto ground = agc_perception::estimateDepthGround(samples);
  ASSERT_TRUE(ground);
  EXPECT_NEAR(ground->height_at_camera, 0.90, 0.03);
  EXPECT_NEAR(ground->slope_x, -0.10, 0.003);
  EXPECT_NEAR(ground->slope_y, 0.012, 0.003);
  constexpr double projected_yard_start_z = 0.90 + 0.10 * 20.0 + 0.012;
  const double estimated_yard_start_z = ground->heightAt(-20.0, 1.0);
  EXPECT_NEAR(estimated_yard_start_z, projected_yard_start_z, 0.08);
  EXPECT_GT(projected_yard_start_z + 0.30 - estimated_yard_start_z, 0.15);
}

TEST(DepthGround, RejectsSupportConcentratedInOneImageTile)
{
  std::vector<agc_perception::DepthGroundSample> samples;
  for (int y = 0; y < 8; ++y) {
    for (int x = 0; x < 8; ++x) {
      samples.push_back({{static_cast<double>(x), static_cast<double>(y), 0.8}, 0.08, 0});
    }
  }
  EXPECT_FALSE(agc_perception::estimateDepthGround(samples));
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
