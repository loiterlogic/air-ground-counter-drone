// 跨帧障碍实例关联与 MAD 稳健形状平滑纯核单测（零 ROS 依赖）。

#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "agc_perception/nadir_track_filter.hpp"

namespace
{

agc_perception::Obb makeObb(
  double cx, double cy, double sx, double sy, double yaw = 0.0,
  double z_min = 0.0, double z_max = 2.0, int area_px = 100)
{
  agc_perception::Obb o;
  o.cx = cx;
  o.cy = cy;
  o.sx = sx;
  o.sy = sy;
  o.yaw = yaw;
  o.z_min = z_min;
  o.z_max = z_max;
  o.area_px = area_px;
  return o;
}

}  // namespace

TEST(NadirTrackFilter, AssignsStableIdsAndMapsLabelsAcrossFrames)
{
  agc_perception::NadirTrackFilterConfig cfg;
  cfg.gate_m = 2.5;
  cfg.window_n = 5;
  cfg.mad_k = 3.0;
  cfg.max_misses = 2;
  agc_perception::NadirTrackFilter filter(cfg);

  const auto f1 = filter.update(
    {makeObb(1.0, 2.0, 1.0, 1.0), makeObb(10.0, 10.0, 2.0, 1.5)},
    {7, 12}, 20);
  ASSERT_EQ(f1.published.size(), 2u);
  EXPECT_EQ(f1.published[0].id, "nadir_0");
  EXPECT_EQ(f1.published[1].id, "nadir_1");
  EXPECT_EQ(f1.label_to_id.at(7), "nadir_0");
  EXPECT_EQ(f1.label_to_id.at(12), "nadir_1");
  EXPECT_EQ(filter.activeCount(), 2u);

  // 下一帧顺序互换且质心微移：必须通过最近邻保持原 id 与 label 映射一致
  const auto f2 = filter.update(
    {makeObb(10.2, 9.9, 2.0, 1.5), makeObb(1.1, 2.1, 1.0, 1.0)},
    {21, 9}, 20);
  ASSERT_EQ(f2.published.size(), 2u);
  EXPECT_EQ(f2.published[0].id, "nadir_1");
  EXPECT_EQ(f2.published[1].id, "nadir_0");
  EXPECT_EQ(f2.published[0].state.hits, 2);
  EXPECT_EQ(f2.published[1].state.hits, 2);
  EXPECT_EQ(f2.label_to_id.at(21), "nadir_1");
  EXPECT_EQ(f2.label_to_id.at(9), "nadir_0");
}

TEST(NadirTrackFilter, FiltersInvalidOrSmallObbsWithoutCreatingTracks)
{
  agc_perception::NadirTrackFilter filter;
  const auto res = filter.update(
    {
      makeObb(0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 1.0, 50),
      makeObb(1.0, 1.0, 1.0, 1.0, 0.0, 0.0, 1.0, 10),
      makeObb(3.0, 4.0, 1.2, 0.8, 0.1, 0.2, 1.8, 30),
    },
    {5}, 20);
  ASSERT_EQ(res.published.size(), 1u);
  EXPECT_EQ(res.published[0].id, "nadir_0");
  EXPECT_NEAR(res.published[0].state.sz, 1.6, 1e-9);
  EXPECT_NEAR(res.published[0].state.zc, 1.0, 1e-9);
  EXPECT_EQ(res.label_to_id.at(5), "nadir_0");
  EXPECT_EQ(filter.activeCount(), 1u);
}

TEST(NadirTrackFilter, RejectsSingleFrameShapeOutlierViaMad)
{
  agc_perception::NadirTrackFilterConfig cfg;
  cfg.window_n = 7;
  cfg.mad_k = 3.0;
  agc_perception::NadirTrackFilter filter(cfg);

  const std::vector<double> normal_sx = {2.0, 2.05, 1.98, 2.02, 1.99, 2.01};
  for (double sx : normal_sx) {
    filter.update({makeObb(5.0, 5.0, sx, 1.5, 0.2)}, {1}, 20);
  }
  // 单帧侧墙异常外扩到 4.8 m：MAD 必须将其剔除，输出维持在 ~2.0 m
  const auto spike = filter.update({makeObb(5.0, 5.0, 4.8, 1.5, 0.2)}, {1}, 20);
  ASSERT_EQ(spike.published.size(), 1u);
  EXPECT_GT(spike.rejected_this_frame, 0);
  EXPECT_GT(filter.rejectedTotal(), 0);
  EXPECT_NEAR(spike.published[0].state.sx, 2.0, 0.06);
}

TEST(NadirTrackFilter, RetainsMissedTrackUntilMaxMissesThenExpires)
{
  agc_perception::NadirTrackFilterConfig cfg;
  cfg.max_misses = 2;
  agc_perception::NadirTrackFilter filter(cfg);

  const auto f1 = filter.update({makeObb(2.0, 3.0, 1.0, 1.0)}, {3}, 20);
  ASSERT_EQ(f1.published.size(), 1u);
  EXPECT_EQ(f1.published[0].id, "nadir_0");

  // 连续 2 帧漏检仍保留
  EXPECT_TRUE(filter.update({}, {}, 20).published.empty());
  EXPECT_EQ(filter.activeCount(), 1u);
  EXPECT_TRUE(filter.update({}, {}, 20).published.empty());
  EXPECT_EQ(filter.activeCount(), 1u);

  // 第 2 帧内重新出现可续接原 id；若再漏检第 3 帧则淘汰
  EXPECT_TRUE(filter.update({}, {}, 20).published.empty());
  EXPECT_EQ(filter.activeCount(), 0u);

  const auto reborn = filter.update({makeObb(2.0, 3.0, 1.0, 1.0)}, {3}, 20);
  ASSERT_EQ(reborn.published.size(), 1u);
  EXPECT_EQ(reborn.published[0].id, "nadir_1");
}

TEST(NadirTrackFilter, AngleSmoothingUnwrapsAcrossPiBoundary)
{
  agc_perception::NadirTrackFilterConfig cfg;
  cfg.window_n = 5;
  cfg.mad_k = 3.0;
  agc_perception::NadirTrackFilter filter(cfg);

  filter.update({makeObb(0.0, 0.0, 2.0, 1.0, 3.10)}, {1}, 20);
  const auto f2 = filter.update({makeObb(0.0, 0.0, 2.0, 1.0, -3.12)}, {1}, 20);
  ASSERT_EQ(f2.published.size(), 1u);
  // 跨 ±π 边界不应平均到 0 附近，必须保持在 ±π 附近
  EXPECT_GT(std::fabs(f2.published[0].state.yaw), 3.0);
}
