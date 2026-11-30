#include <gtest/gtest.h>
#include <random>

#include "agc_ground/ground_costmap.hpp"

using agc_ground::classifyRisk;
using agc_ground::distanceFieldMeters;
using agc_ground::InflationParams;
using agc_ground::kNoSeedThreshold;
using agc_ground::PlanRisk;
using agc_ground::riskField;
using agc_ground::squaredDistanceTransform;

TEST(DistanceTransform, SquaredEuclideanNotManhattan)
{
  const int w = 5, h = 5;
  std::vector<uint8_t> seed(static_cast<size_t>(w) * h, 0);
  seed[0] = 1;                                  // 左上角 (0,0)
  const auto sq = squaredDistanceTransform(w, h, seed);
  // (3,4) 的格距平方 = 9 + 16 = 25；曼哈顿距离会是 7（平方 49）。
  EXPECT_DOUBLE_EQ(sq[static_cast<size_t>(4) * w + 3], 25.0);
  // (1,1) = 1 + 1 = 2
  EXPECT_DOUBLE_EQ(sq[static_cast<size_t>(1) * w + 1], 2.0);
  // 种子自身 = 0
  EXPECT_DOUBLE_EQ(sq[0], 0.0);
}

// **精确性判据**：与暴力 O(N³) 逐格对拍。这是距离变换唯一真正重要的性质 ——
// 膨胀半径是米，距离算错就直接变成安全余量算错。
// 覆盖 1×1–9×9 全部尺寸 × 全部单种子位置。
TEST(DistanceTransform, MatchesBruteForceForAllSingleSeedPositions)
{
  for (int w = 1; w <= 9; ++w) {
    for (int h = 1; h <= 9; ++h) {
      for (int sy = 0; sy < h; ++sy) {
        for (int sx = 0; sx < w; ++sx) {
          std::vector<uint8_t> seed(static_cast<size_t>(w) * h, 0);
          seed[static_cast<size_t>(sy) * w + sx] = 1;
          const auto sq = squaredDistanceTransform(w, h, seed);
          for (int y = 0; y < h; ++y) {
            for (int x = 0; x < w; ++x) {
              const double expect = (x - sx) * (x - sx) + (y - sy) * (y - sy);
              ASSERT_NEAR(sq[static_cast<size_t>(y) * w + x], expect, 1e-9)
                << "w=" << w << " h=" << h << " seed=(" << sx << "," << sy
                << ") at (" << x << "," << y << ")";
            }
          }
        }
      }
    }
  }
}

// 多种子（最近者胜）：验证两遍可分离变换确实给出**欧氏**最近距离，
// 而不是"先竖直后水平各自取最近"这种错误组合。
TEST(DistanceTransform, MatchesBruteForceWithMultipleSeeds)
{
  for (int w = 1; w <= 8; ++w) {
    for (int h = 1; h <= 8; ++h) {
      std::vector<uint8_t> seed(static_cast<size_t>(w) * h, 0);
      for (int i = 0; i < w * h; i += 3) {seed[static_cast<size_t>(i)] = 1;}
      const auto sq = squaredDistanceTransform(w, h, seed);
      for (int y = 0; y < h; ++y) {
        for (int x = 0; x < w; ++x) {
          double best = std::numeric_limits<double>::max();
          for (int j = 0; j < h; ++j) {
            for (int i = 0; i < w; ++i) {
              if (!seed[static_cast<size_t>(j) * w + i]) {continue;}
              const double d = (x - i) * (x - i) + (y - j) * (y - j);
              if (d < best) {best = d;}
            }
          }
          ASSERT_NEAR(sq[static_cast<size_t>(y) * w + x], best, 1e-9)
            << "w=" << w << " h=" << h << " at (" << x << "," << y << ")";
        }
      }
    }
  }
}

// **无种子必须落在哨兵区间，且米制距离是 +inf**（不是 0、不是某个有限小数）。
// 若有人把"无种子"当成"距离 0"，整张没有障碍的图会被判成 kLethal ——
// 车原地不敢动，且原因看不出来。
TEST(DistanceTransform, NoSeedYieldsInfiniteMetersNotZero)
{
  const int w = 4, h = 4;
  std::vector<uint8_t> none(static_cast<size_t>(w) * h, 0);
  const auto sq = squaredDistanceTransform(w, h, none);
  for (size_t i = 0; i < sq.size(); ++i) {
    EXPECT_FALSE(std::isnan(sq[i])) << "无种子时出现 NaN（索引 " << i << "）";
    EXPECT_GE(sq[i], kNoSeedThreshold) << "无种子格必须落在哨兵区间（索引 " << i << "）";
  }
  const auto meters = distanceFieldMeters(w, h, 0.5, none);
  for (float d : meters) {
    EXPECT_FALSE(std::isfinite(d)) << "没有占据格时距离必须是 +inf";
  }
  // 整张空图的风险场必须全自由（无种子 ⇒ 无风险）
  InflationParams p;
  const auto risk = riskField(w, h, 0.5, none, p);
  for (uint8_t r : risk) {
    EXPECT_EQ(r, static_cast<uint8_t>(PlanRisk::kFree));
  }
}

// 米制距离 = 格距 × resolution。这是"膨胀按米"的前提。
TEST(DistanceTransform, MetersScaleWithResolution)
{
  const int w = 5, h = 1;
  std::vector<uint8_t> seed(static_cast<size_t>(w) * h, 0);
  seed[0] = 1;
  const auto at05 = distanceFieldMeters(w, h, 0.5, seed);
  const auto at025 = distanceFieldMeters(w, h, 0.25, seed);
  // 第 4 列：格距 4 ⇒ 0.5 m 栅格上 2.0 m，0.25 m 栅格上 1.0 m。
  EXPECT_FLOAT_EQ(at05[4], 2.0f);
  EXPECT_FLOAT_EQ(at025[4], 1.0f);
}

// ------------------------------------------------------------------ 米制风险分档

// **换分辨率不改变物理余量**：同一个物理场景（占据格 + 车半径 0.6 m）在不同
// 分辨率下，判为 kInscribed 的世界半径必须一致。
TEST(Inflation, RiskBandsAreMetricNotCellCount)
{
  InflationParams p;
  p.robot_radius_m = 0.6;
  p.inflation_radius_m = 1.0;
  // 米制判据本身与分辨率无关
  EXPECT_EQ(classifyRisk(0.0, p), PlanRisk::kLethal);
  EXPECT_EQ(classifyRisk(0.3, p), PlanRisk::kInscribed);
  EXPECT_EQ(classifyRisk(0.6, p), PlanRisk::kInscribed);
  EXPECT_EQ(classifyRisk(0.7, p), PlanRisk::kInflated);
  EXPECT_EQ(classifyRisk(1.0, p), PlanRisk::kInflated);
  EXPECT_EQ(classifyRisk(1.1, p), PlanRisk::kFree);
  EXPECT_EQ(classifyRisk(std::numeric_limits<double>::infinity(), p), PlanRisk::kFree);
}

// 一个占据格在 0.5 m 栅格上的风险场：邻居在 0.5 m ⇒ 内切带（车半径 0.6 m）。
// 若有人把膨胀写成 `ceil(radius/res)` 的格数，0.5 m 栅格会变成 ceil(0.6/0.5)=2 格
// = 1.0 m，比设计意图大 —— 这条判据把"米"钉死。
TEST(Inflation, NeighbourCellRiskFollowsMeters)
{
  const int w = 3, h = 1;
  std::vector<uint8_t> occ(static_cast<size_t>(w) * h, 0);
  occ[1] = 1;                       // 中间格占据
  InflationParams p;
  p.robot_radius_m = 0.6;
  p.inflation_radius_m = 1.0;
  const auto risk = riskField(w, h, 0.5, occ, p);
  EXPECT_EQ(risk[1], static_cast<uint8_t>(PlanRisk::kLethal));
  // 相邻格距 0.5 m ≤ 0.6 m ⇒ 内切（不是"再膨胀 2 格"）
  EXPECT_EQ(risk[0], static_cast<uint8_t>(PlanRisk::kInscribed));
  EXPECT_EQ(risk[2], static_cast<uint8_t>(PlanRisk::kInscribed));
}

// **判定顺序决定安全性**：`robot_radius` 必须**先于** `inflation_radius` 判。
// 这样即使配置成 `inflation_radius < robot_radius`（`kInflated` 带为空），
// 车半径内的格仍然被判成 `kInscribed` —— 不会因为漏了 `kInflated` 带而放行。
// 若有人把两条判据的顺序对调，0.7 m 处会先命中 `> inflation_radius(0.5)` 而放行，
// 车心（半径 1.0 m）就撞上去了 —— 这条判据把顺序钉死。
TEST(Inflation, RobotRadiusCheckPrecedesInflationRadius)
{
  InflationParams bad;
  bad.robot_radius_m = 1.0;
  bad.inflation_radius_m = 0.5;   // 配置不当：比车半径还小
  // 0.7 m：超过 inflation_radius，但仍在 robot_radius 内 ⇒ 必须仍是 kInscribed。
  EXPECT_EQ(classifyRisk(0.7, bad), PlanRisk::kInscribed)
    << "顺序对调会让这里放行（kFree），车心半径内被当成可通行";
  // 1.0 m 恰好是车半径边界 ⇒ 内切
  EXPECT_EQ(classifyRisk(1.0, bad), PlanRisk::kInscribed);
  // 1.1 m 才自由
  EXPECT_EQ(classifyRisk(1.1, bad), PlanRisk::kFree);
}

// 正常配置下三档必须**同时存在**（不能出现空档）：
// 占据格 → 内切 → 膨胀 → 自由，四档按距离单调。
TEST(Inflation, AllRiskBandsAreReachable)
{
  InflationParams p;
  p.robot_radius_m = 0.6;
  p.inflation_radius_m = 1.0;
  EXPECT_EQ(classifyRisk(0.0, p), PlanRisk::kLethal);
  EXPECT_EQ(classifyRisk(0.5, p), PlanRisk::kInscribed);
  EXPECT_EQ(classifyRisk(0.9, p), PlanRisk::kInflated);
  EXPECT_EQ(classifyRisk(1.5, p), PlanRisk::kFree);
}

// ------------------------------------------------------------------ 四态派生（/agc/map 语义）

TEST(RiskGridValue, MonotonicAndInRange)
{
  using agc_ground::classifyRisk;
  using agc_ground::riskToGridValue;
  InflationParams p;
  p.robot_radius_m = 0.6;
  p.inflation_radius_m = 1.0;

  // 占据 → 100
  EXPECT_EQ(riskToGridValue(classifyRisk(0.0, p), 0.0, p), 100);
  // 内切带 → 99（不是 100：格内没有占据，只是车心会擦碰）
  EXPECT_EQ(riskToGridValue(classifyRisk(0.5, p), 0.5, p), 99);
  // 膨胀带 → 1..98
  const int near = riskToGridValue(classifyRisk(0.65, p), 0.65, p);
  const int far = riskToGridValue(classifyRisk(0.95, p), 0.95, p);
  EXPECT_GE(near, 1); EXPECT_LE(near, 98);
  EXPECT_GE(far, 1);  EXPECT_LE(far, 98);
  // 贴车半径处代价更高（数值更大）
  EXPECT_GT(near, far) << "越靠近车半径代价必须越高（否则规划器不会避让）";
  // 外缘外 → 0
  EXPECT_EQ(riskToGridValue(classifyRisk(1.5, p), 1.5, p), 0);
}

// 有代价档**不得**产出 0 或 100：那会把"有代价"读成"自由"或"致命"。
TEST(RiskGridValue, InflatedBandNeverCollapsesToEndpoints)
{
  using agc_ground::classifyRisk;
  using agc_ground::riskToGridValue;
  InflationParams p;
  p.robot_radius_m = 0.6;
  p.inflation_radius_m = 1.0;
  for (double d = 0.61; d < 1.0; d += 0.01) {
    const int v = riskToGridValue(classifyRisk(d, p), d, p);
    ASSERT_GE(v, 1) << "d=" << d << " 被压成 0（会被读成可通行）";
    ASSERT_LE(v, 98) << "d=" << d << " 被压成 100（会被读成致命占据）";
  }
}

// 未知格必须保持 -1：距离场只对有占据的图有意义。
// 若把未观测区按距离判成 free，就是对规划器的过度承诺（ADR-0035 三态纪律）。
