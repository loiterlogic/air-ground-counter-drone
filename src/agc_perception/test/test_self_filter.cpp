// 自车遮挡判据（ADR-0063）：车体矩形、来源和细粗格边界。
// 纯逻辑，不启 ROS、不启仿真。

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <vector>

#include "agc_perception/footprint_geometry.hpp"

namespace agc_perception
{
namespace
{

// 车体半长 / 半宽（含外扩）取生产值：0.5037+0.35 / 0.28545+0.35。
constexpr double kHL = 0.8537;
constexpr double kHW = 0.63545;
// 车体实际半长/半宽（ADR-0063）：粗格不完全被车体覆盖时不得标记。
constexpr double kHLCar = 0.5037;
constexpr double kHWCar = 0.28545;

TEST(SelfFilter, CarCenterIsInside)
{
  EXPECT_TRUE(insideSelfFootprint(0.0, 0.0, 0.0, 0.0, 0.0, kHL, kHW));
}

TEST(SelfFilter, PointBeyondHalfWidthIsOutside)
{
  // 横向超出半宽 → 不在车体内（这是"用矩形而不是圆"的关键：圆会把它算进去）。
  EXPECT_FALSE(insideSelfFootprint(0.0, 0.70, 0.0, 0.0, 0.0, kHL, kHW));
  EXPECT_TRUE(insideSelfFootprint(0.0, 0.60, 0.0, 0.0, 0.0, kHL, kHW));
}

TEST(SelfFilter, PointBeyondHalfLengthIsOutside)
{
  EXPECT_FALSE(insideSelfFootprint(0.90, 0.0, 0.0, 0.0, 0.0, kHL, kHW));
  EXPECT_TRUE(insideSelfFootprint(0.80, 0.0, 0.0, 0.0, 0.0, kHL, kHW));
}

TEST(SelfFilter, LongitudinalAndLateralAreIndependent)
{
  // 纵向、横向各自判：横向 0.62 合格时，纵向 0.80 在内、0.86 在外。
  // 这条守住"不能用外接圆替代矩形"——圆在 0.86 处仍在内（半径 1.06），会把
  // 车头前方 0.5 m 的真实障碍一起挖掉。
  EXPECT_TRUE(insideSelfFootprint(0.80, 0.62, 0.0, 0.0, 0.0, kHL, kHW));
  EXPECT_FALSE(insideSelfFootprint(0.86, 0.62, 0.0, 0.0, 0.0, kHL, kHW));
}

TEST(SelfFilter, YawRotatesTheRectangle)
{
  // 车朝 +y（yaw=π/2）时，长轴在 y 方向：点 (0.80, 0) 由"在内"变"在外"，
  // 点 (0, 0.80) 由"在外"变"在内"。
  const double half_pi = M_PI / 2.0;
  EXPECT_TRUE(insideSelfFootprint(0.80, 0.0, 0.0, 0.0, 0.0, kHL, kHW));
  EXPECT_FALSE(insideSelfFootprint(0.80, 0.0, 0.0, 0.0, half_pi, kHL, kHW));
  EXPECT_FALSE(insideSelfFootprint(0.0, 0.80, 0.0, 0.0, 0.0, kHL, kHW));
  EXPECT_TRUE(insideSelfFootprint(0.0, 0.80, 0.0, 0.0, half_pi, kHL, kHW));
}

TEST(SelfFilter, TranslationFollowsCar)
{
  // 车移到 (5, -3)：原点附近的点不再属于车体。
  EXPECT_TRUE(insideSelfFootprint(5.0, -3.0, 5.0, -3.0, 0.0, kHL, kHW));
  EXPECT_FALSE(insideSelfFootprint(0.0, 0.0, 5.0, -3.0, 0.0, kHL, kHW));
}

TEST(SelfFilter, BoundaryIsInclusive)
{
  // 恰好压在半长 / 半宽上算在内（浮点等值允许极小容差）。
  EXPECT_TRUE(insideSelfFootprint(kHL, 0.0, 0.0, 0.0, 0.0, kHL, kHW));
  EXPECT_TRUE(insideSelfFootprint(0.0, kHW, 0.0, 0.0, 0.0, kHL, kHW));
}

TEST(SelfFilter, ZeroExtentOnlyMatchesExactCenter)
{
  // 半长/半宽为 0（显式关闭外扩）时只命中车心那一点。
  EXPECT_TRUE(insideSelfFootprint(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0));
  EXPECT_FALSE(insideSelfFootprint(1e-3, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0));
}

TEST(SelfFilter, MarksOnlyObservedFineCellsWhollyInsideBody)
{
  const MultiResGeometry geometry{0.25, 4, 4, 0.0, 0.0, 2};
  std::vector<int8_t> cells(16, 0);
  const auto candidates = markObservedSelfOcclusion(
    cells, geometry, {0, 4, 100}, 0.5, 0.0, 0.0, 0.5037, 0.28545);
  ASSERT_EQ(candidates.size(), 1U);
  EXPECT_EQ(candidates.at(0), 3U);
  EXPECT_EQ(cells[0], -1);
  EXPECT_EQ(cells[1], -1);
  EXPECT_EQ(cells[4], 0);
}

TEST(SelfFilter, BodyPresenceMarksWithoutObservation)
{
  // 没有相机自车观测时，车体覆盖的细格仍可标记（车在那 = 该格自由）。
  const MultiResGeometry geometry{0.25, 4, 4, 0.0, 0.0, 2};
  std::vector<int8_t> cells(16, 0);
  const auto candidates = markObservedSelfOcclusion(
    cells, geometry, {}, 0.5, 0.0, 0.0, kHLCar, kHWCar, false);
  ASSERT_FALSE(candidates.empty());
  bool marked = false;
  for (int y = 0; y < 4; ++y) {
    for (int x = 0; x < 4; ++x) {
      const size_t idx = static_cast<size_t>(y) * 4 + x;
      if (cells[idx] != -1) {continue;}
      marked = true;
      // 只允许标记车体矩形内的细格。
      EXPECT_TRUE(insideSelfFootprint(
        (0.5 + x) * 0.25, (0.5 + y) * 0.25, 0.5, 0.0, 0.0, kHLCar, kHWCar));
    }
  }
  EXPECT_TRUE(marked);

  // 周边全未知：车体外子格无自由观测 → 不许标记（保守方向不变）。
  std::vector<int8_t> unknown_all(16, -1);
  EXPECT_TRUE(markObservedSelfOcclusion(
    unknown_all, geometry, {}, 0.5, 0.0, 0.0, kHLCar, kHWCar, false).empty());

  // 周边有真实占据：同样不许标记。
  std::vector<int8_t> occupied_all(16, 100);
  EXPECT_TRUE(markObservedSelfOcclusion(
    occupied_all, geometry, {}, 0.5, 0.0, 0.0, kHLCar, kHWCar, false).empty());
}

TEST(SelfFilter, MixedCoarseCellKeepsUnknownOrObstacle)
{
  const MultiResGeometry geometry{0.25, 4, 4, 0.0, 0.0, 2};
  std::vector<int8_t> cells(16, 0);
  cells[1] = 100;
  auto candidates = markObservedSelfOcclusion(
    cells, geometry, {0, 1}, 0.5, 0.0, 0.0, kHL, kHW);
  EXPECT_TRUE(candidates.empty());
  EXPECT_EQ(cells[1], 100);
  cells[1] = 0;
  cells[4] = -1;
  candidates = markObservedSelfOcclusion(cells, geometry, {0}, 0.5, 0.0, 0.0, kHL, kHW);
  EXPECT_TRUE(candidates.empty());
}

}  // namespace
}  // namespace agc_perception
