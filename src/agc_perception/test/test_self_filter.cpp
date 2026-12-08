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
  cells[0] = -1;
  cells[1] = -1;
  cells[2] = -1;
  const auto candidates = markObservedSelfOcclusion(
    cells, geometry, {0, 1, 2, 4, 100}, 0.5, 0.0, 0.0, 0.5037, 0.28545);
  // 粗格 0 和粗格 1（车心格）内含未观测车体细格，均进入候选且保持 -1；
  // 粗格 0 车体外的子格 4 保持自由 0。
  ASSERT_EQ(candidates.size(), 2U);
  EXPECT_EQ(candidates.at(0), 3U);
  EXPECT_EQ(cells[0], -1);
  EXPECT_EQ(cells[1], -1);
  EXPECT_EQ(cells[4], 0);
}

TEST(SelfFilter, ObservedFreeUnderBodyStaysFree)
{
  // 已观测自由（0）的细格在车体驶入后保持自由，不得被自车掩码改回 -1（ADR-0063）。
  const MultiResGeometry geometry{0.25, 4, 4, 0.0, 0.0, 2};
  std::vector<int8_t> cells(16, 0);
  const auto candidates = markObservedSelfOcclusion(
    cells, geometry, {0, 1, 2}, 0.5, 0.0, 0.0, kHLCar, kHWCar, false, 0.3536);
  EXPECT_TRUE(candidates.empty());
  for (const int8_t v : cells) {EXPECT_EQ(v, 0);}
}

TEST(SelfFilter, BodyPresenceMarksWithoutObservation)
{
  // 没有相机自车观测时，车体覆盖的未观测细格仍可标记（车在那 = 该格自由）。
  const MultiResGeometry geometry{0.25, 4, 4, 0.0, 0.0, 2};
  std::vector<int8_t> cells(16, 0);
  cells[0] = -1;
  cells[1] = -1;
  cells[2] = -1;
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

  // 周边全未知：**车心格**仍可标记（车就在那格上），其余格不许。
  // 修订点：早先连车心格一起拒，于是车心旁永远留一格 -1，起步门每拍等证据
  // 直到窗满（实测 94 次 start_evidence_missing，任务超时）。
  std::vector<int8_t> unknown_all(16, -1);
  const auto center_only = markObservedSelfOcclusion(
    unknown_all, geometry, {}, 0.5, 0.0, 0.0, kHLCar, kHWCar, false);
  ASSERT_EQ(center_only.size(), 1U) << "只有车心格可标，其余格全未知仍拒";
  // 车心 (0.5,0.0) 落在细格 (2,0) → 粗格索引 1（coarse_width=2，factor=2）。
  EXPECT_EQ(center_only.begin()->first, 1U) << "车心格是粗格 1";

  // 周边有真实占据：同样不许标记。
  std::vector<int8_t> occupied_all(16, 100);
  EXPECT_TRUE(markObservedSelfOcclusion(
    occupied_all, geometry, {}, 0.5, 0.0, 0.0, kHLCar, kHWCar, false).empty());
}

TEST(SelfFilter, PartialCameraObservationDoesNotWithdrawBodyEvidence)
{
  const MultiResGeometry geometry{0.25, 4, 4, 0.0, 0.0, 2};
  std::vector<int8_t> cells(16, 0);
  cells[3] = -1;
  const auto candidates = markObservedSelfOcclusion(
    cells, geometry, {0}, 0.4, 0.2, 0.0, 0.5037, 0.28545, false, 0.3536);
  EXPECT_EQ(candidates.count(1U), 1U);

  cells[3] = 100;
  const auto blocked = markObservedSelfOcclusion(
    cells, geometry, {0}, 0.4, 0.2, 0.0, 0.5037, 0.28545, false, 0.3536);
  EXPECT_EQ(blocked.count(1U), 0U);
  EXPECT_EQ(cells[3], 100);
}

TEST(SelfFilter, MixedCoarseCellKeepsUnknownOrObstacle)
{
  const MultiResGeometry geometry{0.25, 4, 4, 0.0, 0.0, 2};
  // 每段用**独立**数组：`markObservedSelfOcclusion` 会就地改写 `cells`（把车体覆盖的
  // 细格写成 -1），复用同一份会让后一段看到前一段的副作用。
  //
  // 车心 (0.5,0.0) → 细格 (2,0) → 粗格 1（factor=2、coarse_width=2）；
  // 粗格 0 的细格是 0/1/4/5，粗格 1 的细格是 2/3/6/7。

  // ① 邻格（粗格 0）有真实占据 → 该格被拒；车心格（粗格 1）含未观测细格且不含占据，照常可标。
  {
    std::vector<int8_t> cells(16, 0);
    cells[1] = 100;
    cells[2] = -1;
    const auto c = markObservedSelfOcclusion(cells, geometry, {0, 1, 2}, 0.5, 0.0, 0.0, kHL, kHW);
    EXPECT_EQ(c.count(0U), 0U) << "含真实占据的粗格不得标";
    EXPECT_EQ(c.count(1U), 1U) << "车心格不含占据，应可标";
    EXPECT_EQ(cells[1], 100) << "真实占据绝不被改写";
  }

  // ② 车心格里也有真实占据 → 同样不得标（压到障碍就是真碰撞，不能靠"车心在这格"抹掉）。
  {
    std::vector<int8_t> cells(16, 0);
    cells[2] = 100;
    EXPECT_EQ(markObservedSelfOcclusion(
      cells, geometry, {2}, 0.5, 0.0, 0.0, kHL, kHW).count(1U), 0U)
      << "车心格内的真实占据必须否决";
  }

  // ③ 邻格（粗格 0）车体外有未知 → 仍拒（原口径不变）。
  {
    std::vector<int8_t> cells(16, 0);
    cells[4] = -1;
    const auto c = markObservedSelfOcclusion(cells, geometry, {0}, 0.5, 0.0, 0.0, kHL, kHW);
    EXPECT_EQ(c.count(0U), 0U) << "非车心格的未知照旧否决";
  }

  // ④ 同一未知落在**车心格**（粗格 1）→ 放行（ADR-0063 修订）。
  {
    std::vector<int8_t> cells(16, 0);
    cells[2] = -1;
    const auto c = markObservedSelfOcclusion(cells, geometry, {2}, 0.5, 0.0, 0.0, kHL, kHW);
    EXPECT_EQ(c.count(1U), 1U) << "车心格内的未知不该否决自车标记";
    EXPECT_EQ(cells[2], -1) << "车体外的未知细格保留原值，只做豁免不改写";
  }
}

// 误差带（ADR-0063 决策 2）：车体外 `margin` 内的未知格归属自车，已知障碍照样否决。
// 病灶：0.5 m 粗格 + 0.25 m 细格下，车体边缘那格「车占一部分、环境未知一部分」，
// 不豁免就永远清不掉，起步门每拍 `start_collision`（实测 20261125-custom-0-172227-5781）。
TEST(SelfFilter, MarginBandClaimsUnknownButNotObstacles)
{
  const MultiResGeometry geometry{0.25, 4, 4, 0.0, 0.0, 2};

  // ① margin=0：车体外未知否决（旧口径不变）。
  {
    std::vector<int8_t> cells(16, 0);
    cells[3] = -1;   // 粗格 1 的子格 (3,0)，车体半长 0.5037 之外
    const auto c = markObservedSelfOcclusion(cells, geometry, {}, 0.4, 0.2, 0.0, 0.5037, 0.28545,
        false, 0.0);
    EXPECT_EQ(c.count(1U), 0U) << "无误差带时车体外未知仍否决";
  }

  // ② margin=0.3536：同一格进入误差带，未知被归属自车。
  {
    std::vector<int8_t> cells(16, 0);
    cells[3] = -1;
    const auto c = markObservedSelfOcclusion(cells, geometry, {}, 0.4, 0.2, 0.0, 0.5037, 0.28545,
        false, 0.3536);
    EXPECT_EQ(c.count(1U), 1U) << "误差带内未知应归属自车";
    EXPECT_EQ(cells[3], -1);
  }

  // ③ 误差带内的**已知障碍**照样否决整格（安全方向不放宽）。
  {
    std::vector<int8_t> cells(16, 0);
    cells[3] = 100;
    const auto c = markObservedSelfOcclusion(cells, geometry, {}, 0.4, 0.2, 0.0, 0.5037, 0.28545,
        false, 0.3536);
    EXPECT_EQ(c.count(1U), 0U) << "带内已知障碍必须否决";
    EXPECT_EQ(cells[3], 100) << "真实占据绝不被改写";
  }

  // ④ 带外（差一格以上）未知仍否决：误差带不是整车体外的全向豁免。
  {
    std::vector<int8_t> cells(16, 0);
    cells[15] = -1;  // 粗格 3 的子格 (3,3)：距车心 (0.4,0.2) 约 0.6×0.6 → 带外
    const auto c = markObservedSelfOcclusion(cells, geometry, {}, 0.4, 0.2, 0.0, 0.5037, 0.28545,
        false, 0.3536);
    EXPECT_EQ(c.count(3U), 0U) << "误差带外未知仍否决";
  }
}

TEST(SelfFilter, ExpiredUnknownDoesNotBlockButPositiveEvidenceDoes)
{
  const MultiResGeometry geometry{0.25, 4, 4, 0.0, 0.0, 2};
  // 衰减至 unknown_floor_p（≤ p_init=30）无正证据，不应永久否决车心/误差带（ADR-0063）。
  {
    std::vector<int8_t> cells(16, 0);
    cells[3] = 20;
    const auto c = markObservedSelfOcclusion(cells, geometry, {}, 0.4, 0.2, 0.0, 0.5037, 0.28545,
        false, 0.3536, 30);
    EXPECT_EQ(c.count(1U), 1U);
    EXPECT_EQ(cells[3], -1);
  }
  // 新鲜未确认正证据（> 30）仍严格否决，不得抹掉。
  {
    std::vector<int8_t> cells(16, 0);
    cells[3] = 50;
    const auto c = markObservedSelfOcclusion(cells, geometry, {}, 0.4, 0.2, 0.0, 0.5037, 0.28545,
        false, 0.3536, 30);
    EXPECT_EQ(c.count(1U), 0U);
    EXPECT_EQ(cells[3], 50);
  }
  // 带外的衰减未知（非自由）照旧否决整格。
  {
    std::vector<int8_t> cells(16, 0);
    cells[15] = 20;
    const auto c = markObservedSelfOcclusion(cells, geometry, {}, 0.4, 0.2, 0.0, 0.5037, 0.28545,
        false, 0.3536, 30);
    EXPECT_EQ(c.count(3U), 0U);
    EXPECT_EQ(cells[15], 20);
  }
}

// 复现 743021-cam_only 车尾伸入相邻粗格 20 cm、斜角 2.89 rad 时，
// 此前 `inside_band` 重复叠加 `+ projected_half`（0.152 m）把 0.3536 误差带压缩到 0.20 m，
// 导致相邻粗格仅差 1.5 cm 被否决而永久卡死安全层。
TEST(SelfFilter, TiltedMarginBandClaimsStraddledRearCoarseCellWithoutDoubleCountingCorner)
{
  const MultiResGeometry geometry{0.25, 4, 4, 20.0, -13.5, 2};
  const double cx = 20.141749;
  const double cy = -13.335785;
  const double yaw = 2.890490;
  // 粗格 (1,0) 即 x∈[20.5,21.0), y∈[-13.5,-13.0) 全未知（障碍阴影），其余自由。
  {
    std::vector<int8_t> cells(16, 0);
    for (int fy = 0; fy < 2; ++fy) {
      for (int fx = 2; fx < 4; ++fx) {cells[static_cast<size_t>(fy * 4 + fx)] = -1;}
    }
    const auto c = markObservedSelfOcclusion(
      cells, geometry, {}, cx, cy, yaw, 0.5037, 0.28545, false, 0.3536, 30);
    EXPECT_EQ(c.count(1U), 1U) << "物理车尾跨入的粗格在 margin=0.3536 下应被归属自车";
  }
  // margin=0 仍严格否决；任一子格存在已知障碍仍严格否决。
  {
    std::vector<int8_t> cells(16, 0);
    for (int fy = 0; fy < 2; ++fy) {
      for (int fx = 2; fx < 4; ++fx) {cells[static_cast<size_t>(fy * 4 + fx)] = -1;}
    }
    EXPECT_EQ(markObservedSelfOcclusion(
      cells, geometry, {}, cx, cy, yaw, 0.5037, 0.28545, false, 0.0, 30).count(1U), 0U);
    cells[3] = 100;
    EXPECT_EQ(markObservedSelfOcclusion(
      cells, geometry, {}, cx, cy, yaw, 0.5037, 0.28545, false, 0.3536, 30).count(1U), 0U);
  }
}

}  // namespace
}  // namespace agc_perception
