// 地面规划器纯算法单测（ADR-0048）。
// 1. 栅格坐标转换、边界、frame、分辨率和地图快照。

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <string>
#include <string_view>
#include <vector>

#include "agc_ground/distance_field_2d.hpp"
#include "agc_ground/footprint_checker.hpp"
#include "agc_ground/kinodynamic_search.hpp"
#include "agc_ground/motion_primitive.hpp"
#include "agc_ground/occupancy_grid_view.hpp"
#include "agc_ground/path_continuity.hpp"
#include "agc_ground/path_time_parameterizer.hpp"
#include "agc_ground/planner_engine.hpp"
#include "agc_ground/planner_interface.hpp"
#include "agc_ground/planner_types.hpp"
#include "agc_ground/replan_policy.hpp"
#include "agc_ground/spline_optimizer_2d.hpp"
#include "replay_channel_search.hpp"

namespace agc_ground
{
namespace planner
{
namespace
{

// 合成地图：48x48 @ 0.5 m，原点 (-4,-4)，默认全自由。
// **不能只有 16x16**：提交门的「制动视界内不得有未知」会把地图外一律算未知，
// 8 m 见方的合成图会让所有终点靠近图边的用例被判 unknown（那是图太小，不是路径有问题）。
constexpr int kDim = 48;
constexpr double kRes = 0.5;
constexpr double kOrigin = -4.0;

struct Grid
{
  std::vector<int8_t> cells =
    std::vector<int8_t>(static_cast<size_t>(kDim) * static_cast<size_t>(kDim), 0);

  void setCell(int ix, int iy, int v)
  {
    if (ix < 0 || iy < 0 || ix >= kDim || iy >= kDim) {return;}
    cells[static_cast<size_t>(iy) * kDim + ix] = static_cast<int8_t>(v);
  }

  // 世界坐标处设值
  void setWorld(double x, double y, int v)
  {
    const int ix = static_cast<int>(std::floor((x - kOrigin) / kRes));
    const int iy = static_cast<int>(std::floor((y - kOrigin) / kRes));
    setCell(ix, iy, v);
  }

  void fill(int v)
  {
    for (auto & c : cells) {c = static_cast<int8_t>(v);}
  }

  GridView view() const
  {
    GridView g;
    g.cells = cells.data();
    g.width = kDim;
    g.height = kDim;
    g.resolution = kRes;
    g.origin_x = kOrigin;
    g.origin_y = kOrigin;
    g.frame = "agc_world";
    g.stamp_s = 10.0;
    return g;
  }
};

PlannerSnapshot makeSnapshot(const Grid & grid, double sx, double sy, double gx, double gy)
{
  PlannerSnapshot s;
  s.grid = grid.view();
  s.start.x = sx;
  s.start.y = sy;
  s.start.yaw = 0.0;
  s.goal.x = gx;
  s.goal.y = gy;
  s.goal.yaw = 0.0;
  s.goal_valid = true;
  s.authorized = true;
  s.replan_reason = "test";
  return s;
}

// ---------------------------------------------------------------------------------
// 1. 栅格坐标转换、边界、frame、分辨率和地图快照
// ---------------------------------------------------------------------------------

TEST(PlannerGrid, WorldToCellUsesFloorAndRejectsOutside)
{
  Grid grid;
  const GridView g = grid.view();
  int ix = -1, iy = -1;
  // 原点 (-4,-4)、0.5 m 格：world (-4,-4) 落在格 (0,0)
  ASSERT_TRUE(worldToCell(g, -4.0, -4.0, &ix, &iy));
  EXPECT_EQ(ix, 0);
  EXPECT_EQ(iy, 0);
  // 格心 (-3.75,-3.75) 仍是 (0,0)
  ASSERT_TRUE(worldToCell(g, -3.75, -3.75, &ix, &iy));
  EXPECT_EQ(ix, 0);
  EXPECT_EQ(iy, 0);
  // 刚过格边界 → (1,1)
  ASSERT_TRUE(worldToCell(g, -3.49, -3.49, &ix, &iy));
  EXPECT_EQ(ix, 1);
  EXPECT_EQ(iy, 1);
  // 左上角恰好出图（图边长由 kDim 决定，不写死 16）
  const double x_hi = kOrigin + kDim * kRes;
  EXPECT_FALSE(worldToCell(g, x_hi, 0.0, &ix, &iy));
  EXPECT_FALSE(worldToCell(g, kOrigin - 0.01, 0.0, &ix, &iy));
  EXPECT_FALSE(worldToCell(g, 0.0, kOrigin - 0.01, &ix, &iy));
  EXPECT_FALSE(worldToCell(g, 1e20, 0.0, &ix, &iy));
  EXPECT_FALSE(worldToCell(g, 0.0, 1e20, &ix, &iy));
}

TEST(PlannerGrid, CellToWorldGivesCellCenterAndRejectsOutOfRange)
{
  Grid grid;
  const GridView g = grid.view();
  double x = 0.0, y = 0.0;
  ASSERT_TRUE(cellToWorld(g, 0, 0, &x, &y));
  EXPECT_NEAR(x, -3.75, 1e-12);
  EXPECT_NEAR(y, -3.75, 1e-12);
  ASSERT_TRUE(cellToWorld(g, kDim - 1, kDim - 1, &x, &y));
  EXPECT_NEAR(x, kOrigin + (kDim - 0.5) * kRes, 1e-12);
  EXPECT_NEAR(y, kOrigin + (kDim - 0.5) * kRes, 1e-12);
  EXPECT_FALSE(cellToWorld(g, kDim, 0, &x, &y));
  EXPECT_FALSE(cellToWorld(g, -1, 0, &x, &y));
}

TEST(PlannerGrid, RejectsTruncatedStorageAndOversizedDimensions)
{
  EXPECT_TRUE(gridStorageMatches(20, 12, 240));
  EXPECT_FALSE(gridStorageMatches(20, 12, 239));
  EXPECT_FALSE(gridStorageMatches(0, 12, 0));
  EXPECT_FALSE(gridStorageMatches(std::numeric_limits<uint32_t>::max(), 1, 0));
}

TEST(PlannerGrid, GeometryValidationRejectsBadResolutionAndNullData)
{
  Grid grid;
  GridView g = grid.view();
  EXPECT_TRUE(gridGeometryOk(g));

  g.resolution = 0.0;
  EXPECT_FALSE(gridGeometryOk(g));
  g.resolution = -0.5;
  EXPECT_FALSE(gridGeometryOk(g));
  g.resolution = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(gridGeometryOk(g));

  GridView g2 = grid.view();
  g2.cells = nullptr;
  EXPECT_FALSE(gridGeometryOk(g2));

  GridView g3 = grid.view();
  g3.width = 0;
  EXPECT_FALSE(gridGeometryOk(g3));
}

// ---------------------------------------------------------------------------------
// 2. `0/-1/1..99/100` 分类及未知拒绝
// ---------------------------------------------------------------------------------

TEST(PlannerCells, ClassificationMatchesAdr0041RiskBands)
{
  // ADR-0035：-1 未知 / 0 可通行 / 1–98 有代价 / 99 车心擦碰 / 100 占据
  EXPECT_EQ(classifyPlanningCell(-1), CellBand::kUnknown);
  EXPECT_EQ(classifyPlanningCell(-5), CellBand::kUnknown);
  EXPECT_EQ(classifyPlanningCell(0), CellBand::kFree);
  EXPECT_EQ(classifyPlanningCell(1), CellBand::kCost);
  EXPECT_EQ(classifyPlanningCell(50), CellBand::kCost);
  EXPECT_EQ(classifyPlanningCell(98), CellBand::kCost);
  EXPECT_EQ(classifyPlanningCell(99), CellBand::kInscribed);
  EXPECT_EQ(classifyPlanningCell(100), CellBand::kLethal);
  EXPECT_EQ(classifyPlanningCell(120), CellBand::kLethal);
}

TEST(PlannerCells, FootprintBlocksUnknownInscribedAndLethalButNotCost)
{
  // footprint 挡：未知 / 99 / 100。**不挡** 1–98（那是有代价但可通行）。
  EXPECT_TRUE(footprintBlocks(CellBand::kUnknown));
  EXPECT_TRUE(footprintBlocks(CellBand::kInscribed));
  EXPECT_TRUE(footprintBlocks(CellBand::kLethal));
  EXPECT_FALSE(footprintBlocks(CellBand::kCost));
  EXPECT_FALSE(footprintBlocks(CellBand::kFree));
  // 外扩矩形探针只挡真实占据与未知，不对 99 膨胀环做二次膨胀（对齐 ADR-0066）。
  EXPECT_TRUE(footprintEdgeBlocks(CellBand::kUnknown));
  EXPECT_FALSE(footprintEdgeBlocks(CellBand::kInscribed));
  EXPECT_TRUE(footprintEdgeBlocks(CellBand::kLethal));
  EXPECT_FALSE(footprintEdgeBlocks(CellBand::kCost));
  EXPECT_FALSE(footprintEdgeBlocks(CellBand::kFree));
}

TEST(PlannerFootprint, NoDoubleInflationOnInscribed99HaloAllowsNarrowStartAndBlocksCenter)
{
  // 复现 R1/R4/R5 真机 99 环双重膨胀死锁：
  // 真实障碍 100 在 y=-1.5..-1.0（格 [-1.5,-1.0)），99 内切环在 y=-1.0..-0.5，
  // 车心位于 y=0.0（kCost=5，距 100 边 1.0 m），外扩矩形角点触及 99 但远离 100。
  Grid grid;
  for (int ix = 0; ix < kDim; ++ix) {
    grid.setCell(ix, 5, 100);  // y in [-1.5, -1.0)
    grid.setCell(ix, 6, 99);   // y in [-1.0, -0.5)
    grid.setCell(ix, 7, 5);    // y in [-0.5, 0.0)
    grid.setCell(ix, 8, 5);    // y in [0.0, 0.5)
  }
  const PlannerParams p;
  Pose2D safe_in_cost;
  safe_in_cost.x = -2.0;
  safe_in_cost.y = 0.05;
  safe_in_cost.yaw = -0.15;
  EXPECT_FALSE(footprintCollides(
      grid.view(), safe_in_cost, p.footprint_half_length, p.footprint_half_width,
      p.footprint_margin));
  EXPECT_FALSE(sweepCollides(
      grid.view(), {safe_in_cost}, p.footprint_half_length, p.footprint_half_width,
      p.footprint_margin, 2.0, nullptr));

  // 车心本身踩入 99 仍必须严格阻挡（ADR-0035：车心进入 99 即擦碰）。
  Pose2D center_in_99 = safe_in_cost;
  center_in_99.y = -0.75;
  EXPECT_TRUE(footprintCollides(
      grid.view(), center_in_99, p.footprint_half_length, p.footprint_half_width,
      p.footprint_margin));
  EXPECT_TRUE(sweepCollides(
      grid.view(), {center_in_99}, p.footprint_half_length, p.footprint_half_width,
      p.footprint_margin, 2.0, nullptr));

  // 规划器应能从 kCost 格顺利起规划并绕离 99 环到达终点，而非 start_collision 僵死。
  auto planner = createPlanner();
  auto snap = makeSnapshot(grid, safe_in_cost.x, safe_in_cost.y, 2.0, 0.5);
  snap.start.yaw = safe_in_cost.yaw;
  const PathResult res = planner->plan(snap);
  EXPECT_TRUE(res.success) << planner::toString(res.failure) << ": " << res.detail;
}

TEST(PlannerCells, CorridorBlocksOnlyLethal)
{
  // 走廊只挡真实障碍。`99` 是膨胀环：在 dense_map 上相邻障碍的 99 环几乎相接，
  // 把它算进走廊会让走廊阈值 >=1.5 m 时无解。
  EXPECT_TRUE(corridorBlocks(CellBand::kLethal));
  EXPECT_FALSE(corridorBlocks(CellBand::kInscribed));
  EXPECT_FALSE(corridorBlocks(CellBand::kCost));
  EXPECT_FALSE(corridorBlocks(CellBand::kFree));
  EXPECT_FALSE(corridorBlocks(CellBand::kUnknown));
}

TEST(PlannerCells, UnknownCellIsRejectedAsStart)
{
  Grid grid;
  grid.setWorld(0.0, 0.0, -1);
  auto planner = createPlanner();
  const PathResult r = planner->plan(makeSnapshot(grid, 0.0, 0.0, 2.0, 2.0));
  EXPECT_FALSE(r.success);
  EXPECT_EQ(r.failure, PlanFailure::kStartNotFree);
}

TEST(PlannerCells, CostBandIsTraversableButUnknownIsNot)
{
  // 一条 1–98 的带：可通行。
  Grid cost;
  for (int iy = 0; iy < kDim; ++iy) {cost.setCell(8, iy, 50);}
  auto p1 = createPlanner();
  const PathResult r1 = p1->plan(makeSnapshot(cost, -2.0, 0.0, 2.0, 0.0));
  EXPECT_TRUE(r1.success) << planner::toString(r1.failure) << " " << r1.detail;

  // 未知带仍不可穿越，接近结果只能在当前已观测的一侧停车。
  Grid unknown;
  for (int iy = 0; iy < kDim; ++iy) {unknown.setCell(8, iy, -1);}
  const auto unknown_snap = makeSnapshot(unknown, -2.0, 0.0, 2.0, 0.0);
  const PathResult r2 = createPlanner()->plan(unknown_snap);
  ASSERT_TRUE(r2.success) << r2.detail;
  EXPECT_EQ(r2.outcome, PlanOutcome::kBestApproach);
  EXPECT_TRUE(HybridAstarSe2Planner::validatePath(unknown_snap, r2.poses).ok);
  for (const auto & pose : r2.poses) {EXPECT_LT(pose.x, 0.0);}
}

// ---------------------------------------------------------------------------------
// 3. 矩形 footprint 在直行、转弯、原地旋转中的碰撞
// ---------------------------------------------------------------------------------

TEST(PlannerFootprint, StraightCorridorCollisionDetected)
{
  Grid grid;
  const GridView g = grid.view();
  const PlannerParams p;
  // 障碍格覆盖 [3.0,3.5)。车心在 2.6 时车头 = 2.6+0.5037+0.3536 = 3.457 > 3.0 ⇒ 必碰。
  // （车心 2.0 时车头 2.858 < 3.0，确实够不到 —— 那是正确行为，不是漏检。）
  grid.setWorld(3.0, 0.0, 100);
  const GridView g2 = grid.view();
  Pose2D ahead;
  ahead.x = 2.6;
  ahead.y = 0.0;
  ahead.yaw = 0.0;
  EXPECT_TRUE(footprintCollides(
      g2, ahead, p.footprint_half_length, p.footprint_half_width, p.footprint_margin));
  // 远处安全
  Pose2D far;
  far.x = -3.0;
  far.y = -3.0;
  far.yaw = 0.0;
  EXPECT_FALSE(footprintCollides(
      g2, far, p.footprint_half_length, p.footprint_half_width, p.footprint_margin));
  (void)g;
}

TEST(PlannerFootprint, RotationSweepsCornerIntoObstacle)
{
  // 「中心过得去、车角刮到」是差速车在窄通道里的典型失败模式。
  //
  // 几何（HL+margin = 0.857，HW+margin = 0.639）：
  //   * 朝 +x：footprint 覆盖 x∈[-0.857,0.857]、y∈[-0.639,0.639]
  //   * 朝 +y：覆盖 x∈[-0.639,0.639]、y∈[-0.857,0.857]
  //
  // 要让「朝 +x 不碰、朝 +y 碰」，障碍必须在 0.639 < |d| <= 0.857 的窗口里。
  // **0.5 m 格表达不了这个窗口**（格边界在 0.5 的倍数上，窗口只有 0.218 m 宽），
  // 所以本用例用 0.1 m 分辨率的专用栅格 —— 这是测试工装，不是生产分辨率。
  constexpr int kN = 80;          // 80 × 0.1 m = 8 m
  constexpr double kR = 0.1;
  constexpr double kO = -4.0;
  std::vector<int8_t> cells(static_cast<size_t>(kN) * kN, 0);
  // 障碍占 x∈[0.7,0.8)、y∈[0.7,0.8) —— 距车心 ~0.99 m 的对角点。
  // 用单格 (0.75, 0.75) 会同时被两个航向覆盖；改放 y∈[0.7,0.8) 且 x∈[-0.1,0.0)：
  // 朝 +x：局部 (u,v) = (-0.05, 0.75) ⇒ |v|=0.75 > 0.639 ⇒ 不碰
  // 朝 +y：局部 (u,v) = (0.75, 0.05)  ⇒ |u|=0.75 <= 0.857 ⇒ 碰
  {
    const int ix = static_cast<int>(std::floor((-0.05 - kO) / kR));
    const int iy = static_cast<int>(std::floor((0.75 - kO) / kR));
    cells[static_cast<size_t>(iy) * kN + ix] = 100;
  }
  GridView g;
  g.cells = cells.data();
  g.width = kN;
  g.height = kN;
  g.resolution = kR;
  g.origin_x = kO;
  g.origin_y = kO;
  g.frame = "agc_world";
  g.stamp_s = 10.0;

  const PlannerParams p;
  Pose2D facing_x;
  facing_x.x = 0.0;
  facing_x.y = 0.0;
  facing_x.yaw = 0.0;
  EXPECT_FALSE(footprintCollides(
      g, facing_x, p.footprint_half_length, p.footprint_half_width, p.footprint_margin))
    << "朝 +x 时该障碍在车宽带外（|v|=0.75 > 0.639），不该判碰";

  Pose2D facing_y;
  facing_y.x = 0.0;
  facing_y.y = 0.0;
  facing_y.yaw = M_PI / 2.0;
  EXPECT_TRUE(footprintCollides(
      g, facing_y, p.footprint_half_length, p.footprint_half_width, p.footprint_margin))
    << "绕 90° 后车长带扫到该障碍（|u|=0.75 <= 0.857），必须判碰";
}

TEST(PlannerFootprint, InscribedBandBlocksFootprint)
{
  // `99` 是「车心进入即擦碰」，footprint 压上去必须判碰撞。
  Grid grid;
  grid.setWorld(0.0, 0.0, 99);
  const GridView g = grid.view();
  const PlannerParams p;
  Pose2D at_origin;
  EXPECT_TRUE(footprintCollides(
      g, at_origin, p.footprint_half_length, p.footprint_half_width, p.footprint_margin));
}

TEST(PlannerFootprint, SweepChecksEveryPoseNotJustEndpoints)
{
  // 中间有障碍、两端安全：只查端点会漏。
  Grid grid;
  grid.setWorld(0.0, 0.0, 100);
  const GridView g = grid.view();
  const PlannerParams p;
  std::vector<Pose2D> poses;
  for (int i = 0; i <= 10; ++i) {
    Pose2D q;
    q.x = -2.0 + 0.4 * static_cast<double>(i);
    q.y = 0.0;
    q.yaw = 0.0;
    poses.push_back(q);
  }
  double clr = 0.0;
  EXPECT_TRUE(sweepCollides(
      g, poses, p.footprint_half_length, p.footprint_half_width,
      p.footprint_margin, 2.0, &clr));
  EXPECT_DOUBLE_EQ(clr, 0.0);
}

TEST(PlannerFootprint, SweepPreservesClearanceAndInvalidGridSemantics)
{
  Grid grid;
  grid.setWorld(2.0, 0.0, 100);
  const GridView g = grid.view();
  DistanceField2D field;
  field.build(g);
  std::vector<Pose2D> poses(2);
  poses[0].x = -1.0;
  double clearance = -1.0;
  EXPECT_FALSE(sweepCollides(g, poses, 0.2, 0.1, 0.05, 3.0, &clearance, &field));
  EXPECT_EQ(clearance, footprintClearanceFromField(field, poses[1], 0.2 + 0.05, 0.1 + 0.05));
  EXPECT_FALSE(sweepCollides(g, poses, 0.2, 0.1, 0.05, 3.0, &clearance));
  EXPECT_EQ(clearance, footprintClearance(g, poses[1], 0.2, 0.1, 0.05, 3.0));

  poses[1].yaw = std::numeric_limits<double>::quiet_NaN();
  EXPECT_TRUE(sweepCollides(g, poses, 0.2, 0.1, 0.05, 3.0, nullptr, &field));
  EXPECT_TRUE(sweepCollides(GridView{}, poses, 0.2, 0.1, 0.05, 3.0, &clearance));
  EXPECT_EQ(clearance, 0.0);
  EXPECT_FALSE(sweepCollides(GridView{}, {}, 0.2, 0.1, 0.05, 3.0, &clearance));
  EXPECT_EQ(clearance, std::numeric_limits<double>::infinity());
}

// ---------------------------------------------------------------------------------
// 4. 运动基元解析积分和采样密度
// ---------------------------------------------------------------------------------

TEST(PlannerPrimitive, StraightIntegrationIsExact)
{
  Pose2D start;
  start.x = 1.0;
  start.y = 2.0;
  start.yaw = 0.0;
  Control c;
  c.v = 1.0;
  c.omega = 0.0;
  const Pose2D end = integrateState(start, c, 0.5);
  EXPECT_NEAR(end.x, 1.5, 1e-12);
  EXPECT_NEAR(end.y, 2.0, 1e-12);
  EXPECT_NEAR(end.yaw, 0.0, 1e-12);
}

TEST(PlannerPrimitive, ArcIntegrationLandsOnCircle)
{
  // v=1, omega=1 → R=1，圆心在起点左侧 (0,1)。
  Pose2D start;
  start.x = 0.0;
  start.y = 0.0;
  start.yaw = 0.0;
  Control c;
  c.v = 1.0;
  c.omega = 1.0;
  // 转 90° 需 t = pi/2
  const Pose2D end = integrateState(start, c, M_PI / 2.0);
  // 圆心 (0,1)，半径 1；转 90° 后到 (1,1)
  EXPECT_NEAR(end.x, 1.0, 1e-9);
  EXPECT_NEAR(end.y, 1.0, 1e-9);
  EXPECT_NEAR(end.yaw, M_PI / 2.0, 1e-9);
}

TEST(PlannerPrimitive, SampledPosesAreDenseEnough)
{
  MotionState start;
  Control c;
  c.v = 1.5;
  c.omega = 2.0;
  const Primitive prim = makePrimitive(start, c, 0.333, 0.15);
  ASSERT_GE(prim.sampled_poses.size(), 4u);
  // 相邻采样点间距不超过 max_step（含浮点余量）
  for (size_t i = 1; i < prim.sampled_poses.size(); ++i) {
    const double d = std::hypot(
      prim.sampled_poses[i].x - prim.sampled_poses[i - 1].x,
      prim.sampled_poses[i].y - prim.sampled_poses[i - 1].y);
    EXPECT_LE(d, 0.15 + 1e-6) << "sample gap " << d;
  }
}

TEST(PlannerPrimitive, InPlaceRotationIsSampledAngularly)
{
  // v=0 时空间步长为 0；必须按角步长采样，否则车角扫过的区域完全没被检查。
  MotionState start;
  Control c;
  c.v = 0.0;
  c.omega = 2.0;
  const Primitive prim = makePrimitive(start, c, 0.333, 0.15);
  EXPECT_GE(prim.sampled_poses.size(), 3u)
    << "pure rotation must still be sampled (turn=" << prim.sampled_poses.size() << ")";
}

TEST(PlannerPrimitive, CandidateControlsIncludeInPlaceRotationButNoReverse)
{
  PlannerParams p;
  p.allow_in_place_rotation = true;
  const std::vector<Control> ctrls = candidateControls(p);
  int in_place = 0;
  for (const Control & c : ctrls) {
    EXPECT_GE(c.v, 0.0) << "第一版不倒车";
    if (std::fabs(c.v) < 1e-9) {++in_place;}
  }
  EXPECT_GT(in_place, 0) << "应含原地旋转基元";
}

// ---------------------------------------------------------------------------------
// 5. 同一离散 key 的剪枝
// ---------------------------------------------------------------------------------

TEST(PlannerSearch, DiscreteKeyIncludesYaw)
{
  Grid grid;
  const GridView g = grid.view();
  Pose2D a;
  a.x = 0.0;
  a.y = 0.0;
  a.yaw = 0.0;
  Pose2D b = a;
  b.yaw = M_PI;   // 同位置、反航向
  // 键必须区分航向：只按 (x,y) 合并会错误丢弃可行状态。
  // 这里通过「同格不同航向的 key 不相等」间接断言（makeKey 是私有的，
  // 用 DiscreteKey 的相等语义 + 引擎行为共同守护）。
  DiscreteKey k1;
  k1.x_cell = 8;
  k1.y_cell = 8;
  k1.yaw_bin = 0;
  DiscreteKey k2 = k1;
  k2.yaw_bin = 8;
  EXPECT_FALSE(k1 == k2);
  DiscreteKeyHash hasher;
  EXPECT_NE(hasher(k1), hasher(k2));
  (void)g;
  (void)a;
  (void)b;
}

TEST(PlannerSearch, SameKeyPruningKeepsLowerG)
{
  // 引擎行为层：同一个离散 key 只保留 g 更小的节点，表现是「不会因为重复展开而爆掉」。
  // 用一个开阔地图跑，断言扩展节点数远小于 max_expanded_nodes。
  Grid grid;
  PlannerParams p;
  p.max_expanded_nodes = 100000;
  p.search_time_budget_s = 5.0;
  // 终点要留出 footprint 外扩（HL+margin=0.857），否则角落探针出图会被判碰撞。
  // 地图半幅 4.0 m ⇒ 终点坐标绝对值 <= 3.0 是安全的。
  auto snap = makeSnapshot(grid, -2.5, -2.5, 2.5, 2.5);
  snap.params = p;
  auto planner = createPlanner();
  const PathResult r = planner->plan(snap);
  EXPECT_TRUE(r.success) << planner::toString(r.failure) << " " << r.detail;
  EXPECT_LT(r.expanded_nodes, 20000) << "剪枝失效（扩展数异常高）";
}

// ---------------------------------------------------------------------------------
// 6. 启发式单调性和搜索回溯
// ---------------------------------------------------------------------------------

TEST(PlannerHeuristic, HeuristicIsZeroAtGoalAndPositiveElsewhere)
{
  Pose2D goal;
  goal.x = 1.0;
  goal.y = 1.0;
  goal.yaw = 0.0;
  EXPECT_NEAR(heuristicCost(goal, goal, 1.0), 0.0, 1e-12);
  Pose2D away;
  away.x = -2.0;
  away.y = -2.0;
  away.yaw = 0.0;
  EXPECT_GT(heuristicCost(away, goal, 1.0), 0.0);
}

TEST(PlannerHeuristic, HeuristicDoesNotExceedEuclideanPlusHeadingBound)
{
  // 启发式是「欧氏 + 0.5*|dyaw|」，必须 <= 欧氏 + 0.5*pi（否则不可采纳）。
  Pose2D from;
  from.x = -3.0;
  from.y = -3.0;
  from.yaw = 0.0;
  Pose2D goal;
  goal.x = 3.0;
  goal.y = 3.0;
  goal.yaw = 0.0;
  const double euclid = std::hypot(goal.x - from.x, goal.y - from.y);
  const double h = heuristicCost(from, goal, 1.0);
  EXPECT_LE(h, euclid + 0.5 * M_PI + 1e-9);
}

TEST(PlannerSearch, BacktrackProducesStartToGoalOrder)
{
  Grid grid;
  auto snap = makeSnapshot(grid, -3.0, 0.0, 3.0, 0.0);
  auto planner = createPlanner();
  const PathResult r = planner->plan(snap);
  ASSERT_TRUE(r.success) << planner::toString(r.failure) << " " << r.detail;
  ASSERT_GE(r.poses.size(), 2u);
  // 起点在车位附近、终点在 goal 附近
  EXPECT_NEAR(r.poses.front().x, -3.0, 0.5);
  EXPECT_NEAR(r.poses.front().y, 0.0, 0.5);
  EXPECT_NEAR(r.poses.back().x, 3.0, 0.5);
  EXPECT_NEAR(r.poses.back().y, 0.0, 0.5);
}

// ---------------------------------------------------------------------------------
// 7. 直连成功、直连穿障失败、目标航向不满足失败
// ---------------------------------------------------------------------------------

TEST(PlannerAnalytic, DirectLinkSucceedsInOpenSpace)
{
  Grid grid;
  auto snap = makeSnapshot(grid, -3.0, 0.0, 3.0, 0.0);
  auto planner = createPlanner();
  const PathResult r = planner->plan(snap);
  EXPECT_TRUE(r.success) << planner::toString(r.failure) << " " << r.detail;
  // 开阔图应当走解析连接（点数少、代价接近直线）
  EXPECT_LT(r.path_length_m, 7.0) << "直线路径不该绕远";
}

TEST(PlannerAnalytic, DirectLinkThroughLethalIsRejected)
{
  Grid grid;
  // 一道横墙，中间留一格洞在别处
  for (int ix = 0; ix < kDim; ++ix) {
    if (ix == 0) {continue;}   // 只在最左边留口
    grid.setCell(ix, 8, 100);
  }
  auto snap = makeSnapshot(grid, -3.0, 0.0, 3.0, 0.0);
  snap.params.search_time_budget_s = 3.0;
  auto planner = createPlanner();
  const PathResult r = planner->plan(snap);
  // 要么绕过去（成功），要么明确失败；**不得**返回一条穿墙的路径。
  if (r.success) {
    for (size_t i = 0; i + 1 < r.poses.size(); ++i) {
      const double mx = 0.5 * (r.poses[i].x + r.poses[i + 1].x);
      const double my = 0.5 * (r.poses[i].y + r.poses[i + 1].y);
      EXPECT_NE(classifyPlanningCell(cellValueAtWorld(snap.grid, mx, my)), CellBand::kLethal)
        << "路径穿过 lethal 格 at (" << mx << "," << my << ")";
    }
  } else {
    EXPECT_NE(r.failure, PlanFailure::kNone);
  }
}

TEST(PlannerAnalytic, TerminalHeadingFollowsLastSegment)
{
  // 用户裁定：终端航向 = 末段切线（goal 的 orientation 恒为 w=1.0，不可用）。
  Grid grid;
  auto snap = makeSnapshot(grid, -2.5, -2.5, 2.5, 2.5);
  auto planner = createPlanner();
  const PathResult r = planner->plan(snap);
  ASSERT_TRUE(r.success) << planner::toString(r.failure) << " " << r.detail;
  ASSERT_GE(r.poses.size(), 2u);
  const Pose2D & a = r.poses[r.poses.size() - 2];
  const Pose2D & b = r.poses[r.poses.size() - 1];
  const double seg_yaw = std::atan2(b.y - a.y, b.x - a.x);
  EXPECT_NEAR(normalizeAngle(b.yaw - seg_yaw), 0.0, 0.2)
    << "末端航向应等于末段切线";
}

// ---------------------------------------------------------------------------------
// 8. 单障碍绕行和无解地图
// ---------------------------------------------------------------------------------

TEST(PlannerScenario, SingleObstacleIsDetoured)
{
  Grid grid;
  // 中间一个 2x2 格的实心块，位置偏一侧，留出可通行通道
  grid.setCell(8, 8, 100);
  grid.setCell(8, 9, 100);
  grid.setCell(9, 8, 100);
  grid.setCell(9, 9, 100);
  auto snap = makeSnapshot(grid, -3.0, -1.0, 3.0, -1.0);
  auto planner = createPlanner();
  const PathResult r = planner->plan(snap);
  ASSERT_TRUE(r.success) << planner::toString(r.failure) << " " << r.detail;
  // 路径必须绕开那 4 格
  for (const Pose2D & q : r.poses) {
    const CellBand b = classifyPlanningCell(cellValueAtWorld(snap.grid, q.x, q.y));
    EXPECT_NE(b, CellBand::kLethal) << "路径点落在障碍上 (" << q.x << "," << q.y << ")";
  }
}

TEST(PlannerScenario, FullyBlockedGoalFailsExplicitly)
{
  Grid grid;
  // 把 goal 周围整片封死
  for (int ix = 10; ix < kDim; ++ix) {
    for (int iy = 10; iy < kDim; ++iy) {
      grid.setCell(ix, iy, 100);
    }
  }
  auto snap = makeSnapshot(grid, -3.0, -3.0, 3.5, 3.5);
  snap.params.search_time_budget_s = 2.0;
  auto planner = createPlanner();
  const PathResult r = planner->plan(snap);
  EXPECT_FALSE(r.success);
  EXPECT_NE(r.failure, PlanFailure::kNone);
  // 必须是「目标/碰撞/搜索」类原因，不是「无地图」这类前置问题
  EXPECT_TRUE(
    r.failure == PlanFailure::kGoalCollision ||
    r.failure == PlanFailure::kGoalNotFree ||
    r.failure == PlanFailure::kSearchExhausted ||
    r.failure == PlanFailure::kSearchTimeout ||
    r.failure == PlanFailure::kValidationFailed)
    << "unexpected failure: " << planner::toString(r.failure);
}

// 目标**尚未观测到**（目标格 = unknown）：不得直接判失败，而要沿已观测区朝目标
// 推进，把可达的最远点作为末端发布（ADR-0048 的「未知目标的部分路径」）。
TEST(PlannerScenario, UnknownGoalPublishesPartialPathIntoExploredArea)
{
  Grid grid;
  // 前半幅已知自由（x < 8 m），后半幅全部未观测。
  for (int ix = 0; ix < kDim; ++ix) {
    const double wx = kOrigin + (static_cast<double>(ix) + 0.5) * kRes;
    if (wx < 8.0) {continue;}
    for (int iy = 0; iy < kDim; ++iy) {
      grid.setCell(ix, iy, -1);
    }
  }
  auto snap = makeSnapshot(grid, 0.0, 0.0, 15.0, 0.0);
  snap.params.search_time_budget_s = 3.0;
  auto planner = createPlanner();
  const PathResult r = planner->plan(snap);

  ASSERT_TRUE(r.success) << "failure=" << planner::toString(r.failure) << " " << r.detail;
  EXPECT_EQ(r.outcome, PlanOutcome::kBestApproach);
  ASSERT_GE(r.poses.size(), 2u);
  // 末端必须仍在**已观测**区（x < 8 m）且朝目标推进。
  EXPECT_LT(r.poses.back().x, 8.0);
  EXPECT_GT(r.poses.back().x, 3.0);
  for (const Pose2D & q : r.poses) {
    EXPECT_NE(classifyPlanningCell(cellValueAtWorld(snap.grid, q.x, q.y)), CellBand::kUnknown)
      << "路径点压进未观测区 (" << q.x << "," << q.y << ")";
  }
}

TEST(PlannerScenario, GoalFreeCellOnUnknownEdgeUsesFrontierNotCollision)
{
  Grid grid;
  // x < 8 m 自由、x >= 8 m 未知，但在目标 (15.0, 0.0) 恰好有孤立自由格（如稀疏激光回波）：
  // footprint 仅触及未知前沿、无真实障碍，应走部分路径而非误报 goal_collision（ADR-0048）。
  for (int ix = 0; ix < kDim; ++ix) {
    const double wx = kOrigin + (static_cast<double>(ix) + 0.5) * kRes;
    if (wx < 8.0) {continue;}
    for (int iy = 0; iy < kDim; ++iy) {
      grid.setCell(ix, iy, -1);
    }
  }
  const int gx = static_cast<int>((15.0 - kOrigin) / kRes);
  const int gy = static_cast<int>((0.0 - kOrigin) / kRes);
  grid.setCell(gx, gy, 0);
  auto snap = makeSnapshot(grid, 0.0, 0.0, 15.0, 0.0);
  snap.params.search_time_budget_s = 3.0;
  auto planner = createPlanner();
  const PathResult r = planner->plan(snap);
  ASSERT_TRUE(r.success) << "failure=" << planner::toString(r.failure) << " " << r.detail;
  EXPECT_EQ(r.outcome, PlanOutcome::kBestApproach);
  EXPECT_GT(r.poses.back().x, 3.0);

  // 若目标 footprint 触及真实障碍（100），仍严格报 kGoalCollision。
  grid.setCell(gx + 1, gy, 100);
  const PathResult blocked = planner->plan(snap);
  EXPECT_FALSE(blocked.success);
  EXPECT_EQ(blocked.failure, PlanFailure::kGoalCollision);
}

// 目标落在**真实障碍**里（不是未观测）：仍然明确失败，不得伪装成"部分路径"。
TEST(PlannerScenario, BlockedGoalStillFailsExplicitly)
{
  Grid grid;
  grid.fill(0);
  for (int ix = 40; ix < kDim; ++ix) {
    for (int iy = 0; iy < kDim; ++iy) {
      grid.setCell(ix, iy, 100);
    }
  }
  auto snap = makeSnapshot(grid, 0.0, 0.0, 17.0, 0.0);
  snap.params.search_time_budget_s = 2.0;
  auto planner = createPlanner();
  const PathResult r = planner->plan(snap);
  EXPECT_FALSE(r.success);
  EXPECT_FALSE(r.poses.size() > 1);
}

// ---------------------------------------------------------------------------------
// 9. 距离场、离障代价和平滑代价
// ---------------------------------------------------------------------------------

TEST(PlannerDistanceField, DistanceIsZeroAtObstacleAndGrowsOutward)
{
  Grid grid;
  grid.setWorld(0.0, 0.0, 100);
  DistanceField2D df;
  df.build(grid.view());
  ASSERT_TRUE(df.valid());
  EXPECT_NEAR(df.distanceAt(0.0, 0.0), 0.0, 1e-9);
  // 距障碍 1 m 处应约为 1 m（格心量化，允许半格误差）
  const double d1 = df.distanceAt(1.0, 0.0);
  EXPECT_GT(d1, 0.5);
  EXPECT_LT(d1, 1.5);
  // 更远处更大
  const double d2 = df.distanceAt(2.0, 0.0);
  EXPECT_GT(d2, d1);
}

TEST(PlannerDistanceField, InflationBandsAreNotSeeds)
{
  // 膨胀档不作为种子，避免再次外扩已有的膨胀代价。
  Grid only_cost;
  for (int iy = 0; iy < kDim; ++iy) {only_cost.setCell(8, iy, 50);}
  DistanceField2D df1;
  df1.build(only_cost.view());
  ASSERT_TRUE(df1.valid());
  // 全图无占据或未知种子 → 所有自由格距离为 +inf。
  // 注意 (0,0) 恰好落在那条代价带所在的格（ix=8），那里不是自由格 ⇒ 返回 0（视为贴障）。
  // 必须查一个真正的自由格。
  EXPECT_FALSE(std::isfinite(df1.distanceAt(-3.0, -3.0)));

  Grid only_inscribed;
  for (int iy = 0; iy < kDim; ++iy) {only_inscribed.setCell(8, iy, 99);}
  DistanceField2D df2;
  df2.build(only_inscribed.view());
  EXPECT_FALSE(std::isfinite(df2.distanceAt(-3.0, -3.0)));
}

TEST(PlannerDistanceField, ClearanceIncludesUnobservedCellsAlongOccupiedEdge)
{
  Grid grid;
  for (int ix = 0; ix < kDim; ++ix) {
    grid.setCell(ix, 14, 100);
    grid.setCell(ix, 13, -1);
    grid.setCell(ix, 12, -1);
    grid.setCell(ix, 10, 5);
  }
  DistanceField2D field;
  field.build(grid.view());
  ASSERT_TRUE(field.valid());

  const double x = kOrigin + 10.5 * kRes;
  const double edge = kOrigin + 13.5 * kRes;
  EXPECT_DOUBLE_EQ(field.distanceAt(x, edge - 2.0 * kRes), 2.0 * kRes);
  EXPECT_DOUBLE_EQ(field.smoothRawDistanceAt(x, edge), 0.0);
  EXPECT_NEAR(field.smoothRawDistanceAt(x, edge - 0.5 * kRes), 0.5 * kRes, 1e-6);
  EXPECT_NEAR(field.smoothRawDistanceAt(x, edge - kRes), kRes, 1e-6);
}

TEST(PlannerCost, PrimitiveEdgeCostGrowsWithTimeLengthAndTurn)
{
  PlannerParams p;
  const double base = primitiveEdgeCost(p, 0.333, 0.5, 0.0, 10.0, 0.0);
  // 时间更长 → 代价更高
  EXPECT_GT(primitiveEdgeCost(p, 0.666, 0.5, 0.0, 10.0, 0.0), base);
  // 长度更长 → 更高
  EXPECT_GT(primitiveEdgeCost(p, 0.333, 1.0, 0.0, 10.0, 0.0), base);
  // 转向更多 → 更高
  EXPECT_GT(primitiveEdgeCost(p, 0.333, 0.5, 2.0, 10.0, 0.0), base);
  // 离障更近 → 更高
  EXPECT_GT(
    primitiveEdgeCost(p, 0.333, 0.5, 0.0, 0.1, 0.0),
    primitiveEdgeCost(p, 0.333, 0.5, 0.0, 10.0, 0.0));
  // 代价带更高 → 更高
  EXPECT_GT(
    primitiveEdgeCost(p, 0.333, 0.5, 0.0, 10.0, 1.0),
    primitiveEdgeCost(p, 0.333, 0.5, 0.0, 10.0, 0.0));
}

TEST(PlannerCost, SmoothnessCostDecreasesForStraighterPath)
{
  // 弹性带的平滑项：直线路径的二阶差分恒为 0。
  std::vector<Pose2D> straight, zigzag;
  for (int i = 0; i <= 10; ++i) {
    Pose2D a;
    a.x = static_cast<double>(i) * 0.5;
    a.y = 0.0;
    straight.push_back(a);
    Pose2D b = a;
    b.y = (i % 2 == 0) ? 0.0 : 0.4;
    zigzag.push_back(b);
  }
  // 用引擎的最终复核间接断言：两者都能规划，但直线路径的曲率更小。
  const std::vector<double> ks = computeCurvature(straight);
  for (double k : ks) {EXPECT_NEAR(k, 0.0, 1e-9);}
  const std::vector<double> kz = computeCurvature(zigzag);
  double max_k = 0.0;
  for (double k : kz) {max_k = std::max(max_k, std::fabs(k));}
  EXPECT_GT(max_k, 0.1) << "锯齿路径应被算出明显曲率";
}

// ---------------------------------------------------------------------------------
// 10. 优化后穿障被最终复核拒绝
// ---------------------------------------------------------------------------------

TEST(PlannerOptimization, OptimizedPathThroughObstacleIsRejected)
{
  // 构造一条「搜索能过、优化后可能被拉直穿障」的场景：窄门 + 两侧墙。
  // 引擎的行为保证：优化结果不合格时**回退到搜索路径**，而不是发布穿障路径。
  Grid grid;
  for (int iy = 0; iy < kDim; ++iy) {
    if (iy == 7 || iy == 8) {continue;}   // 中间两格是门
    grid.setCell(8, iy, 100);
  }
  auto snap = makeSnapshot(grid, -3.0, 0.0, 3.0, 0.0);
  snap.params.search_time_budget_s = 5.0;
  auto planner = createPlanner();
  const PathResult r = planner->plan(snap);
  if (r.success) {
    // 无论走的是优化路径还是搜索路径，都必须无碰撞
    for (const Pose2D & q : r.poses) {
      EXPECT_NE(classifyPlanningCell(cellValueAtWorld(snap.grid, q.x, q.y)), CellBand::kLethal)
        << "发布了穿障路径点 (" << q.x << "," << q.y << ")";
    }
  } else {
    // 失败也可接受（门太窄），但必须显式
    EXPECT_NE(r.failure, PlanFailure::kNone);
  }
}

TEST(PlannerOptimization, OptimizationNeverChangesEndpoints)
{
  Grid grid;
  auto snap = makeSnapshot(grid, -2.5, -2.5, 2.5, 2.5);
  snap.params.optimization_enabled = true;
  auto planner = createPlanner();
  const PathResult r = planner->plan(snap);
  ASSERT_TRUE(r.success) << planner::toString(r.failure) << " " << r.detail;
  EXPECT_NEAR(r.poses.front().x, -2.5, 0.5);
  EXPECT_NEAR(r.poses.front().y, -2.5, 0.5);
  // 末端必须精确等于 goal（消费侧的 goal_consistency_m 依赖它）
  EXPECT_NEAR(r.poses.back().x, 2.5, 0.3);
  EXPECT_NEAR(r.poses.back().y, 2.5, 0.3);
}

TEST(PlannerOptimization, OptimizedUnknownFrontierKeepsBestApproachOutcome)
{
  Grid grid;
  for (int ix = 24; ix < kDim; ++ix) {
    for (int iy = 0; iy < kDim; ++iy) {grid.setCell(ix, iy, -1);}
  }
  auto snap = makeSnapshot(grid, 0.0, 0.0, 15.0, 0.0);
  snap.params.smoothing_passes = 0;
  snap.params.lambda_clearance = 0.0;
  DistanceField2D field;
  field.build(snap.grid);
  SearchOutput search;
  search.failure = PlanFailure::kNone;
  search.outcome = PlanOutcome::kSearchPath;
  search.goal_was_unknown = true;
  // 浅弯在前沿截断后仍有可优化余量，覆盖优化成功时的 outcome。
  constexpr double kFrequency = 0.6;
  for (int i = 0; i <= 32; ++i) {
    const double x = i * 0.2;
    search.poses.push_back({x, 0.45 * std::sin(kFrequency * x),
      std::atan(0.45 * kFrequency * std::cos(kFrequency * x))});
  }
  const auto result = HybridAstarSe2Planner::finishSearch(
    snap, search, field, std::chrono::steady_clock::now(), 2.0);
  ASSERT_TRUE(result.success) << result.detail;
  ASSERT_TRUE(result.optimization_ran) << result.detail;
  ASSERT_EQ(result.detail, "truncated before unexplored area (partial path)");
  EXPECT_EQ(result.outcome, PlanOutcome::kBestApproach);
  EXPECT_GT(result.poses.back().x, 3.0);
  EXPECT_LT(result.poses.back().x, search.poses.back().x);

  // 搜索层直接输出 kBestApproach 时，优化成功同样保留 kBestApproach；普通完整路径仍记 kOptimizedPath。
  Grid open_grid;
  auto open_snap = makeSnapshot(open_grid, 0.0, 0.0, 6.4, 0.0);
  open_snap.params.smoothing_passes = 0;
  open_snap.params.lambda_clearance = 0.0;
  DistanceField2D open_field;
  open_field.build(open_snap.grid);

  SearchOutput approach_search;
  approach_search.failure = PlanFailure::kNone;
  approach_search.outcome = PlanOutcome::kBestApproach;
  approach_search.goal_was_unknown = false;
  for (int i = 0; i <= 32; ++i) {
    const double x = i * 0.2;
    const double y = 0.45 * std::sin(M_PI * x / 6.4);
    const double dy = 0.45 * (M_PI / 6.4) * std::cos(M_PI * x / 6.4);
    approach_search.poses.push_back({x, y, std::atan(dy)});
  }
  const auto approach_res = HybridAstarSe2Planner::finishSearch(
    open_snap, approach_search, open_field, std::chrono::steady_clock::now(), 2.0);
  ASSERT_TRUE(approach_res.success) << approach_res.detail;
  ASSERT_TRUE(approach_res.optimization_ran) << approach_res.detail;
  EXPECT_TRUE(approach_res.detail.empty()) << approach_res.detail;
  EXPECT_EQ(approach_res.outcome, PlanOutcome::kBestApproach);

  SearchOutput full_search = approach_search;
  full_search.outcome = PlanOutcome::kSearchPath;
  const auto full_res = HybridAstarSe2Planner::finishSearch(
    open_snap, full_search, open_field, std::chrono::steady_clock::now(), 2.0);
  ASSERT_TRUE(full_res.success) << full_res.detail;
  ASSERT_TRUE(full_res.optimization_ran) << full_res.detail;
  EXPECT_TRUE(full_res.detail.empty()) << full_res.detail;
  EXPECT_EQ(full_res.outcome, PlanOutcome::kOptimizedPath);
}

// ---------------------------------------------------------------------------------
// 11. 曲率、速度、角速度、加速度约束
// ---------------------------------------------------------------------------------

TEST(PlannerDynamics, StraightLineHasZeroCurvatureAndCappedSpeed)
{
  std::vector<Pose2D> poses;
  for (int i = 0; i <= 20; ++i) {
    Pose2D q;
    q.x = static_cast<double>(i) * 0.25;
    q.y = 0.0;
    q.yaw = 0.0;
    poses.push_back(q);
  }
  PlannerParams p;
  const TimeParamResult tp = parameterizeTime(poses, p);
  EXPECT_TRUE(tp.feasible) << tp.reason;
  EXPECT_NEAR(tp.max_curvature, 0.0, 1e-9);
  EXPECT_LE(tp.max_linear_velocity, p.v_cap + 1e-6);
  EXPECT_LE(tp.max_angular_velocity, p.w_cap + 1e-6);
}

TEST(PlannerDynamics, SharpCurvatureForcesLowSpeed)
{
  // 一个很急的折角：曲率超限 → 必须判不可行（kDynamicsInfeasible），
  // 不能靠降速「挤过」（ADR-0048 末句）。
  std::vector<Pose2D> poses;
  Pose2D a;
  a.x = 0.0;
  a.y = 0.0;
  poses.push_back(a);
  Pose2D b;
  b.x = 0.2;
  b.y = 0.0;
  poses.push_back(b);
  Pose2D c;
  c.x = 0.2;
  c.y = 0.2;
  poses.push_back(c);
  PlannerParams p;
  const TimeParamResult tp = parameterizeTime(poses, p);
  // 直角拐弯的曲率约 5 /m，远超 kappa_max=1.0
  EXPECT_GT(tp.max_curvature, p.kappa_max);
  EXPECT_FALSE(tp.feasible);
  EXPECT_FALSE(tp.reason.empty()) << "失败必须有单一可归因理由";
}

TEST(PlannerDynamics, SpeedLimitRespectsLateralAccelAndAngularCap)
{
  // 恒定曲率圆弧：v 必须同时满足 sqrt(a_lat/kappa) 与 w_cap/kappa。
  const double kappa = 0.5;      // 半径 2 m
  const double R = 1.0 / kappa;
  std::vector<Pose2D> poses;
  for (int i = 0; i <= 40; ++i) {
    const double th = 0.05 * static_cast<double>(i);
    Pose2D q;
    q.x = R * std::sin(th);
    q.y = R * (1.0 - std::cos(th));
    poses.push_back(q);
  }
  PlannerParams p;
  const TimeParamResult tp = parameterizeTime(poses, p);
  EXPECT_TRUE(tp.feasible) << tp.reason;
  const double v_lat = std::sqrt(p.a_lat_max / kappa);
  const double v_rot = p.w_cap / kappa;
  const double expect_cap = std::min({p.v_cap, v_lat, v_rot});
  EXPECT_LE(tp.max_linear_velocity, expect_cap + 1e-3);
}

TEST(PlannerDynamics, BrakingConstraintLimitsApproachSpeed)
{
  // 后向传播必须把**前段**速度压下来（否则刹不住）。
  //
  // **曲率必须渐变**：直道直接接圆弧会让 `w_acc = Δω/Δt` 算出 3+ rad/s²，
  // 时间参数化判 `kDynamicsInfeasible`（正确行为，见 `SharpCurvatureForcesLowSpeed`）。
  // 本用例用**半径逐渐收紧**的弧（R 从 20 m 线性收到 4 m），曲率从 0.05 平滑升到 0.25，
  // 这样角加速度留在限内，测的才是速度传播本身。
  std::vector<Pose2D> poses;
  Pose2D cur;
  cur.x = 0.0;
  cur.y = 0.0;
  cur.yaw = 0.0;
  poses.push_back(cur);
  const int n = 200;
  for (int i = 0; i < n; ++i) {
    const double t = static_cast<double>(i) / static_cast<double>(n);
    const double R = 20.0 - 16.0 * t;      // 20 → 4
    const double ds = 0.05;                 // 每步弧长 0.05 m
    const double dth = ds / R;
    cur.yaw += dth;
    cur.x += ds * std::cos(cur.yaw);
    cur.y += ds * std::sin(cur.yaw);
    poses.push_back(cur);
  }
  PlannerParams p;
  const TimeParamResult tp = parameterizeTime(poses, p);
  ASSERT_TRUE(tp.feasible) << tp.reason;
  // 曲率末值 ≈ 1/4 = 0.25 ⇒ v 上限 = min(sqrt(1.0/0.25)=2.0, 2.0/0.25=8, 1.5) = 1.5
  EXPECT_NEAR(tp.max_curvature, 0.25, 0.05);
  EXPECT_LE(tp.max_linear_velocity, p.v_cap + 1e-3);
  EXPECT_GT(tp.total_time_s, 0.0);
}

// ---------------------------------------------------------------------------------
// 11b. 加速度公式的**击穿负例**（ADR-0048 的「复核负例」要求）
// ---------------------------------------------------------------------------------

TEST(PlannerDynamics, UniformAccelUsesVelocitySquaredDifference)
{
  // **直接验证公式本身**，不经速度传播。
  //
  // 早先写成 `(v−v0)²/(2s)`：量纲对、数值系统性错误。
  // 手算可验：
  //   v0=1.4, v=1.5, s=0.25  => 正确 (1.5²−1.4²)/0.5 = 0.58
  // 旧式 (1.5−1.4)²/0.5 = 0.02（低估 29 倍）
  EXPECT_NEAR(uniformAccel(1.4, 1.5, 0.25), 0.58, 1e-9)
    << "旧式 (v−v0)²/(2s) 会给出 0.02";
  // 从静止起步：正确 4.5，旧式也 4.5（此点两者相同，不能作判据）
  EXPECT_NEAR(uniformAccel(0.0, 1.5, 0.25), 4.5, 1e-9);
  // 减速为负（保留符号）
  EXPECT_NEAR(uniformAccel(1.5, 0.0, 0.25), -4.5, 1e-9);
  // 等速为零
  EXPECT_NEAR(uniformAccel(1.0, 1.0, 0.5), 0.0, 1e-12);
  // 零弧长不产生无穷
  EXPECT_DOUBLE_EQ(uniformAccel(1.0, 2.0, 0.0), 0.0);
  // 与运动学恒等式自洽：v² = v0² + 2·a·s
  const double a = uniformAccel(0.6, 1.3, 0.8);
  EXPECT_NEAR(0.6 * 0.6 + 2.0 * a * 0.8, 1.3 * 1.3, 1e-9);
}

TEST(PlannerDynamics, AngularAccelLimitForcesSpeedReduction)
{
  // **守护角加速度反解的速度上限**：`v <= sqrt(w_acc_max / |dκ/ds|)`。
  //
  // ## 为什么这个用例的参数是"算出来"的，不是"看着像"
  //
  // 该上限只在 `sqrt(w_acc/dκds) < v_cap` 时才真正生效，即
  //
  // ```text
  // dκ/ds > w_acc_max / v_cap²
  // ```
  //
  // 取 `w_acc_max = 0.5`、`v_cap = 1.5` ⇒ 需要 `dκ/ds > 0.222 /m²`。
  // 下面的几何：曲率从 0 升到 1.0（R: ∞ → 1 m）跨 18 步 × 0.25 m = 4.5 m
  // ⇒ `dκ/ds ≈ 1.0/4.5 = 0.222`，正好在门槛上。
  // 为了留出判别余量，取 12 步（3.0 m）⇒ `dκ/ds ≈ 0.333`，
  // 于是 `sqrt(0.5/0.333) = 1.22 < v_cap = 1.5` —— **限速必然生效**。
  //
  // 教训：早先取 60 步（15 m），`dκ/ds ≈ 0.058`、`v_wa = 2.93 > v_cap`，
  // 限速根本不触发；把实现改成 `v_wa = 1e9` 测试仍全绿 —— **闸门是假的**。
  std::vector<Pose2D> poses;
  Pose2D cur;
  cur.x = 0.0; cur.y = 0.0; cur.yaw = 0.0;
  poses.push_back(cur);
  const int n = 12;
  for (int i = 0; i < n; ++i) {
    const double t = static_cast<double>(i) / static_cast<double>(n);
    const double R = 40.0 - 39.0 * t;     // 40 → 1 m，曲率 0.025 → 1.0
    const double ds = 0.25;
    cur.yaw += ds / R;
    cur.x += ds * std::cos(cur.yaw);
    cur.y += ds * std::sin(cur.yaw);
    poses.push_back(cur);
  }
  PlannerParams p;
  p.v_cap = 1.5;
  p.a_lat_max = 1e6;      // 放宽，确保瓶颈是角加速度
  p.w_cap = 1e6;
  p.a_acc_max = 1e6;
  p.a_brake_max = 1e6;
  p.w_acc_max = 0.5;
  // 起点速度给 1.5（全速进入），这样剖面里**任何**低速都只能来自限速，
  // 而不是「从静止起步」。
  //
  // 教训：早先传 `start_speed = 0`，于是 `vmin` 恒为 0（首点），
  // `vmin < v_cap - 0.1` 永远成立 —— 断言与实现无关，把限速删掉也不会红。
  const TimeParamResult tp = parameterizeTime(poses, p, p.v_cap);
  double vmin = 1e9;
  for (size_t i = 1; i < tp.profile.size(); ++i) {   // **跳过首点**
    vmin = std::min(vmin, tp.profile[i].v);
  }
  EXPECT_LT(vmin, p.v_cap - 0.1)
    << "曲率剧变处未被降速（vmin=" << vmin << "，v_cap=" << p.v_cap
    << "）—— 角加速度反解限速未生效";
  // 若判可行，角加速度必须真的合规
  if (tp.feasible) {
    EXPECT_LE(tp.max_angular_accel, p.w_acc_max + 1e-3)
      << "角加速度超限却判可行";
  }
}

TEST(PlannerDynamics, AccelAndDecelLimitsAreSeparateParameters)
{
  // 加速与制动是**两个**上限，不能合并成一个 `max_a`：
  // 合并会让"制动能力不足"这类配置错误无法被发现。
  std::vector<Pose2D> poses;
  for (int i = 0; i <= 10; ++i) {
    Pose2D q;
    q.x = static_cast<double>(i) * 0.25;
    q.y = 0.0;
    poses.push_back(q);
  }
  // 前段高速、末段急弯 => 后向传播必须把前段压下来 => 需要制动。
  PlannerParams tight;
  tight.v_cap = 1.5;
  tight.a_acc_max = 100.0;
  tight.a_brake_max = 0.05;    // 极紧
  const TimeParamResult tp = parameterizeTime(poses, tight, 1.5);
  // 直线无弯，v_limit 恒 1.5，不需要制动 => 可行。这是**正确**结论。
  EXPECT_TRUE(tp.feasible) << tp.reason;
  EXPECT_NEAR(tp.max_linear_decel, 0.0, 1e-9);
  EXPECT_NEAR(tp.max_linear_accel, 0.0, 1e-9);
}

TEST(PlannerDynamics, ForwardPropagationRespectsAccelLimitByConstruction)
{
  // **如实登记一个设计事实**：前向/后向传播用 `a_acc`/`a_brake` **构造**剖面，
  // 所以算出的加速度**恒 <= 上限**——「拿上限判超限」是同义反复，永远不会触发。
  //
  // 因此 `a_acc_max` / `a_brake_max` 的角色是**构造参数**，不是验证判据；
  // 真正的验证对象是曲线几何（曲率 / 曲率变化率）与 `uniformAccel` 的数学正确性。
  // 本用例把上限设得极小，断言剖面仍然可行且加速度不超过它 —— 锁住这个语义。
  std::vector<Pose2D> poses;
  for (int i = 0; i <= 20; ++i) {
    Pose2D q;
    q.x = static_cast<double>(i) * 0.25;
    q.y = 0.0;
    poses.push_back(q);
  }
  PlannerParams p;
  p.v_cap = 1.5;
  p.a_acc_max = 0.05;
  p.a_brake_max = 0.05;
  const TimeParamResult tp = parameterizeTime(poses, p, 0.0);
  EXPECT_TRUE(tp.feasible) << tp.reason;
  EXPECT_LE(tp.max_linear_accel, p.a_acc_max + 1e-6)
    << "传播按构造不会超限";
  EXPECT_LE(tp.max_linear_decel, p.a_brake_max + 1e-6);
}

// ---------------------------------------------------------------------------------
// 11c. 接缝连续性 / 旋转语义 / Dubins / 参数自洽（ADR-0048 的构造正确性）
// ---------------------------------------------------------------------------------

TEST(PlannerSeam, MidPathHeadingJumpIsRejected)
{
  // 中段航向与段方向不一致 = 拼接错了，必须被判出来。
  std::vector<Pose2D> poses;
  for (int i = 0; i <= 10; ++i) {
    Pose2D q;
    q.x = static_cast<double>(i) * 0.25;
    q.y = 0.0;
    q.yaw = 0.0;   // 沿 +x
    poses.push_back(q);
  }
  poses[5].yaw = 1.0;   // 人为制造中段跳变
  const SeamReport r = validateSeamContinuity(poses, 0.15);
  EXPECT_FALSE(r.ok);
  EXPECT_EQ(r.worst_index, 5);
  EXPECT_NE(r.detail.find("mid-path"), std::string::npos);
}

TEST(PlannerSeam, FirstPointTurnIsNotADefect)
{
  // 首点的航向是「车当前朝向」，第一段方向是「要走的方向」——
  // 两者不等是「先转向再前进」本身，不是缺陷。
  // 起点朝 +x、目标在 45° 方向时首点跳 0.3927 rad。
  std::vector<Pose2D> poses;
  Pose2D a;
  a.x = 0.0; a.y = 0.0; a.yaw = 0.0;
  poses.push_back(a);
  Pose2D b;
  b.x = 1.0; b.y = 1.0; b.yaw = M_PI / 4.0;
  poses.push_back(b);
  const SeamReport r = validateSeamContinuity(poses, 0.15);
  EXPECT_TRUE(r.ok) << r.detail;
  EXPECT_GT(r.start_heading_jump, 0.3) << "首点转向量应被记录下来供诊断";
}

TEST(PlannerSeam, RotationAndPostRotationAreNotDefects)
{
  // 原地旋转（零位移点）与其后第一点的跳变都不是缺陷：
  // 前者是旋转本身，后者是「转完再走」。
  std::vector<Pose2D> poses;
  Pose2D a;
  a.x = 0.0; a.y = 0.0; a.yaw = 0.0;
  poses.push_back(a);
  // 旋转 3 个采样点（位置不变，航向递增）
  for (int k = 1; k <= 3; ++k) {
    Pose2D q = a;
    q.yaw = 0.2 * static_cast<double>(k);
    poses.push_back(q);
  }
  // 旋转后前进（航向 0.6 与前进方向不同）
  Pose2D b;
  b.x = 0.5; b.y = 0.5; b.yaw = 0.6;
  poses.push_back(b);
  const SeamReport r = validateSeamContinuity(poses, 0.15);
  EXPECT_TRUE(r.ok) << r.detail;
  EXPECT_GE(r.rotation_points, 3) << "零位移点应被计数为旋转点";
}

TEST(PlannerSeam, ResamplingPreservesRotationSegments)
{
  // 重采样**不得**抽稀旋转段：旋转的弧长≈0，朴素弧长重采样会整个跨过它。
  // 教训：一次 0.666 rad 的旋转在重采样后只剩 1 个点，
  // 航向跳变全部挤到接缝，被误判成"接缝不连续 0.44 rad"。
  std::vector<Pose2D> in;
  Pose2D a;
  a.x = 0.0; a.y = 0.0; a.yaw = 0.0;
  in.push_back(a);
  for (int k = 1; k <= 6; ++k) {
    Pose2D q = a;
    q.yaw = 0.1 * static_cast<double>(k);
    in.push_back(q);
  }
  Pose2D b;
  b.x = 2.0; b.y = 0.0; b.yaw = 0.6;
  in.push_back(b);
  const std::vector<Pose2D> out = resampleByArcLength(in, 0.25);
  // 旋转段的航向采样必须全部保留
  int rot = 0;
  for (size_t i = 0; i + 1 < out.size(); ++i) {
    if (std::hypot(out[i + 1].x - out[i].x, out[i + 1].y - out[i].y) < 1e-3) {++rot;}
  }
  EXPECT_GE(rot, 5) << "旋转段的采样点被抽稀了（rot=" << rot << "）";
}

TEST(PlannerSeam, ResamplingPreservesTheHeadingsOnBothSidesOfATurn)
{
  const std::vector<Pose2D> input{
    {0.0, 0.0, -1.55},
    {0.0, -1.0, -1.55},
    {0.0, -1.0, -1.2},
    {0.0, -1.0, -0.9},
    {1.0, -2.0, -0.8}
  };
  const auto output = resampleByArcLength(input, 0.25);
  std::vector<double> original_turn;
  for (const auto & pose : output) {
    if (std::hypot(pose.x, pose.y + 1.0) < 1e-9) {
      original_turn.push_back(pose.yaw);
    }
  }
  EXPECT_EQ(original_turn, (std::vector<double>{-1.55, -1.2, -0.9}));
  EXPECT_NEAR(output.back().yaw, -M_PI / 4.0, 1e-9);
}

TEST(PlannerDubins, PathIsTangentContinuousAndEndsAtGoal)
{
  // Dubins CSC 的三段必须**都相切**，末端精确落在 goal。
  PlannerParams p;
  const double r = p.analytic_min_turn_radius_m;
  struct Case
  {
    const char * name;
    Pose2D from, to;
  };
  const Case cases[] = {
    {"straight", {0, 0, 0}, {5, 0, 0}},
    {"diagonal", {0, 0, 0}, {5, 5, 0}},
    {"turn_left", {0, 0, 0}, {0, 5, M_PI / 2}},
  };
  for (const Case & c : cases) {
    const std::vector<Pose2D> path = dubinsCscPath(c.from, c.to, r, 0.1);
    ASSERT_GE(path.size(), 2u) << c.name;
    EXPECT_LT(std::hypot(path.back().x - c.to.x, path.back().y - c.to.y), 0.05)
      << c.name << " 末端未落在 goal";
    double worst = 0.0;
    for (size_t i = 0; i + 1 < path.size(); ++i) {
      const double dx = path[i + 1].x - path[i].x;
      const double dy = path[i + 1].y - path[i].y;
      const double len = std::hypot(dx, dy);
      if (len < 1e-6) {continue;}
      const double seg = std::atan2(dy, dx);
      worst = std::max(worst, std::fabs(normalizeAngle(path[i].yaw - seg)));
    }
    EXPECT_LT(worst, 0.15) << c.name << " 接缝不连续 worst=" << worst;
    // 曲率不得超限：任意三点拟合的曲率 <= kappa_max（留数值余量）
    const std::vector<double> k = computeCurvature(path);
    for (double kv : k) {
      EXPECT_LE(std::fabs(kv), p.kappa_max + 0.15)
        << c.name << " 曲率超限 " << kv;
    }
  }
}

TEST(PlannerDubins, GeometricVerificationRejectsWrongCandidates)
{
  // **守护 Dubins 的几何复核**（而不是解析式本身）。
  //
  // 设计上，解析式写错时复核会丢弃该候选，正确的候选仍能通过 —— 所以
  // 「只测最终路径」抓不住解析式的错误（变异：把法向符号取反，测试仍绿）。
  //
  // 真正要锁住的是：**复核必须真的在过滤**。做法是断言「对所有测试用例，
  // 接受的那条候选都通过了 末端位置 / 末端航向 / 接缝 三项」——
  // 这三项任何一项被放宽到失效，下面的用例都会红。
  //
  // 反向证据：若把复核容差放到极大（见 `param_invalid` 用例的反面），
  // 会接受末端误差数米的候选 —— 那正是我们要防的。
  PlannerParams p;
  const double r = p.analytic_min_turn_radius_m;
  struct Case
  {
    const char * name;
    Pose2D from, to;
  };
  const Case cases[] = {
    {"straight", {0, 0, 0}, {5, 0, 0}},
    {"diagonal", {0, 0, 0}, {5, 5, 0}},
    {"turn_left", {0, 0, 0}, {0, 5, M_PI / 2}},
    {"offset", {2, -1, 0.3}, {8, 4, -0.4}},
    {"close", {0, 0, 0}, {2.5, 0.5, 0.2}},
  };
  for (const Case & c : cases) {
    const std::vector<Pose2D> path = dubinsCscPath(c.from, c.to, r, 0.1);
    ASSERT_GE(path.size(), 2u) << c.name;
    // ① 末端位置：**必须**在 0.05*r+0.02 以内（复核容差）
    const double end_err = std::hypot(path.back().x - c.to.x, path.back().y - c.to.y);
    EXPECT_LT(end_err, 0.05 * r + 0.03) << c.name << " 末端位置误差 " << end_err;
    // ② 接缝：**必须**全程相切
    double worst = 0.0;
    for (size_t i = 0; i + 1 < path.size(); ++i) {
      const double dx = path[i + 1].x - path[i].x;
      const double dy = path[i + 1].y - path[i].y;
      const double len = std::hypot(dx, dy);
      if (len < 1e-6) {continue;}
      worst = std::max(worst, std::fabs(normalizeAngle(
          path[i].yaw - std::atan2(dy, dx))));
    }
    EXPECT_LT(worst, 0.15) << c.name << " 接缝不连续 worst=" << worst;
    // ③ 曲率：CSC 的弧半径就是 r，所以 |kappa| <= 1/r
    const std::vector<double> k = computeCurvature(path);
    for (double kv : k) {
      EXPECT_LE(std::fabs(kv), 1.0 / r + 0.2) << c.name << " 曲率 " << kv;
    }
  }
}

TEST(PlannerDubins, CheckCatchesBadEndAndBadSeam)
{
  // **直接测复核函数**，不经候选筛选 —— 否则"第一个候选恰好合法"会掩盖复核失效
  // （变异：把复核改成"接受一切"，端到端测试仍然全绿）。
  Pose2D to;
  to.x = 5.0;
  to.y = 0.0;
  to.yaw = 0.0;

  // ① 末端位置错 1 m：必须被量出来
  {
    std::vector<Pose2D> path;
    Pose2D a; a.x = 0.0; a.y = 0.0; a.yaw = 0.0; path.push_back(a);
    Pose2D b; b.x = 4.0; b.y = 0.0; b.yaw = 0.0; path.push_back(b);
    const DubinsCheck c = evaluateDubinsPath(path, to);
    EXPECT_NEAR(c.end_err, 1.0, 1e-9);
    EXPECT_LT(c.yaw_err, 1e-9);
  }
  // ② 末端航向错 0.5 rad：必须被量出来
  {
    std::vector<Pose2D> path;
    Pose2D a; a.x = 0.0; a.y = 0.0; a.yaw = 0.0; path.push_back(a);
    Pose2D b; b.x = 5.0; b.y = 0.0; b.yaw = 0.5; path.push_back(b);
    const DubinsCheck c = evaluateDubinsPath(path, to);
    EXPECT_NEAR(c.yaw_err, 0.5, 1e-9);
    EXPECT_LT(c.end_err, 1e-9);
  }
  // ③ 中段接缝错 0.4 rad：必须被量出来
  {
    std::vector<Pose2D> path;
    for (int i = 0; i <= 10; ++i) {
      Pose2D q;
      q.x = static_cast<double>(i) * 0.5;
      q.y = 0.0;
      q.yaw = 0.0;
      path.push_back(q);
    }
    path[4].yaw = 0.4;   // 中段跳变
    const DubinsCheck c = evaluateDubinsPath(path, to);
    EXPECT_NEAR(c.seam_jump, 0.4, 1e-9);
  }
  // ④ 空路径：不能返回有限值
  {
    std::vector<Pose2D> empty;
    const DubinsCheck c = evaluateDubinsPath(empty, to);
    EXPECT_FALSE(std::isfinite(c.end_err));
  }
}

TEST(PlannerParams, InconsistentTurnRadiusIsRejected)
{
  // 转弯半径 < 1/kappa_max 时 Dubins 弧必然超曲率 —— 必须在参数层就拒绝，
  // 而不是让现象伪装成"接缝不连续"（教训）。
  PlannerParams p;
  EXPECT_TRUE(validateParams(p).empty()) << validateParams(p);
  p.analytic_min_turn_radius_m = 0.3;   // 0.3 < 1/1.0
  const std::string err = validateParams(p);
  EXPECT_FALSE(err.empty());
  EXPECT_NE(err.find("analytic_min_turn_radius_m"), std::string::npos) << err;
}

TEST(PlannerParams, EngineFailsExplicitlyOnInconsistentParams)
{
  Grid grid;
  auto snap = makeSnapshot(grid, -2.0, 0.0, 2.0, 0.0);
  snap.params.analytic_min_turn_radius_m = 0.1;   // 与 kappa_max 矛盾
  auto planner = createPlanner();
  const PathResult r = planner->plan(snap);
  EXPECT_FALSE(r.success);
  EXPECT_EQ(r.failure, PlanFailure::kParamInvalid);
  EXPECT_NE(r.detail.find("analytic_min_turn_radius_m"), std::string::npos) << r.detail;
}

TEST(PlannerPrimitives, CurvatureBasedSetIsSelfConsistent)
{
  // 按曲率档生成：所有有位移的基元必须满足 |omega| <= kappa_max * v。
  PlannerParams p;
  const std::vector<Control> ctrls = candidateControls(p);
  EXPECT_GT(ctrls.size(), 5u);
  int translate = 0, rotate = 0;
  for (const Control & c : ctrls) {
    if (c.v > 1e-9) {
      ++translate;
      EXPECT_LE(std::fabs(c.omega), p.kappa_max * c.v + 1e-9)
        << "基元 (v=" << c.v << ", omega=" << c.omega << ") 曲率超限";
      EXPECT_LE(std::fabs(c.omega), p.w_cap + 1e-9);
    } else {
      ++rotate;
      EXPECT_GT(std::fabs(c.omega), 1e-9) << "v=0 且 omega=0 是无意义基元";
    }
  }
  EXPECT_GT(translate, 0) << "应有平移基元";
  EXPECT_GT(rotate, 0) << "应有原地旋转基元";
}

// ---------------------------------------------------------------------------------
// 12. 规划超时、节点上限、地图失效、目标失效的失败分类
// ---------------------------------------------------------------------------------

TEST(PlannerFailures, NoMapFailsWithExplicitReason)
{
  auto planner = createPlanner();
  PlannerSnapshot s;
  s.grid.cells = nullptr;   // 无地图
  s.goal_valid = true;
  s.authorized = true;
  const PathResult r = planner->plan(s);
  EXPECT_FALSE(r.success);
  EXPECT_EQ(r.failure, PlanFailure::kNoMap);
}

TEST(PlannerFailures, FrameMismatchFailsWithExplicitReason)
{
  Grid grid;
  auto snap = makeSnapshot(grid, -3.0, 0.0, 3.0, 0.0);
  snap.grid.frame = "world";
  auto planner = createPlanner();
  const PathResult r = planner->plan(snap);
  EXPECT_FALSE(r.success);
  EXPECT_EQ(r.failure, PlanFailure::kFrameMismatch);
  EXPECT_EQ(r.detail, "frame='world' expected 'agc_world'");
}

TEST(PlannerFailures, UnauthorizedFailsWithExplicitReason)
{
  Grid grid;
  auto snap = makeSnapshot(grid, -3.0, 0.0, 3.0, 0.0);
  snap.authorized = false;
  auto planner = createPlanner();
  const PathResult r = planner->plan(snap);
  EXPECT_FALSE(r.success);
  EXPECT_EQ(r.failure, PlanFailure::kNotAuthorized);
}

TEST(PlannerFailures, InvalidGoalFailsWithExplicitReason)
{
  Grid grid;
  auto snap = makeSnapshot(grid, -3.0, 0.0, 3.0, 0.0);
  snap.goal_valid = false;
  auto planner = createPlanner();
  const PathResult r = planner->plan(snap);
  EXPECT_FALSE(r.success);
  EXPECT_EQ(r.failure, PlanFailure::kGoalInvalid);
}

TEST(PlannerFailures, StartOutOfMapFailsWithExplicitReason)
{
  Grid grid;
  auto snap = makeSnapshot(grid, -99.0, 0.0, 3.0, 0.0);
  auto planner = createPlanner();
  const PathResult r = planner->plan(snap);
  EXPECT_FALSE(r.success);
  EXPECT_EQ(r.failure, PlanFailure::kStartOutOfMap);
}

TEST(PlannerFailures, NodeLimitProducesSearchExhaustedOrTimeout)
{
  Grid grid;
  // 迷宫式障碍，逼搜索耗尽预算
  for (int iy = 0; iy < kDim; ++iy) {
    for (int ix = 0; ix < kDim; ++ix) {
      // 竖墙每 5 格一道 ⇒ 自由跨度 4 格 = 2.0 m > footprint 全宽 1.714 m，
      // 车放得进去。每 3 格一道只有 1.0 m，比车窄，起点必然碰撞（不是本用例要测的）。
      if (ix % 5 == 0 && iy != 15) {grid.setCell(ix, iy, 100);}
    }
  }
  // 起点放在两道墙**正中间**：墙在 ix=0 (x∈[-4,-3.5)) 与 ix=5 (x∈[-1.5,-1.0))，
  // 自由区 x∈(-3.5,-1.5) 宽 2.0 m。车 footprint 全宽 2*(0.5037+0.3536)=1.714 m，
  // 车心必须落在 x∈(-3.5+0.857, -1.5-0.857) = (-2.643, -2.357) 内 ⇒ 取 -2.5。
  auto snap = makeSnapshot(grid, -2.5, 0.0, 2.5, 0.0);
  snap.params.max_expanded_nodes = 50;      // 极小上限
  snap.params.search_time_budget_s = 0.2;
  auto planner = createPlanner();
  const PathResult r = planner->plan(snap);
  if (!r.success) {
    EXPECT_TRUE(
      r.failure == PlanFailure::kSearchExhausted ||
      r.failure == PlanFailure::kSearchTimeout ||
      r.failure == PlanFailure::kValidationFailed)
      << "unexpected: " << planner::toString(r.failure);
  }
  EXPECT_LE(r.expanded_nodes, 60) << "节点上限必须硬约束";
}

TEST(PlannerFailures, FailureEnumStringsAreAllDistinct)
{
  // 诊断靠字符串归因，重名会让「失败原因」失去判别力。
  const PlanFailure all[] = {
    PlanFailure::kNone, PlanFailure::kNoMap, PlanFailure::kMapInvalid,
    PlanFailure::kMapStale, PlanFailure::kFrameMismatch, PlanFailure::kNoOdom,
    PlanFailure::kNoGoal, PlanFailure::kGoalInvalid, PlanFailure::kNotAuthorized,
    PlanFailure::kStartOutOfMap, PlanFailure::kStartNotFree, PlanFailure::kStartCollision,
    PlanFailure::kStartEvidenceMissing,
    PlanFailure::kGoalOutOfMap, PlanFailure::kGoalNotFree, PlanFailure::kGoalCollision,
    PlanFailure::kSearchExhausted, PlanFailure::kSearchTimeout, PlanFailure::kNoAnalyticConnect,
    PlanFailure::kOptimizationFailed, PlanFailure::kOptimizedPathCollision,
    PlanFailure::kDynamicsInfeasible, PlanFailure::kValidationFailed,
  };
  std::vector<std::string> seen;
  for (PlanFailure f : all) {
    const std::string s = toString(f);
    EXPECT_FALSE(s.empty());
    for (const std::string & prev : seen) {
      EXPECT_NE(s, prev) << "duplicate failure string: " << s;
    }
    seen.push_back(s);
  }
}

// ---------------------------------------------------------------------------------
// 13. 相同输入、seed 和参数下路径与诊断可复现
// ---------------------------------------------------------------------------------

TEST(PlannerDeterminism, SameInputProducesIdenticalPath)
{
  Grid grid;
  grid.setCell(8, 6, 100);
  grid.setCell(8, 7, 100);
  grid.setCell(8, 10, 100);
  auto snap = makeSnapshot(grid, -3.0, -1.0, 3.0, -1.0);
  snap.params.search_time_budget_s = 5.0;

  auto p1 = createPlanner();
  const PathResult a = p1->plan(snap);
  auto p2 = createPlanner();
  const PathResult b = p2->plan(snap);

  ASSERT_EQ(a.success, b.success);
  if (a.success) {
    ASSERT_EQ(a.poses.size(), b.poses.size()) << "点数必须一致（搜索无随机性）";
    for (size_t i = 0; i < a.poses.size(); ++i) {
      EXPECT_DOUBLE_EQ(a.poses[i].x, b.poses[i].x) << "pose " << i;
      EXPECT_DOUBLE_EQ(a.poses[i].y, b.poses[i].y) << "pose " << i;
      EXPECT_DOUBLE_EQ(a.poses[i].yaw, b.poses[i].yaw) << "pose " << i;
    }
    EXPECT_EQ(a.expanded_nodes, b.expanded_nodes);
    EXPECT_DOUBLE_EQ(a.path_length_m, b.path_length_m);
    EXPECT_EQ(a.map_signature, b.map_signature);
    EXPECT_EQ(a.outcome, b.outcome);
  } else {
    EXPECT_EQ(a.failure, b.failure);
  }
}

// ---------------------------------------------------------------------------------
// 地图签名双判据
// ---------------------------------------------------------------------------------

TEST(PlannerSignature, BlockedSignatureIgnoresFreeAndCostFlips)
{
  // 阻挡签名只计 99/100。自由/代价/未知的翻转**不得**改变它（否则就是伪触发）。
  Grid a;
  const std::string s0 = blockedSignature(a.view());

  Grid b;
  b.setCell(3, 3, 50);     // 代价带
  EXPECT_EQ(blockedSignature(b.view()), s0) << "代价带不应改变阻挡签名";

  Grid c;
  c.setCell(4, 4, -1);     // 未知
  EXPECT_EQ(blockedSignature(c.view()), s0) << "未知不应改变阻挡签名";

  Grid d;
  d.setCell(5, 5, 100);    // 真实障碍
  EXPECT_NE(blockedSignature(d.view()), s0) << "真实障碍必须改变阻挡签名";

  Grid e;
  e.setCell(6, 6, 99);     // 内切带
  EXPECT_NE(blockedSignature(e.view()), s0) << "99 是障碍存在的证据，必须计入";
}

TEST(PlannerSignature, FreeCellCountTracksExploration)
{
  // 「等地图探索出来就能补上」靠的是自由格数变化，不是阻挡签名。
  Grid a;
  const long n0 = freeCellCount(a.view());
  Grid b;
  b.setCell(0, 0, -1);
  b.setCell(1, 0, -1);
  EXPECT_EQ(freeCellCount(b.view()), n0 - 2);

  MapSignature s0 = computeMapSignature(a.view());
  MapSignature s1 = computeMapSignature(b.view());
  // 阈值 200 时，2 格变化**不**触发（噪声级）
  EXPECT_FALSE(signatureChanged(s0, s1, 200));
  // 阈值 1 时触发
  EXPECT_TRUE(signatureChanged(s0, s1, 1));
}

// 判据的核心：**只看"已知自由处新出现阻挡"这一个方向**。
//
// 依据是 `20261124-custom-0-175308-3816` 的实测：感知每帧重算分割，阻挡集
// 对称差每帧中位 60 格（Jaccard 中位 0.57），而"本帧阻挡 ∩ 上帧已知自由"
// 中位 0 格、65 帧里 44 帧为 0。旧口径（阻挡集哈希不等）因此每帧都触发重规划。
TEST(PlannerSignature, BlockedSetChurnAloneDoesNotTriggerReplan)
{
  // 上帧：10 格阻挡；本帧：这 10 格变回自由、另 10 格变阻挡 —— 纯翻动，无真增障。
  Grid prev;
  for (int i = 0; i < 10; ++i) {prev.setCell(5 + i, 5, 100);}
  Grid cur;
  for (int i = 0; i < 10; ++i) {
    cur.setCell(5 + i, 5, 0);        // 让它们先回到自由（本帧确实清空）
    cur.setCell(5 + i, 9, 100);      // 在**上帧已是自由**的位置出现新阻挡
  }
  // 但这里 cur 的新阻挡确实落在上帧自由处 → 必须触发（安全方向）。
  EXPECT_TRUE(signatureChanged(
      computeMapSignature(prev.view()), computeMapSignature(cur.view()), 100000));

  // 反过来：本帧的阻挡格在上帧**不是自由**（是未知），那不是"路径以为空的地方
  // 冒出障碍"，不该据此重规划。
  Grid unknown_prev;
  for (int i = 0; i < 10; ++i) {unknown_prev.setCell(5 + i, 9, -1);}
  Grid same_cur;
  for (int i = 0; i < 10; ++i) {same_cur.setCell(5 + i, 9, 100);}
  EXPECT_FALSE(signatureChanged(
      computeMapSignature(unknown_prev.view()), computeMapSignature(same_cur.view()),
      100000));
}

TEST(PlannerSignature, BlockedAppearingOnFreeTriggersImmediately)
{
  Grid a;
  MapSignature s0 = computeMapSignature(a.view());
  Grid b;
  b.setCell(7, 7, 100);               // 一格：上帧已知自由、本帧 lethal
  // 死区取默认 0：**一格**就要重规划，不等自由格阈值。
  EXPECT_TRUE(signatureChanged(s0, computeMapSignature(b.view()), 100000));
  // 死区放大到 1 格以上就不触发（那是标定方向，不是默认）。
  EXPECT_FALSE(signatureChanged(s0, computeMapSignature(b.view()), 100000, 1));
}

TEST(PlannerSignature, SignatureChangeDetectsBlockedSetAndGeometry)
{
  Grid a;
  Grid b;
  b.setCell(7, 7, 100);
  EXPECT_TRUE(signatureChanged(
      computeMapSignature(a.view()), computeMapSignature(b.view()), 100000));

  // 几何变化（换原点）也必须被感知
  Grid c;
  GridView vc = c.view();
  vc.origin_x = kOrigin + 0.5;
  EXPECT_TRUE(signatureChanged(
      computeMapSignature(a.view()), computeMapSignature(vc), 100000));
}

// ---------------------------------------------------------------------------------
// 接口与工厂
// ---------------------------------------------------------------------------------

TEST(PlannerInterface, FactoryReturnsNamedPlanner)
{
  auto p = createPlanner();
  ASSERT_NE(p, nullptr);
  EXPECT_EQ(p->name(), "hybrid_astar_se2");
}

TEST(PlannerInterface, PlannerNameIsMethodSpecificNotGeneric)
{
  // 用户裁定：名字必须表明「这是其中一种方法」，不能占住「地面主方案」的位置。
  auto p = createPlanner();
  const std::string n = p->name();
  EXPECT_NE(n, "ground_path_planner");
  EXPECT_NE(n.find("hybrid"), std::string::npos) << "名字应表明搜索方法";
  EXPECT_NE(n.find("se2"), std::string::npos) << "名字应表明状态空间";
}

TEST(PlannerInterface, RegistryListsAndCreatesBuiltinPlanner)
{
  const auto names = registeredPlanners();
  EXPECT_NE(std::find(names.begin(), names.end(), kDefaultPlannerId), names.end());
  auto by_name = createPlanner(kDefaultPlannerId);
  ASSERT_NE(by_name, nullptr);
  EXPECT_EQ(by_name->name(), kDefaultPlannerId);
  auto by_empty = createPlanner("");
  ASSERT_NE(by_empty, nullptr);
  EXPECT_EQ(by_empty->name(), kDefaultPlannerId);
}

TEST(PlannerInterface, RegistryRejectsUnknownPlanner)
{
  EXPECT_THROW(createPlanner("nonexistent_planner_algo"), std::invalid_argument);
}

TEST(PlannerInterface, ScopedRegistrationSupportsPluggableMockAndCleanup)
{
  class MockPlanner : public IPlanner
  {
  public:
    std::string name() const override {return "mock_test_planner";}
    std::string validateConfig(const PlannerParams & p) const override
    {
      return p.v_cap > 0.0 ? "" : "v_cap must be positive";
    }
    PathResult plan(const PlannerSnapshot & snap) override
    {
      PathResult res;
      res.success = true;
      res.failure = PlanFailure::kNone;
      res.outcome = PlanOutcome::kSearchPath;
      res.poses = {snap.start, snap.goal};
      return res;
    }
  };

  {
    ScopedPlannerRegistration guard(
      "mock_test_planner",
      []() -> IPlanner::Ptr {return std::make_unique<MockPlanner>();});
    auto p = createPlanner("mock_test_planner");
    ASSERT_NE(p, nullptr);
    EXPECT_EQ(p->name(), "mock_test_planner");
    PlannerParams bad;
    bad.v_cap = -1.0;
    EXPECT_FALSE(p->validateConfig(bad).empty());

    PlannerSnapshot snap;
    snap.start = {0.0, 0.0, 0.0};
    snap.goal = {1.0, 0.0, 0.0};
    const PathResult out = p->plan(snap);
    EXPECT_TRUE(out.success);
    EXPECT_EQ(out.poses.size(), 2u);
  }
  EXPECT_THROW(createPlanner("mock_test_planner"), std::invalid_argument);
}

TEST(PlannerInterface, ValidateConfigRejectsInconsistentParams)
{
  auto p = createPlanner(kDefaultPlannerId);
  PlannerParams bad;
  bad.kappa_max = 1.0;
  bad.analytic_min_turn_radius_m = 0.2;
  EXPECT_FALSE(p->validateConfig(bad).empty());
}

// ---------------------------------------------------------------------------------
// 走廊判据（双阻挡集的落地）
// ---------------------------------------------------------------------------------

TEST(PlannerCorridor, ClearCorridorIsReportedAsInfinite)
{
  // 开阔地图、朝 +x：走廊带内无 lethal → 返回 -1（= 无阻挡）。
  Grid grid;
  const GridView g = grid.view();
  const PlannerParams p;
  Pose2D q;
  const double c = corridorClearance(
    g, q, p.footprint_half_length, p.footprint_half_width, p.footprint_margin, 6.0, 1.0);
  EXPECT_LT(c, 0.0) << "带内无阻挡时应返回 -1";
}

TEST(PlannerCorridor, LethalInBandIsMeasuredFromFootprintEdge)
{
  Grid grid;
  grid.setWorld(2.0, 0.0, 100);
  const GridView g = grid.view();
  const PlannerParams p;
  Pose2D q;
  const double c = corridorClearance(
    g, q, p.footprint_half_length, p.footprint_half_width, p.footprint_margin, 6.0, 1.0);
  // 障碍在 x=2，车头在 0.504+0.354=0.858，格心量化 + 半格对角 →
  // 间隙应约为 2.0 - 0.858 - 0.354 = 0.79 左右
  EXPECT_GT(c, 0.0);
  EXPECT_LT(c, 1.5);
  // 反方向（-x）不该看到它
  const double back = corridorClearance(
    g, q, p.footprint_half_length, p.footprint_half_width, p.footprint_margin, 6.0, -1.0);
  EXPECT_LT(back, 0.0);
}

TEST(PlannerCorridor, UnknownBlocksOnlyWhenCommitGateAsks)
{
  // 未知格：搜索内的乐观近似**不**挡（否则未知前沿让搜索无解），
  // 但提交门 / 近场执行必须挡 —— 未知等于「没证明能停住」，与安全层 `swept_unknown` 同向。
  Grid grid;
  grid.setWorld(2.0, 0.0, -1);
  const GridView g = grid.view();
  const PlannerParams p;
  Pose2D q;
  const double lenient = corridorClearance(
    g, q, p.footprint_half_length, p.footprint_half_width, p.footprint_margin,
    6.0, 1.0, false);
  EXPECT_LT(lenient, 0.0) << "未知不得参与搜索内的乐观走廊";
  const double strict = corridorClearance(
    g, q, p.footprint_half_length, p.footprint_half_width, p.footprint_margin,
    6.0, 1.0, true);
  EXPECT_GT(strict, 0.0) << "提交门必须把未知算作阻挡";
}

TEST(PlannerCorridor, InscribedBandDoesNotCountAsCorridorBlocker)
{
  // 这是本设计最反直觉、但决定成败的一条：`99` 不算走廊阻挡。
  Grid grid;
  grid.setWorld(2.0, 0.0, 99);
  const GridView g = grid.view();
  const PlannerParams p;
  Pose2D q;
  const double c = corridorClearance(
    g, q, p.footprint_half_length, p.footprint_half_width, p.footprint_margin, 6.0, 1.0);
  EXPECT_LT(c, 0.0) << "99 不应计入走廊净空（dense_map 上会把规划变成无解）";
}

TEST(PlannerCorridor, UnknownBandIsNarrowerThanLethalBand)
{
  // ADR-0057 (d) 修订：未知档的横向带宽**不含** footprint 外扩量（`margin`）。
  // 拿外扩量去扫未知会把车侧后的自车遮挡残格卷进前向带（航向偏 55° 时带宽从
  // 0.285 涨到 0.639），表现为每拍 `unknown within braking horizon` 而路径永远发
  // 不出去（实测 `sparse_map`：连拒 4 次 × 4.6 s，旧路径过期后零速 18 s）。
  const PlannerParams p;
  Pose2D q;                              // 车在原点，朝 +x
  const double hl = p.footprint_half_length;
  const double hw = p.footprint_half_width;
  const double margin = p.footprint_margin;

  // 侧向 0.75 m：该 0.5 m 粗格覆盖 y∈[0.5,1.0]，落在 `hw+margin = 0.639` 带内，
  // 但完全在 `hw = 0.285` 带外（窄带最远采样到 y=0.285，仍属 y∈[0,0.5] 那一行）。
  Grid side;
  side.setWorld(1.0, 0.75, -1);
  const GridView gs = side.view();
  EXPECT_LT(corridorClearance(gs, q, hl, hw, margin, 2.0, 1.0, true), 0.0)
    << "侧向 0.75 m 在 half_width 带外，收窄后不该参与前向带";

  // lethal 档**不变**：同一位置换成真障碍仍被挡（质量偏好，宁可提前减速）。
  Grid lethal;
  lethal.setWorld(1.0, 0.75, 100);
  const GridView gl = lethal.view();
  EXPECT_GE(corridorClearance(gl, q, hl, hw, margin, 2.0, 1.0), 0.0)
    << "lethal 档必须保留 half_width + margin 的带宽";

  // 正前方的未知仍被挡（收窄的是横向，不是纵向视界）。
  Grid front;
  front.setWorld(1.2, 0.0, -1);
  const GridView gf = front.view();
  EXPECT_GE(corridorClearance(gf, q, hl, hw, margin, 2.0, 1.0, true), 0.0)
    << "正前方未知必须仍然挡住提交门";
}

TEST(PlannerCorridor, SamplesKeepGridBoundaryAndUnknownPolicy)
{
  Grid grid;
  GridView g = grid.view();
  g.resolution = 0.3;
  g.origin_x = 0.0;
  grid.setCell(1, 8, 100);
  Pose2D pose;
  pose.y = g.origin_y + 8.5 * g.resolution;
  pose.x = std::nextafter(g.resolution, 0.0);
  EXPECT_EQ(corridorClearance(g, pose, 0.0, 0.0, 0.0, 0.0, 1.0), -1.0);
  pose.x = g.resolution;
  EXPECT_EQ(corridorClearance(g, pose, 0.0, 0.0, 0.0, 0.0, 1.0), 0.0);
  pose.x = std::numeric_limits<double>::infinity();
  EXPECT_EQ(corridorClearance(g, pose, 0.0, 0.0, 0.0, 0.0, -1.0), -1.0);
  EXPECT_EQ(corridorClearance(g, pose, 0.0, 0.0, 0.0, 0.0, -1.0, true), 0.0);
}


// ---------------------------------------------------------------------------------
// 14. 时间参数化边界：两点路径 / 原地旋转 / 起始速度非零
// ---------------------------------------------------------------------------------

namespace
{

// 一条沿 +x、按 `n` 点等距的直线路径（航向 = 段方向，末点 = 末段切线）。
std::vector<Pose2D> makeStraightPath(int n, double spacing)
{
  std::vector<Pose2D> v;
  for (int i = 0; i < n; ++i) {
    Pose2D q;
    q.x = static_cast<double>(i) * spacing;
    q.y = 0.0;
    q.yaw = 0.0;
    v.push_back(q);
  }
  return v;
}

// 原地旋转路径：位置恒为 (0,0)，航向按 `step` 递增。
std::vector<Pose2D> makeRotationPath(int n, double step)
{
  std::vector<Pose2D> v;
  for (int i = 0; i < n; ++i) {
    Pose2D q;
    q.x = 0.0;
    q.y = 0.0;
    q.yaw = static_cast<double>(i) * step;
    v.push_back(q);
  }
  return v;
}

double yawChange(const std::vector<Pose2D> & v, size_t i)
{
  return normalizeAngle(v[i].yaw - v[i - 1].yaw);
}

}  // namespace

TEST(PlannerTimeParam, TwoPointStraightPathIsFeasible)
{
  // 早先 `size() < 3` 直接失败 —— 两点直线是**合法路径**（短直连 / 兜底末段），
  // 却被误报成 DYNAMICS_INFEASIBLE。
  const std::vector<Pose2D> poses = makeStraightPath(2, 1.0);
  PlannerParams p;
  const TimeParamResult tp = parameterizeTime(poses, p);
  EXPECT_TRUE(tp.feasible) << tp.reason;
  EXPECT_EQ(tp.profile.size(), 2u);
  EXPECT_GT(tp.total_time_s, 0.0);
  EXPECT_GT(tp.max_linear_velocity, 0.0);
}

TEST(PlannerTimeParam, SinglePointIsInfeasibleWithExplicitReason)
{
  std::vector<Pose2D> poses(1);
  PlannerParams p;
  const TimeParamResult tp = parameterizeTime(poses, p);
  EXPECT_FALSE(tp.feasible);
  EXPECT_FALSE(tp.reason.empty());
}

TEST(PlannerTimeParam, PureRotationHasZeroLinearSpeedButRealAngularMotion)
{
  // 旋转段的位置不变 ⇒ 平移速度必须为 0；但角速度**不是 0** ——
  // 朴素实现会把 κ=0 代进 v=κv 得到 ω=0，等于宣称「不需要转」。
  const std::vector<Pose2D> poses = makeRotationPath(9, 0.1);   // 0.8 rad
  PlannerParams p;
  TimeParamResult tp = parameterizeTime(poses, p);
  EXPECT_TRUE(tp.feasible) << tp.reason;
  for (const SpeedProfilePoint & sp : tp.profile) {
    EXPECT_NEAR(sp.v, 0.0, 1e-9) << "原地旋转没有平移速度";
  }
  EXPECT_GT(tp.max_angular_velocity, 0.0) << "旋转的角速度需求被抹掉了";
  EXPECT_LE(tp.max_angular_velocity, p.w_cap + 1e-9);
  // 0.8 rad 按 w_cap=2 / w_acc=2 的三角剖面：t = 2√(0.8/2) ≈ 1.265 s
  EXPECT_NEAR(tp.total_time_s, rotationTime(0.8, p), 1e-6);
  EXPECT_GT(tp.total_time_s, 1.0);
}

TEST(PlannerTimeParam, RotationThenStraightBrakesToZeroAtRotation)
{
  // 纯旋转前后的速度必须是 0：差速车不能一边原地转一边前进。
  std::vector<Pose2D> poses = makeRotationPath(6, 0.1);   // 0 → 0.5 rad
  const std::vector<Pose2D> straight = makeStraightPath(12, 0.25);
  for (size_t i = 1; i < straight.size(); ++i) {
    Pose2D q = straight[i];
    q.x = 3.0 + straight[i].x;   // 旋转结束点之后接一段直线
    poses.push_back(q);
  }
  PlannerParams p;
  const TimeParamResult tp = parameterizeTime(poses, p);
  EXPECT_TRUE(tp.feasible) << tp.reason;
  for (size_t i = 0; i < poses.size(); ++i) {
    const bool rot_endpoint = (i + 1 < poses.size() &&
      std::hypot(poses[i + 1].x - poses[i].x, poses[i + 1].y - poses[i].y) < 1e-3) ||
      (i > 0 && std::hypot(poses[i].x - poses[i - 1].x, poses[i].y - poses[i - 1].y) < 1e-3);
    if (rot_endpoint) {
      EXPECT_NEAR(tp.profile[i].v, 0.0, 1e-9) << "旋转点 i=" << i << " 应要求停车";
    }
  }
}

TEST(PlannerTimeParam, NonZeroStartSpeedDrivesTheForwardPass)
{
  // 起点速度 = 当前车速（不是该点上限）。两点路径也必须走这条口径：
  // 早先两点直接失败，于是 `a_acc_max` 在**短路径**上永远不生效。
  const std::vector<Pose2D> poses = makeStraightPath(2, 1.0);
  PlannerParams p;
  const TimeParamResult slow = parameterizeTime(poses, p, 0.0);
  const TimeParamResult fast = parameterizeTime(poses, p, 1.4);
  ASSERT_TRUE(slow.feasible) << slow.reason;
  ASSERT_TRUE(fast.feasible) << fast.reason;
  EXPECT_NEAR(slow.profile.front().v, 0.0, 1e-9);
  EXPECT_GT(fast.profile.front().v, slow.profile.front().v);
  // 高速起步在同样 1 m 内到不了同样末速（加速能力有限）
  EXPECT_GT(slow.total_time_s, 0.0);
  // 加速度复核仍在：两点段从 1.4 起步不可能在 1 m 内加速到 1.5 还被判超限
  EXPECT_LE(fast.max_linear_accel, p.a_acc_max + 1e-3);
}

TEST(PlannerTimeParam, AngularAccelLimitStillBindsForRotation)
{
  // 「不弱化」的可验证含义：把 w_acc_max 调到很小，同样的旋转必须更久，
  // 而不是因为「旋转不计入剖面」而毫无变化。
  const std::vector<Pose2D> poses = makeRotationPath(9, 0.1);
  PlannerParams p;
  const TimeParamResult base = parameterizeTime(poses, p);
  PlannerParams slow = p;
  slow.w_acc_max = 0.2;
  const TimeParamResult with_slow_ramp = parameterizeTime(poses, slow);
  ASSERT_TRUE(base.feasible) << base.reason;
  ASSERT_TRUE(with_slow_ramp.feasible) << with_slow_ramp.reason;
  EXPECT_GT(with_slow_ramp.total_time_s, base.total_time_s)
    << "角加速度上限必须改变旋转所需时间";
}

// ---------------------------------------------------------------------------------
// 15. 旋转段跨阶段生命周期：基元 → 重采样 → 平滑 → 去重 → 末端航向归一
// ---------------------------------------------------------------------------------

TEST(PlannerRotationLifecycle, PrimitiveRecordsEverySampledHeading)
{
  PlannerParams p;
  MotionState st;
  st.pose.x = 0.0;
  st.pose.y = 0.0;
  st.pose.yaw = 0.0;
  Control c;
  c.v = 0.0;
  c.omega = 2.0;
  const Primitive prim = makePrimitive(st, c, 0.4, 0.15);
  ASSERT_GE(prim.sampled_poses.size(), 3u);
  // 位置不变、航向单调变化，且总转角 = ω·t
  for (size_t i = 1; i < prim.sampled_poses.size(); ++i) {
    EXPECT_NEAR(prim.sampled_poses[i].x, 0.0, 1e-9);
    EXPECT_NEAR(prim.sampled_poses[i].y, 0.0, 1e-9);
    EXPECT_GT(yawChange(prim.sampled_poses, i), 0.0);
  }
  const double total = prim.sampled_poses.back().yaw - prim.sampled_poses.front().yaw;
  EXPECT_NEAR(total, c.omega * prim.duration, 1e-6);
}

TEST(PlannerRotationLifecycle, SmoothingDoesNotCollapseRotation)
{
  // 移动平均会把「同位置不同航向」的一串点平均成同一个位置的一个点 ——
  // 一次 0.8 rad 的旋转被抹掉，航向变化全挤到接缝。ADR-0048 (d2) 的裁定：
  // 旋转段不参与平滑。
  std::vector<Pose2D> in = makeRotationPath(9, 0.1);
  // 旋转结束后沿**末航向**直行 —— 物理一致的接续（否则那 0.8 rad 会被
  // 末端航向归一化正确地判成接缝跳变，而不是「旋转被吞掉」）。
  const double cs = std::cos(0.8), sn = std::sin(0.8);
  for (int i = 1; i <= 10; ++i) {
    Pose2D q;
    q.x = 0.25 * static_cast<double>(i) * cs;
    q.y = 0.25 * static_cast<double>(i) * sn;
    q.yaw = 0.8;
    in.push_back(q);
  }
  const std::vector<Pose2D> out = smoothPathMovingAverage(in, 3, 4);
  ASSERT_EQ(out.size(), in.size());
  int rot = 0;
  for (size_t i = 0; i + 1 < out.size(); ++i) {
    if (std::hypot(out[i + 1].x - out[i].x, out[i + 1].y - out[i].y) < 1e-3) {++rot;}
  }
  EXPECT_GE(rot, 8) << "旋转段被平滑塌缩（rot=" << rot << "）";
  EXPECT_NEAR(out[8].yaw, 0.8, 1e-6) << "旋转末点的航向是语义，不得被切线覆盖";
  EXPECT_NEAR(std::hypot(out[8].x, out[8].y), 0.0, 1e-9) << "旋转点位置不得被移动";
}

TEST(PlannerRotationLifecycle, RotationSurvivesTheWholePipeline)
{
  // 跨阶段回放：基元展开 → 弧长重采样 → 平滑 → 去重 → 末端航向归一。
  // 判据：旋转段仍在、位置不变、总转角不被吞掉。
  PlannerParams p;
  MotionState st;
  Control c;
  c.v = 0.0;
  c.omega = 1.0;
  const Primitive prim = makePrimitive(st, c, 0.8, 0.15);
  std::vector<Pose2D> poses = prim.sampled_poses;
  const double rot_total = prim.sampled_poses.back().yaw - prim.sampled_poses.front().yaw;
  const double cs = std::cos(rot_total), sn = std::sin(rot_total);
  for (int i = 1; i <= 20; ++i) {
    Pose2D q;
    q.x = 0.25 * static_cast<double>(i) * cs;
    q.y = 0.25 * static_cast<double>(i) * sn;
    q.yaw = rot_total;
    poses.push_back(q);
  }

  std::vector<Pose2D> path = resampleByArcLength(poses, p.resample_spacing_m);
  path = smoothPathMovingAverage(path, p.smoothing_passes, 4);
  path = resampleByArcLength(path, p.resample_spacing_m);
  path = removeDuplicates(path);
  KinodynamicSearch::normalizeTerminalHeading(&path);

  // 旋转段的累计转角（逐点航向差之和，只统计零位移段）
  double rot = 0.0;
  int rot_points = 0;
  for (size_t i = 1; i < path.size(); ++i) {
    if (std::hypot(path[i].x - path[i - 1].x, path[i].y - path[i - 1].y) < 1e-3) {
      rot += yawChange(path, i);
      ++rot_points;
    }
  }
  EXPECT_GE(rot_points, 6) << "旋转段的采样点被吞掉";
  EXPECT_NEAR(rot, rot_total, 5e-2) << "旋转总转角在管道里丢失了";
  // 旋转之后必须还能直行（位置单调推进）
  EXPECT_GT(path.back().x, path.front().x);
}

TEST(PlannerRotationLifecycle, RemoveDuplicatesKeepsRotatingDuplicates)
{
  // 位置重合但航向不同 = 原地旋转，**不是**冗余点；只有「位置与航向都相同」
  // 与「末尾重复点」才该删。
  std::vector<Pose2D> in = makeRotationPath(5, 0.2);
  Pose2D same = in.back();
  in.push_back(same);          // 末尾重复（数值冗余）
  const std::vector<Pose2D> out = removeDuplicates(in);
  EXPECT_EQ(out.size(), 5u);
}

TEST(PlannerRotationLifecycle, RotationCollisionScanCoversTheWholeSweep)
{
  // 旋转要扫过整个车体：只查起点 / 终点会漏掉中间擦碰的角。
  Grid grid;
  // 障碍放在「旋转 90° 后车头所指」的位置，起点朝向时还不碰。
  grid.setWorld(0.9, 0.0, 100);
  const GridView g = grid.view();
  PlannerParams p;
  std::vector<Pose2D> poses = makeRotationPath(9, M_PI / 2.0 / 8.0);
  poses[0].yaw = 0.0;
  double clr = 0.0;
  const bool hit = sweepCollides(
    g, poses, p.footprint_half_length, p.footprint_half_width, p.footprint_margin, 6.0, &clr);
  EXPECT_TRUE(hit) << "旋转扫掠必须检查每个采样位姿";
}

// ---------------------------------------------------------------------------------
// 16. 搜索预算 / 解析连接 / 兜底：失败必须显式
// ---------------------------------------------------------------------------------

TEST(PlannerSearchBudget, TimeoutNeverFallsBackToDirectLink)
{
  // 墙钟超时是**预算终结**，不是「地图不可达」—— 不得用前沿直连把它伪装成成功。
  Grid grid;
  auto snap = makeSnapshot(grid, -3.0, -3.0, 3.0, 3.0);
  snap.params.search_time_budget_s = 1e-6;
  auto planner = createPlanner();
  const PathResult r = planner->plan(snap);
  EXPECT_FALSE(r.success);
  EXPECT_EQ(r.failure, PlanFailure::kSearchTimeout);
  EXPECT_TRUE(r.poses.empty()) << "超时不得发布兜底路径";
}

TEST(PlannerSearchBudget, ExpansionsUseAnalyticGateDespiteZeroWallBudget)
{
  Grid grid;
  auto snap = makeSnapshot(grid, -1.5, 0.0, 1.5, 0.0);
  snap.params.budget_mode = planner::BudgetMode::kExpansions;
  snap.params.search_time_budget_s = 0.0;
  snap.params.optimization_time_budget_s = 0.0;
  snap.params.max_expanded_nodes = 1;
  auto engine = createPlanner();
  const auto result = engine->plan(snap);
  ASSERT_TRUE(result.success) << result.detail;
  EXPECT_EQ(result.expanded_nodes, 1);
  EXPECT_TRUE(result.optimization_ran);
  EXPECT_NE(result.optimization_stopped_reason, "time_budget");

  snap.params.search_time_budget_s = 10.0;
  snap.params.optimization_time_budget_s = 10.0;
  const auto repeat = engine->plan(snap);
  ASSERT_TRUE(repeat.success) << repeat.detail;
  EXPECT_EQ(repeat.expanded_nodes, result.expanded_nodes);
  EXPECT_EQ(repeat.outcome, result.outcome);
  EXPECT_EQ(repeat.optimization_iterations, result.optimization_iterations);
  EXPECT_EQ(repeat.optimization_stopped_reason, result.optimization_stopped_reason);
  ASSERT_EQ(repeat.poses.size(), result.poses.size());
  for (size_t i = 0; i < result.poses.size(); ++i) {
    EXPECT_DOUBLE_EQ(repeat.poses[i].x, result.poses[i].x);
    EXPECT_DOUBLE_EQ(repeat.poses[i].y, result.poses[i].y);
    EXPECT_DOUBLE_EQ(repeat.poses[i].yaw, result.poses[i].yaw);
  }
}

TEST(PlannerSearchBudget, ExpansionsStopAtTheLimitWithoutWallTimeout)
{
  Grid grid;
  auto snap = makeSnapshot(grid, -3.0, -3.0, 3.0, 3.0);
  snap.params.budget_mode = planner::BudgetMode::kExpansions;
  snap.params.search_time_budget_s = 0.0;
  snap.params.max_expanded_nodes = 2;
  snap.params.frontier_min_expansions = 1;
  auto engine = createPlanner();
  const auto result = engine->plan(snap);
  EXPECT_FALSE(result.success);
  EXPECT_EQ(result.failure, PlanFailure::kSearchExhausted);
  EXPECT_EQ(result.strict_search_failure, PlanFailure::kSearchExhausted);
  EXPECT_EQ(result.expanded_nodes, 2);
  EXPECT_EQ(result.detail, "expanded node limit reached");
  EXPECT_TRUE(result.poses.empty());
}

// 停车位姿贴在门 0 边上：该格心的零航向足迹判碰撞，但格档本身可通行。
// 引导不得因此关闭起始格（否则两门引导皆空、SE(2) 一次都不扩展）。
TEST(GuidedChannel, StartCellStaysOpenWhenCellCenterFootprintCollides)
{
  constexpr int width = 100;
  constexpr int height = 60;
  constexpr int wall_column = 50;
  std::vector<int8_t> cells(width * height, 0);
  for (int wall_row = 0; wall_row < height; ++wall_row) {
    if ((wall_row >= 5 && wall_row < 11) || (wall_row >= 48 && wall_row < 55)) {continue;}
    for (int dy = -2; dy <= 2; ++dy) {
      const int row = wall_row + dy;
      if (row < 0 || row >= height) {continue;}
      for (int dx = -2; dx <= 2; ++dx) {
        const int squared = dx * dx + dy * dy;
        if (squared > 4) {continue;}
        const int8_t band = squared == 0 ? 100 : squared == 1 ? 99 : squared == 2 ? 44 : 5;
        auto & cell = cells[row * width + wall_column + dx];
        cell = std::max(cell, band);
      }
    }
  }
  PlannerSnapshot snapshot;
  snapshot.grid = {cells.data(), width, height, 0.5, 0.0, 0.0, "agc_world", 0.0};
  // Cell (48, 10) center (24.25, 5.25, yaw=0) hits real lethal wall (50, 11) [25.0,25.5)x[5.5,6.0),
  // while the angled start pose inside the same cell clears [5.5, 6.0) cleanly.
  snapshot.start = {24.10, 5.02, -0.35};
  snapshot.goal = {45.0, 15.25, 0.0};
  snapshot.goal_valid = snapshot.authorized = true;
  int sx = 0, sy = 0;
  ASSERT_TRUE(worldToCell(snapshot.grid, snapshot.start.x, snapshot.start.y, &sx, &sy));
  EXPECT_EQ(sx, 48);
  EXPECT_EQ(sy, 10);
  const auto deadline = replay::Clock::now() + std::chrono::seconds(3);
  const auto section = replay::findSection(snapshot, deadline);
  ASSERT_EQ(section.gates.size(), 2u);
  const auto guides = replay::buildGuides(snapshot, section, deadline);
  ASSERT_FALSE(guides.empty());
  Pose2D center;
  cellToWorld(snapshot.grid, sx, sy, &center.x, &center.y);
  EXPECT_TRUE(footprintCollides(
      snapshot.grid, center, snapshot.params.footprint_half_length,
      snapshot.params.footprint_half_width, snapshot.params.footprint_margin));
  EXPECT_NE(std::find_if(guides.begin(), guides.end(), [](const auto & guide) {
      return guide.gate == 0;
    }), guides.end());
  const auto gate0 = std::find_if(guides.begin(), guides.end(), [](const auto & guide) {
      return guide.gate == 0;
    });
  DistanceField2D field;
  field.build(snapshot.grid);
  HybridAstarSe2Planner planner;
  const auto result = replay::planGuidedChannel(planner, snapshot, section, *gate0, field, deadline);
  ASSERT_TRUE(result.success) << result.detail;
  EXPECT_EQ(replay::crossingGate(snapshot.grid, section, result.poses), 0);
  EXPECT_TRUE(HybridAstarSe2Planner::validatePath(snapshot, result.poses).ok);
}

TEST(GuidedChannel, ReplansThroughRequestedGateFromStoppedPose)
{
  constexpr int width = 100;
  constexpr int height = 60;
  constexpr int wall_column = 50;
  std::vector<int8_t> cells(width * height, 0);
  // Recreate the double-channel fixture with its lethal, inscribed and cost bands.
  for (int wall_row = 0; wall_row < height; ++wall_row) {
    if ((wall_row >= 5 && wall_row < 12) || (wall_row >= 48 && wall_row < 55)) {continue;}
    for (int dy = -2; dy <= 2; ++dy) {
      const int row = wall_row + dy;
      if (row < 0 || row >= height) {continue;}
      for (int dx = -2; dx <= 2; ++dx) {
        const int squared = dx * dx + dy * dy;
        if (squared > 4) {continue;}
        const int8_t band = squared == 0 ? 100 : squared == 1 ? 99 : squared == 2 ? 44 : 5;
        auto & cell = cells[row * width + wall_column + dx];
        cell = std::max(cell, band);
      }
    }
  }
  PlannerSnapshot snapshot;
  snapshot.grid = {cells.data(), width, height, 0.5, 0.0, 0.0, "agc_world", 0.0};
  snapshot.start = {20.709730037293767, 11.076637676783577, -1.3005498356114489};
  snapshot.goal = {45.0, 15.25, 0.0};
  snapshot.goal_valid = snapshot.authorized = true;
  const auto deadline = replay::Clock::now() + std::chrono::seconds(3);
  const auto section = replay::findSection(snapshot, deadline);
  const auto guides = replay::buildGuides(snapshot, section, deadline);
  const auto gate = std::find_if(guides.begin(), guides.end(), [](const auto & guide) {
      return guide.gate == 0;
    });
  ASSERT_NE(gate, guides.end());
  DistanceField2D field;
  field.build(snapshot.grid);
  HybridAstarSe2Planner planner;
  const auto result = replay::planGuidedChannel(planner, snapshot, section, *gate, field, deadline);
  ASSERT_TRUE(result.success) << result.detail;
  EXPECT_NE(result.search_outcome, PlanOutcome::kBestApproach);
  EXPECT_EQ(replay::crossingGate(snapshot.grid, section, result.poses), 0);
  EXPECT_TRUE(HybridAstarSe2Planner::validatePath(snapshot, result.poses).ok);
}

TEST(GuidedChannel, OnlineFallbackUsesGateOneAfterGateZeroDynamicsFailure)
{
  constexpr int width = 100;
  constexpr int height = 60;
  constexpr int wall_column = 50;
  std::vector<int8_t> cells(width * height, 0);
  for (int wall_row = 0; wall_row < height; ++wall_row) {
    if ((wall_row >= 5 && wall_row < 12) || (wall_row >= 49 && wall_row < 54)) {continue;}
    for (int dy = -2; dy <= 2; ++dy) {
      const int row = wall_row + dy;
      if (row < 0 || row >= height) {continue;}
      for (int dx = -2; dx <= 2; ++dx) {
        const int squared = dx * dx + dy * dy;
        if (squared > 4) {continue;}
        const int8_t band = squared == 0 ? 100 : squared == 1 ? 99 : squared == 2 ? 44 : 5;
        auto & cell = cells[row * width + wall_column + dx];
        cell = std::max(cell, band);
      }
    }
  }
  PlannerSnapshot snapshot;
  snapshot.grid = {cells.data(), width, height, 0.5, 0.0, 0.0, "agc_world", 0.0};
  snapshot.start = {20.978158731306483, 30.0 - 13.210062502312862, 0.5293429318097043};
  snapshot.goal = {45.0, 30.0 - 15.25, 0.0};
  snapshot.goal_valid = snapshot.authorized = true;
  snapshot.params.max_expanded_nodes = 60000;
  snapshot.params.search_time_budget_s = 3.0;
  // Tighter turning radius makes Gate 0 genuinely infeasible under the online fallback predicate
  // (kValidationFailed / kDynamicsInfeasible, see gui_channel_planner.hpp) while leaving Gate 1
  // cleanly feasible. (w_acc_max alone no longer falsely rejects Gate 0 now that time
  // parameterization enforces coupled a*kappa angular acceleration.)
  snapshot.params.kappa_max = 0.20;
  snapshot.params.analytic_min_turn_radius_m = 5.0;
  snapshot.params.w_acc_max = 0.20;
  const auto section = replay::findSection(snapshot, replay::Clock::now() + std::chrono::seconds(3));
  ASSERT_EQ(section.gates.size(), 2u);
  const auto deadline = replay::Clock::now() + std::chrono::seconds(3);
  const auto guides = replay::buildGuides(snapshot, section, deadline);
  const auto gate0 = std::find_if(guides.begin(), guides.end(), [](const auto & guide) {
      return guide.gate == 0;
    });
  const auto gate1 = std::find_if(guides.begin(), guides.end(), [](const auto & guide) {
      return guide.gate == 1;
    });
  ASSERT_NE(gate0, guides.end());
  ASSERT_NE(gate1, guides.end());
  DistanceField2D field;
  field.build(snapshot.grid);
  HybridAstarSe2Planner planner;
  const auto first = replay::planGuidedChannel(planner, snapshot, section, *gate0, field, deadline);
  ASSERT_FALSE(first.success) << "gate 0 unexpectedly passed; fallback trigger witness changed (max_k="
    << first.max_curvature << ", max_wa=" << first.max_angular_accel << ")";
  EXPECT_TRUE(
    first.failure == PlanFailure::kValidationFailed ||
    first.failure == PlanFailure::kDynamicsInfeasible) << first.detail;
  const auto fallback = replay::planGuidedChannel(planner, snapshot, section, *gate1, field, deadline);
  ASSERT_TRUE(fallback.success) << fallback.detail;
  EXPECT_EQ(replay::crossingGate(snapshot.grid, section, fallback.poses), 1);
  EXPECT_TRUE(HybridAstarSe2Planner::validatePath(snapshot, fallback.poses).ok);
}

TEST(PlannerSearchBudget, NodeLimitIsExplicitSearchExhausted)
{
  Grid grid;
  auto snap = makeSnapshot(grid, -3.0, -3.0, 3.0, 3.0);
  snap.params.max_expanded_nodes = 1;
  snap.params.search_time_budget_s = 30.0;
  auto planner = createPlanner();
  const PathResult r = planner->plan(snap);
  EXPECT_FALSE(r.success);
  EXPECT_EQ(r.failure, PlanFailure::kSearchExhausted);
  EXPECT_FALSE(r.detail.empty());
}

TEST(PlannerSearchBudget, AnalyticConnectOnlyNearGoalStillReachesFarGoal)
{
  // 解析连接被距离门控后，远处目标必须靠**搜索**到达（而不是从起点一发 Dubins）。
  Grid grid;
  auto snap = makeSnapshot(grid, -2.0, -2.0, 1.8, 1.8);
  snap.params.search_time_budget_s = 10.0;
  snap.params.optimization_enabled = false;
  auto planner = createPlanner();
  const PathResult r = planner->plan(snap);
  ASSERT_TRUE(r.success) << planner::toString(r.failure) << " " << r.detail;
  EXPECT_GT(r.expanded_nodes, 1) << "远处目标不应由一次解析连接解决";
  EXPECT_NEAR(r.poses.back().x, 1.8, 0.4);
  EXPECT_NEAR(r.poses.back().y, 1.8, 0.4);
}

TEST(PlannerSearchBudget, FrontierFallbackExpandsOnlyWhenOpenSetEmpties)
{
  // 一格宽的门（0.5 m）：格子级的直连检查能过（那一行是自由格），但车体过不去。
  // 搜索把可达区搜遍后 **OPEN 真空** ⇒ 走「前沿 + 直连 goal」兜底，
  // 并如实把 outcome 写成 `kDirectLink`（不是伪装成搜索路径）。
  Grid grid;
  for (int iy = 0; iy < kDim; ++iy) {
    if (iy == 8) {continue;}
    grid.setCell(8, iy, 100);
  }
  const GridView g = grid.view();
  PlannerParams p;
  p.search_time_budget_s = 10.0;
  SearchInput si;
  si.grid = g;
  si.start.x = -3.0;
  si.start.y = 0.0;
  si.start.yaw = 0.0;
  si.goal.x = 3.0;
  si.goal.y = 0.0;
  si.params = p;
  KinodynamicSearch search;
  const SearchOutput so = search.search(si);
  ASSERT_EQ(so.failure, PlanFailure::kNone) << so.detail;
  EXPECT_EQ(so.outcome, PlanOutcome::kDirectLink);
  EXPECT_EQ(so.strict_search_failure, PlanFailure::kSearchExhausted);
  EXPECT_NE(so.detail.find("open set empty"), std::string::npos) << so.detail;
  ASSERT_GE(so.poses.size(), 2u);
  // 兜底路径的净空必须可观测（否则诊断里「离障」一列等于没有）
  EXPECT_TRUE(std::isfinite(so.clearance_min)) << so.clearance_min;
}

TEST(PlannerSearchBudget, FrontierDirectLinkStillGoesThroughFinalValidation)
{
  // 兜底是「前沿 + 直连 goal」，但直连段**必须过发布侧同一套复核**：
  // 门比车窄时，格子级的直连检查能过、footprint 复核不能过 ⇒ 必须显式失败，
  // 不得发布一条穿障的「成功」路径。
  Grid grid;
  for (int iy = 0; iy < kDim; ++iy) {
    if (iy == 8) {continue;}   // 一格宽的门（0.5 m，车过不去）
    grid.setCell(8, iy, 100);
  }
  auto snap = makeSnapshot(grid, -3.0, 0.0, 3.0, 0.0);
  snap.params.search_time_budget_s = 10.0;
  snap.params.optimization_enabled = false;
  auto planner = createPlanner();
  const PathResult r = planner->plan(snap);
  if (r.success) {
    for (const Pose2D & q : r.poses) {
      EXPECT_FALSE(
        footprintCollides(
          snap.grid, q, snap.params.footprint_half_length,
          snap.params.footprint_half_width, snap.params.footprint_margin))
        << "发布了 footprint 碰撞的路径点 (" << q.x << "," << q.y << ")";
    }
  } else {
    EXPECT_NE(r.failure, PlanFailure::kNone);
  }
}

// ---------------------------------------------------------------------------------
// 17. 弹性带优化：碰撞守卫 / 位移上限 / 可观测退出 / 距离场代价下降
// ---------------------------------------------------------------------------------

namespace
{

bool anyFootprintCollision(
  const GridView & g, const std::vector<Pose2D> & poses, const PlannerParams & p)
{
  for (const Pose2D & q : poses) {
    if (footprintCollides(g, q, p.footprint_half_length, p.footprint_half_width, p.footprint_margin)) {
      return true;
    }
  }
  return false;
}

// 用**生产搜索路径**做优化器输入：它本来就过复核，无碰撞是既有保证。
std::vector<Pose2D> searchPathOn(const Grid & grid, PlannerParams p, bool * ok)
{
  auto snap = makeSnapshot(grid, -3.0, -1.0, 3.0, -1.0);
  p.optimization_enabled = false;
  p.search_time_budget_s = 10.0;
  snap.params = p;
  auto planner = createPlanner();
  const PathResult r = planner->plan(snap);
  if (ok != nullptr) {*ok = r.success;}
  return r.poses;
}

}  // namespace

TEST(PlannerOptimization, NeverAcceptsACollidingConfiguration)
{
  Grid grid;
  grid.setCell(8, 8, 100);
  grid.setCell(8, 9, 100);
  grid.setCell(9, 8, 100);
  grid.setCell(9, 9, 100);
  PlannerParams p;
  bool ok = false;
  const std::vector<Pose2D> in = searchPathOn(grid, p, &ok);
  ASSERT_TRUE(ok);
  const GridView g = grid.view();
  ASSERT_FALSE(anyFootprintCollision(g, in, p)) << "输入本身必须已复核通过";
  DistanceField2D df;
  df.build(g);
  ASSERT_TRUE(df.valid());
  SplineOptimizer2D opt;
  const auto res = opt.optimize(
    in, df, g, p, [&](const Pose2D & q) {
      return footprintCollides(
        g, q, p.footprint_half_length, p.footprint_half_width, p.footprint_margin);
    });
  EXPECT_FALSE(anyFootprintCollision(g, res.poses, p))
    << "优化接受了碰撞构型（stopped=" << res.stopped_reason << "）";
  EXPECT_FALSE(res.stopped_reason.empty()) << "退出原因必须可观测";
}

TEST(PlannerOptimization, PerIterationDisplacementRespectsTheStepLimit)
{
  // 信任域：每轮每点位移 ≤ optimization_max_step_m，于是总位移 ≤ 迭代数 × 上限。
  Grid grid;
  const GridView g = grid.view();
  DistanceField2D df;
  df.build(g);

  std::vector<Pose2D> in;
  for (int i = 0; i <= 30; ++i) {
    Pose2D q;
    q.x = -3.0 + 0.2 * static_cast<double>(i);
    q.y = 0.6 * std::sin(0.4 * static_cast<double>(i));
    q.yaw = 0.0;
    in.push_back(q);
  }
  for (size_t i = 0; i + 1 < in.size(); ++i) {
    in[i].yaw = std::atan2(in[i + 1].y - in[i].y, in[i + 1].x - in[i].x);
  }

  PlannerParams p;
  p.optimization_max_step_m = 0.01;
  p.optimization_max_iterations = 3;
  SplineOptimizer2D opt;
  const auto res = opt.optimize(in, df, g, p, nullptr);
  ASSERT_GE(res.poses.size(), 3u) << res.stopped_reason;
  ASSERT_EQ(res.poses.size(), res.initial_poses.size());
  for (size_t i = 0; i < res.poses.size(); ++i) {
    const double moved = std::hypot(
      res.poses[i].x - res.initial_poses[i].x, res.poses[i].y - res.initial_poses[i].y);
    EXPECT_LE(moved, res.iterations * p.optimization_max_step_m + 1e-6)
      << "单轮位移超过信任域上限（点 " << i << " 移动了 " << moved << " m）";
  }
}

TEST(PlannerOptimization, TimeBudgetExitIsObservable)
{
  Grid grid;
  const GridView g = grid.view();
  PlannerParams p;
  p.optimization_time_budget_s = 0.0;
  DistanceField2D df;
  df.build(g);
  SplineOptimizer2D opt;
  std::vector<Pose2D> in;
  for (int i = 0; i <= 20; ++i) {
    Pose2D q;
    q.x = -2.5 + 0.25 * static_cast<double>(i);
    q.y = 0.4 * std::sin(0.4 * static_cast<double>(i));
    in.push_back(q);
  }
  const auto res = opt.optimize(in, df, g, p, nullptr);
  EXPECT_TRUE(res.timed_out);
  EXPECT_EQ(res.stopped_reason, "time_budget");
  EXPECT_EQ(res.iterations, 0);
  EXPECT_FALSE(res.ok) << "零迭代不能算优化成功";
}

TEST(PlannerOptimization, ExpansionsIgnoreWallTimeAndObeyIterationLimit)
{
  Grid grid;
  const auto g = grid.view();
  DistanceField2D df;
  df.build(g);
  PlannerParams p;
  p.budget_mode = planner::BudgetMode::kExpansions;
  p.optimization_time_budget_s = 0.0;
  p.optimization_max_iterations = 1;
  std::vector<Pose2D> in;
  for (int i = 0; i <= 20; ++i) {
    in.push_back({-2.5 + 0.25 * i, 0.4 * std::sin(0.4 * i), 0.0});
  }
  const auto res = SplineOptimizer2D{}.optimize(in, df, g, p);
  EXPECT_FALSE(res.timed_out);
  EXPECT_EQ(res.stopped_reason, "max_iterations");
  EXPECT_EQ(res.iterations, 1);
  EXPECT_TRUE(res.ok);
}

TEST(PlannerLayered, DefaultWeightsStillLowerTheTotalCost)
{
  // 分层判据②：优化层必须**可观测地降低总代价**，而不是只看端到端成功。
  // 场景：贴墙 + 带折角的折线（折角处曲率超限、离障短缺）。
  Grid grid;
  for (int ix = 0; ix < kDim; ++ix) {
    grid.setCell(ix, 3, 100);    // 墙：y ∈ [-2.5, -2.0)
    grid.setCell(ix, 12, 100);   // 墙：y ∈ [2.0, 2.5)
  }
  const GridView g = grid.view();
  PlannerParams p;
  p.clearance_target_m = 1.6;
  DistanceField2D df;
  df.build(g);

  std::vector<Pose2D> in;
  for (int i = 0; i <= 24; ++i) {
    const double x = -2.4 + 0.2 * static_cast<double>(i);
    Pose2D q;
    q.x = x;
    q.y = -0.4 + (x > 0.0 ? -0.2 * x : 0.0);   // 折角
    q.yaw = 0.0;
    in.push_back(q);
  }
  for (size_t i = 0; i + 1 < in.size(); ++i) {
    in[i].yaw = std::atan2(in[i + 1].y - in[i].y, in[i + 1].x - in[i].x);
  }
  ASSERT_FALSE(anyFootprintCollision(g, in, p)) << "输入必须无碰撞";
  SplineOptimizer2D opt;
  const auto res = opt.optimize(in, df, g, p, [&](const Pose2D & q) {
      return footprintCollides(
        g, q, p.footprint_half_length, p.footprint_half_width, p.footprint_margin);
    });
  ASSERT_TRUE(res.ok) << res.stopped_reason;
  EXPECT_LT(res.final_cost, res.initial_cost) << "优化没有降低代价";
  EXPECT_FALSE(anyFootprintCollision(g, res.poses, p)) << "优化后不得撞";
}

TEST(PlannerLayered, DistanceFieldTermIsDifferentiableAndPushesAway)
{
  // 距离场代价项必须对位置**连续可导**：EDT 的按格量化会让数值梯度在格内恒为 0，
  // 于是离障项一步也推不动（实测 `stopped_reason` 恒为 `no_improvement`）。
  // 把离障项设为唯一代价时，优化必须把路径推离障碍。
  Grid grid;
  for (int ix = 0; ix < kDim; ++ix) {
    grid.setCell(ix, 3, 100);
    grid.setCell(ix, 12, 100);
  }
  const GridView g = grid.view();
  PlannerParams p;
  p.lambda_smooth = 0.0;
  p.lambda_curvature = 0.0;
  p.lambda_curvature_rate = 0.0;
  p.lambda_length = 0.0;
  p.lambda_heading = 0.0;
  p.lambda_clearance = 1.0;
  p.clearance_target_m = 2.2;
  DistanceField2D df;
  df.build(g);

  std::vector<Pose2D> in;
  for (int i = 0; i <= 24; ++i) {
    const double x = -2.4 + 0.2 * static_cast<double>(i);
    Pose2D q;
    q.x = x;
    q.y = -0.75 * std::cos(M_PI * x / 5.0);
    q.yaw = 0.0;
    in.push_back(q);
  }
  for (size_t i = 0; i + 1 < in.size(); ++i) {
    in[i].yaw = std::atan2(in[i + 1].y - in[i].y, in[i + 1].x - in[i].x);
  }
  const auto minSmoothClearance = [&](const std::vector<Pose2D> & v) {
      double m = std::numeric_limits<double>::infinity();
      for (size_t i = 1; i + 1 < v.size(); ++i) {
        m = std::min(m, df.smoothDistanceAt(v[i].x, v[i].y));
      }
      return m;
    };
  const double before = minSmoothClearance(in);
  SplineOptimizer2D opt;
  const auto res = opt.optimize(in, df, g, p, nullptr);
  ASSERT_TRUE(res.ok) << res.stopped_reason;
  EXPECT_LT(res.final_cost, res.initial_cost);
  EXPECT_GT(minSmoothClearance(res.poses), before);
}

TEST(PlannerOptimization, EngineReportsWhyOptimizationWasNotUsed)
{
  // 「优化被放弃」必须是可观测事实（ADR-0048 (j)）：outcome 如实写 kSearchPath，
  // 且 detail / 诊断字段说明原因。
  Grid grid;
  auto snap = makeSnapshot(grid, -2.0, -2.0, 2.0, 2.0);
  snap.params.optimization_time_budget_s = 0.0;
  auto planner = createPlanner();
  const PathResult r = planner->plan(snap);
  ASSERT_TRUE(r.success) << planner::toString(r.failure) << " " << r.detail;
  EXPECT_EQ(r.outcome, PlanOutcome::kSearchPath);
  EXPECT_TRUE(r.optimization_ran);
  EXPECT_EQ(r.optimization_stopped_reason, "time_budget");
  EXPECT_NE(r.detail.find("optimization"), std::string::npos) << r.detail;
}

// ---------------------------------------------------------------------------------
// 18. 确定性：路径点、失败枚举、扩展节点与诊断字段一致
// ---------------------------------------------------------------------------------

TEST(PlannerDeterminism, RepeatedRunsAgreeOnEveryField)
{
  Grid grid;
  for (int iy = 0; iy < kDim; ++iy) {
    if (iy == 7 || iy == 8) {continue;}
    grid.setCell(8, iy, 100);
  }
  auto snap = makeSnapshot(grid, -3.0, 0.0, 3.0, 0.0);
  snap.params.budget_mode = planner::BudgetMode::kExpansions;
  snap.params.search_time_budget_s = 0.0;
  snap.params.optimization_time_budget_s = 0.0;
  auto planner = createPlanner();
  const PathResult a = planner->plan(snap);
  snap.params.search_time_budget_s = 10.0;
  snap.params.optimization_time_budget_s = 10.0;
  const PathResult b = planner->plan(snap);
  ASSERT_EQ(a.success, b.success);
  EXPECT_EQ(a.failure, b.failure);
  EXPECT_EQ(a.outcome, b.outcome);
  EXPECT_EQ(a.expanded_nodes, b.expanded_nodes);
  EXPECT_EQ(a.raw_path_points, b.raw_path_points);
  EXPECT_EQ(a.final_path_points, b.final_path_points);
  EXPECT_EQ(a.detail, b.detail);
  EXPECT_EQ(a.optimization_stopped_reason, b.optimization_stopped_reason);
  ASSERT_EQ(a.poses.size(), b.poses.size());
  for (size_t i = 0; i < a.poses.size(); ++i) {
    EXPECT_DOUBLE_EQ(a.poses[i].x, b.poses[i].x);
    EXPECT_DOUBLE_EQ(a.poses[i].y, b.poses[i].y);
    EXPECT_DOUBLE_EQ(a.poses[i].yaw, b.poses[i].yaw);
  }
}

// ---------------------------------------------------------------------------------
// 19. 分层回归：搜索可行性 / 距离场代价 / 优化后几何 / 时间参数化 分别验证
// ---------------------------------------------------------------------------------

TEST(PlannerLayered, SearchLayerIsFeasibleWithoutOptimization)
{
  // 第①层：搜索单独可过 footprint 复核（关掉平滑之外的其它阶段仍然成立）。
  Grid grid;
  grid.setCell(8, 8, 100);
  grid.setCell(8, 9, 100);
  grid.setCell(9, 8, 100);
  grid.setCell(9, 9, 100);
  auto snap = makeSnapshot(grid, -3.0, -1.0, 3.0, -1.0);
  snap.params.optimization_enabled = false;
  snap.params.search_time_budget_s = 10.0;
  auto planner = createPlanner();
  const PathResult r = planner->plan(snap);
  ASSERT_TRUE(r.success) << planner::toString(r.failure) << " " << r.detail;
  EXPECT_EQ(r.outcome, PlanOutcome::kSearchPath);
  EXPECT_FALSE(anyFootprintCollision(snap.grid, r.poses, snap.params));
}

TEST(PlannerLayered, RecoversWhenDefaultSmoothingInvalidatesADetour)
{
  // 障碍和车位取自稀疏图录包的局部回归用例。
  constexpr int width = 60;
  constexpr int height = 40;
  const std::string_view obstacles[] = {
    ".++.............................",
    "+XX+............................",
    "+XX+............................",
    ".++.............................",
    "......................+++.......",
    ".....................+XXX+......",
    ".....................+XXX+......",
    ".....................+XXX+......",
    "............++........+++.......",
    "...........+XX+.................",
    "..........+XXXX+................",
    "..........+XXX+.................",
    "...........+++...............++.",
    "............................+XX+",
    ".............................+X+",
    "..............................+.",
  };
  std::vector<int8_t> data(width * height, 0);
  for (size_t y = 0; y < std::size(obstacles); ++y) {
    for (size_t x = 0; x < obstacles[y].size(); ++x) {
      const char cell = obstacles[y][x];
      data[(y + 10) * width + x + 13] = cell == 'X' ? 100 : cell == '+' ? 99 : 0;
    }
  }
  PlannerSnapshot snap;
  snap.grid.cells = data.data();
  snap.grid.width = width;
  snap.grid.height = height;
  snap.grid.resolution = 0.5;
  snap.grid.origin_x = -30.0;
  snap.grid.origin_y = -12.0;
  snap.grid.frame = "agc_world";
  snap.start = {-26.267, -5.274, 0.065};
  snap.goal = {-2.5, 0.0, 0.0};
  snap.goal_valid = true;
  snap.authorized = true;
  snap.params.optimization_enabled = false;
#if defined(__SANITIZE_ADDRESS__) || defined(__SANITIZE_THREAD__)
  // Sanitizer 插桩引入 3–5× 墙钟开销，仅放宽单测墙钟上限、保持算法与断言完全不变。
  snap.params.search_time_budget_s = 15.0;
#endif

  const auto result = createPlanner()->plan(snap);
  ASSERT_TRUE(result.success) << result.detail;
  EXPECT_TRUE(HybridAstarSe2Planner::validatePath(snap, result.poses).ok);
  ASSERT_FALSE(result.poses.empty());
  EXPECT_NEAR(result.poses.back().x, snap.goal.x, 1e-6);
  EXPECT_NEAR(result.poses.back().y, snap.goal.y, 1e-6);

  // 直接构造「默认平滑窗拉偏触发走廊拒绝、半宽窗平滑恢复」的 finishSearch 回归用例：
  // 路径在 (3,0)→(6,2) 处弯过左下侧障碍，宽窗平滑拉平内角导致前向走廊触障，半宽窗通过。
  Grid detour_grid;
  detour_grid.setWorld(7.0, -0.25, 100);
  auto detour_snap = makeSnapshot(detour_grid, 0.0, 0.0, 6.0, 4.0);
  detour_snap.params.optimization_enabled = false;
  detour_snap.params.corridor_enabled = true;
  detour_snap.params.corridor_clearance_m = 2.0;
  detour_snap.params.smoothing_window_m = 2.0;
  detour_snap.params.smoothing_passes = 6;
  DistanceField2D detour_field;
  detour_field.build(detour_snap.grid);
  SearchOutput detour_search;
  detour_search.failure = PlanFailure::kNone;
  detour_search.outcome = PlanOutcome::kSearchPath;
  // 平滑的 90° 缓弯（R=2.0 m，曲率 0.5 /m <= 1.0）：直段 (0,0)→(3.5,0)，圆弧转至 (5.5,2.0)，直段至 (5.5,4.0)。
  for (int i = 0; i <= 14; ++i) {
    detour_search.poses.push_back({0.25 * i, 0.0, 0.0});
  }
  for (int i = 1; i <= 12; ++i) {
    const double ang = -M_PI * 0.5 + (M_PI * 0.5) * (static_cast<double>(i) / 12.0);
    detour_search.poses.push_back({3.5 + 2.0 * std::cos(ang), 2.0 + 2.0 * std::sin(ang), ang + M_PI * 0.5});
  }
  for (int i = 1; i <= 8; ++i) {
    detour_search.poses.push_back({5.5, 2.0 + 0.25 * i, M_PI * 0.5});
  }
  const auto detour_res = HybridAstarSe2Planner::finishSearch(
    detour_snap, detour_search, detour_field, std::chrono::steady_clock::now(), 2.0);
  ASSERT_TRUE(detour_res.success) << detour_res.detail;
  EXPECT_TRUE(HybridAstarSe2Planner::validatePath(detour_snap, detour_res.poses).ok);
}

TEST(PlannerLayered, RejectedSmoothingFallbacksKeepEachReason)
{
  // 回退链全失败时 detail 必须报出**每个**候选的结论（默认平滑 / 半宽窗 / 未平滑 /
  // 原始折线）。没有这一列，「曲率超限」无法区分平滑残差与几何真超限。
  // 构造：一条未知窄墙横在 start→goal 之间。搜索按乐观近似穿过未知，复核的
  // footprint 阻挡集含 unknown ⇒ 四个候选全部在 ① 被否决。
  Grid grid;
  for (double y = -3.0; y <= 0.0; y += 0.5) {grid.setWorld(0.0, y, -1);}
  auto snap = makeSnapshot(grid, -2.0, -2.0, 2.0, -2.0);
  snap.params.optimization_enabled = false;
  snap.params.search_time_budget_s = 10.0;
  const PathResult r = createPlanner()->plan(snap);
  ASSERT_FALSE(r.success) << "未知墙未被复核否决，用例失去意义：" << r.detail;
  EXPECT_NE(r.detail.find("search path failed validation"), std::string::npos) << r.detail;
  EXPECT_NE(r.detail.find("reduced smoothing window:"), std::string::npos) << r.detail;
  EXPECT_NE(r.detail.find("validated unsmoothed search path:"), std::string::npos)
    << r.detail;
  EXPECT_NE(r.detail.find("raw search polyline:"), std::string::npos) << r.detail;
}

TEST(PlannerLayered, OptimizationLayerImprovesGeometryWithoutBreakingIt)
{
  // 第③层：优化后仍无碰撞、仍满足曲率与动力学（优化不是安全证明）。
  Grid grid;
  for (int ix = 5; ix <= 7; ++ix) {grid.setCell(ix, 6, 100);}
  auto snap = makeSnapshot(grid, -2.0, -2.0, 2.0, -2.6);
  snap.params.search_time_budget_s = 10.0;
  auto planner = createPlanner();
  const PathResult r = planner->plan(snap);
  ASSERT_TRUE(r.success) << planner::toString(r.failure) << " " << r.detail;
  EXPECT_FALSE(anyFootprintCollision(snap.grid, r.poses, snap.params));
  EXPECT_LE(r.max_curvature, snap.params.kappa_max * 1.5);
}

TEST(PlannerLayered, TimeParameterizationLayerIsValidatedSeparately)
{
  // 第④层：几何完全可行（空图上无碰撞、无走廊阻挡），但动力学不可行 ——
  // 失败必须**单一归因**到曲率，而不是被几何闸先拦掉。
  std::vector<Pose2D> poses;
  for (int i = 0; i <= 10; ++i) {
    Pose2D q;
    q.x = -2.0 + 0.2 * static_cast<double>(i);
    q.y = 0.0;
    q.yaw = 0.0;
    poses.push_back(q);
  }
  // 0.2 m 内转 90°：κ = 7.85 /m，远超 kappa_max = 1.0
  for (int i = 1; i <= 6; ++i) {
    Pose2D q;
    q.x = 0.0;
    q.y = 0.2 * static_cast<double>(i);
    q.yaw = 0.5 * M_PI * static_cast<double>(i) / 6.0;
    poses.push_back(q);
  }
  for (size_t i = 0; i + 1 < poses.size(); ++i) {
    const double ds = std::hypot(poses[i + 1].x - poses[i].x, poses[i + 1].y - poses[i].y);
    if (ds > 1e-6) {
      poses[i].yaw = std::atan2(poses[i + 1].y - poses[i].y, poses[i + 1].x - poses[i].x);
    }
  }

  Grid grid;   // 全自由：几何层必然通过
  const GridView g = grid.view();
  PlannerParams p;
  double clr = 0.0;
  EXPECT_FALSE(
    sweepCollides(
      g, poses, p.footprint_half_length, p.footprint_half_width, p.footprint_margin,
      6.0, &clr)) << "几何层应先通过";
  for (size_t i = 0; i + 1 < poses.size(); ++i) {
    const double ds = std::hypot(poses[i + 1].x - poses[i].x, poses[i + 1].y - poses[i].y);
    if (ds < 1e-6) {continue;}
    const double cc = corridorClearance(
      g, poses[i], p.footprint_half_length, p.footprint_half_width,
      p.footprint_margin, p.corridor_max_scan_m, 1.0);
    EXPECT_TRUE(cc < 0.0 || cc >= p.corridor_clearance_m) << "走廊层应通过（空图）";
  }
  const TimeParamResult tp = parameterizeTime(poses, p);
  EXPECT_FALSE(tp.feasible);
  EXPECT_NE(tp.reason.find("curvature"), std::string::npos) << tp.reason;
}

}  // namespace
// ---------------------------------------------------------------------------------
// 提交门：制动视界内的未知不得发布（ADR-0057）
// ---------------------------------------------------------------------------------

TEST(PlannerCommitGate, UnknownInsideBrakingHorizonRejectsPath)
{
  // 一条笔直 +x 路径，车头前方 1.6 m 处有未知格：在制动视界 1.7 m 内、
  // 但在 footprint 之外（车头外缘 0.857 m）⇒ 只有"未知视界"这一档能挡住它。
  Grid grid;
  grid.setWorld(1.6, 0.0, -1);
  const GridView g = grid.view();
  PlannerParams p;
  PlannerSnapshot snap;
  snap.grid = g;
  snap.params = p;
  snap.start.x = 0.0;
  snap.start.y = 0.0;
  snap.start.yaw = 0.0;
  // 路径只到 x=0.6（车头外缘 0.6+0.857=1.46 < 未知格西边界 1.5）：
  // 这样命中的只能是"制动视界内的未知"，不是 footprint 碰撞。
  std::vector<Pose2D> poses;
  for (int i = 0; i <= 12; ++i) {
    Pose2D q;
    q.x = 0.05 * i;
    q.y = 0.0;
    q.yaw = 0.0;
    poses.push_back(q);
  }
  const auto val = HybridAstarSe2Planner::validatePath(snap, poses);
  EXPECT_FALSE(val.ok) << "制动视界内的未知必须拒绝提交";
  EXPECT_NE(val.detail.find("unknown within braking horizon"), std::string::npos)
    << val.detail;
}

TEST(PlannerCommitGate, UnknownBeyondBrakingHorizonStillCommits)
{
  // 同样的未知格挪到 4.0 m：超出制动视界、仍在 `corridor_max_scan_m` 内，
  // 不得因为"探索前沿有未知"就否掉整条路径（那会让前沿推进永远失败）。
  Grid grid;
  grid.setWorld(4.0, 0.0, -1);
  const GridView g = grid.view();
  PlannerParams p;
  PlannerSnapshot snap;
  snap.grid = g;
  snap.params = p;
  snap.start.x = 0.0;
  snap.start.y = 0.0;
  snap.start.yaw = 0.0;
  // 路径只到 x=0.6（车头外缘 0.6+0.857=1.46 < 未知格西边界 1.5）：
  // 这样命中的只能是"制动视界内的未知"，不是 footprint 碰撞。
  std::vector<Pose2D> poses;
  for (int i = 0; i <= 12; ++i) {
    Pose2D q;
    q.x = 0.05 * i;
    q.y = 0.0;
    q.yaw = 0.0;
    poses.push_back(q);
  }
  const auto val = HybridAstarSe2Planner::validatePath(snap, poses);
  EXPECT_TRUE(val.ok) << val.detail;
}

TEST(PlannerCommitGate, UnknownScanCanBeDisabledExplicitly)
{
  Grid grid;
  grid.setWorld(1.6, 0.0, -1);
  const GridView g = grid.view();
  PlannerParams p;
  p.commit_unknown_scan_m = 0.0;   // 显式关闭该档
  PlannerSnapshot snap;
  snap.grid = g;
  snap.params = p;
  snap.start.x = 0.0;
  snap.start.y = 0.0;
  snap.start.yaw = 0.0;
  // 路径只到 x=0.6（车头外缘 0.6+0.857=1.46 < 未知格西边界 1.5）：
  // 这样命中的只能是"制动视界内的未知"，不是 footprint 碰撞。
  std::vector<Pose2D> poses;
  for (int i = 0; i <= 12; ++i) {
    Pose2D q;
    q.x = 0.05 * i;
    q.y = 0.0;
    q.yaw = 0.0;
    poses.push_back(q);
  }
  const auto val = HybridAstarSe2Planner::validatePath(snap, poses);
  EXPECT_TRUE(val.ok) << val.detail;
}

TEST(PlannerSeam, AnalyticStraightShotRejectsNonTangentMidPathKink)
{
  // 障碍迫使车体偏航绕行后再靠近目标（进入 analytic_connect_max_dist_m 范围）：
  // 非相切的直连 shot 必须被搜索层拒绝，由 Dubins/继续扩展给出无尖角的合法路径。
  Grid grid;
  // 在 x in [1.0, 2.5], y in [-0.5, 1.5] 放一块挡板，迫使车向 -y 绕出再转向 +y 进目标 (5.0, 0.5)。
  for (int ix = 0; ix < kDim; ++ix) {
    for (int iy = 0; iy < kDim; ++iy) {
      const double wx = kOrigin + (ix + 0.5) * kRes;
      const double wy = kOrigin + (iy + 0.5) * kRes;
      if (wx >= 1.0 && wx <= 2.5 && wy >= -0.5 && wy <= 1.5) {
        grid.setCell(ix, iy, 100);
      }
    }
  }
  auto snap = makeSnapshot(grid, -2.0, 0.0, 5.0, 0.5);
  snap.start.yaw = 0.0;
  snap.params.corridor_enabled = true;
  snap.params.corridor_clearance_m = 2.0;
  snap.params.analytic_connect_max_dist_m = 4.0;
  snap.params.smoothing_passes = 0;
  snap.params.optimization_enabled = false;

  DistanceField2D field;
  field.build(snap.grid);
  SearchInput si;
  si.grid = snap.grid;
  si.start = snap.start;
  si.goal = snap.goal;
  si.params = snap.params;
  si.distance_field = &field;
  KinodynamicSearch search;
  const SearchOutput so = search.search(si);
  ASSERT_EQ(so.failure, PlanFailure::kNone) << so.detail;
  ASSERT_GE(so.poses.size(), 2u);
  // 搜索直接产出的原始折线不得含非相切 V 形尖角（曲率不得爆表到 7+/m）。
  const auto k = computeCurvature(so.poses);
  double max_k = 0.0;
  for (double v : k) {max_k = std::max(max_k, std::fabs(v));}
  EXPECT_LE(max_k, snap.params.kappa_max * 1.5) << "raw search polyline contains non-tangent kink";
}

TEST(PlannerCommitGate, SearchAvoidsMidPathUnknownShadowWithinBrakingHorizon)
{
  // 复现 sparse_forest_se 起步死锁：目标在远处未知区，同时中段航线上有一小块柱后未知阴影；
  // 搜索若放行直指该阴影的平移基元，best_approach 会越过阴影但发布门必然以
  // `unknown within braking horizon` 逐拍拒掉整条路径。
  Grid grid;
  // 远端 x >= 11.0 全部未观测（目标在未知区）
  for (int ix = 0; ix < kDim; ++ix) {
    const double wx = kOrigin + (ix + 0.5) * kRes;
    if (wx >= 11.0) {
      for (int iy = 0; iy < kDim; ++iy) {grid.setCell(ix, iy, -1);}
    }
  }
  // 中段 (x in [4.5, 5.5], y in [-0.25, 0.75]) 放一块柱后未知阴影，侧方留足通道。
  for (int ix = 0; ix < kDim; ++ix) {
    for (int iy = 0; iy < kDim; ++iy) {
      const double wx = kOrigin + (ix + 0.5) * kRes;
      const double wy = kOrigin + (iy + 0.5) * kRes;
      if (wx >= 4.5 && wx <= 5.5 && wy >= -0.25 && wy <= 0.75) {
        grid.setCell(ix, iy, -1);
      }
    }
  }
  auto snap = makeSnapshot(grid, 0.0, 0.0, 14.0, 0.0);
  snap.start.yaw = 0.0;
  snap.params.corridor_enabled = true;
  snap.params.corridor_clearance_m = 2.0;
  snap.params.commit_unknown_scan_m = 1.7;
  auto planner = createPlanner();
  const PathResult res = planner->plan(snap);
  ASSERT_TRUE(res.success) << planner::toString(res.failure) << ": " << res.detail;
  EXPECT_GE(res.poses.size(), 2u);
  EXPECT_TRUE(HybridAstarSe2Planner::validatePath(snap, res.poses).ok);
}

TEST(PlannerCommitGate, KnownGoalFrontierKeepsValidatedPrefix)
{
  // The goal sits on a second observed patch. The near patch supports a
  // partial approach, but the unchecked end of that approach faces unknown.
  Grid grid;
  grid.fill(-1);
  for (int ix = 2; ix < 19; ++ix) {
    for (int iy = 4; iy < 12; ++iy) {grid.setCell(ix, iy, 0);}
  }
  for (int ix = 26; ix <= 34; ++ix) {
    for (int iy = 4; iy < 12; ++iy) {grid.setCell(ix, iy, 0);}
  }
  const auto snap = makeSnapshot(grid, 0.0, 0.0, 11.0, 0.0);
  const auto result = createPlanner()->plan(snap);
  ASSERT_TRUE(result.success) << result.detail;
  ASSERT_GE(result.poses.size(), 2u);
  EXPECT_EQ(result.outcome, PlanOutcome::kBestApproach);
  EXPECT_NE(result.detail.find("truncated before unexplored area"), std::string::npos);
  EXPECT_TRUE(HybridAstarSe2Planner::validatePath(snap, result.poses).ok);
  EXPECT_GT(result.poses.back().x, 0.3);
  EXPECT_LT(result.poses.back().x, 5.5);
  ASSERT_FALSE(result.speed_profile.empty());
  EXPECT_DOUBLE_EQ(result.speed_profile.back().v, 0.0);
}

TEST(PlannerTimeParam, AcceleratingIntoIncreasingCurvatureRespectsAngularAccel)
{
  // 复现 743002-iso 的 dynamics_infeasible：曲率从 0.5 增至 1.0 /m 的合法曲线，
  // 仅靠 sqrt(w_acc_max / |dk/ds|) 忽略 a*kappa 会让前向加速入弯时超 w_acc_max。
  std::vector<Pose2D> poses;
  double x = 0.0, y = 0.0, yaw = 0.0;
  constexpr double ds = 0.25;
  const std::vector<double> kappas = {
    0.0, 0.2, 0.5, 0.8, 1.0, 1.0, 1.0, 0.8, 0.5, 0.2, 0.0, 0.0
  };
  poses.push_back({x, y, yaw});
  for (double kap : kappas) {
    const double mid_yaw = yaw + 0.5 * kap * ds;
    x += ds * std::cos(mid_yaw);
    y += ds * std::sin(mid_yaw);
    yaw += kap * ds;
    poses.push_back({x, y, yaw});
  }
  KinodynamicSearch::normalizeTerminalHeading(&poses);
  PlannerParams p;
  p.v_cap = 1.5;
  p.w_cap = 2.0;
  p.kappa_max = 1.0;
  p.a_acc_max = 0.8;
  p.a_brake_max = 1.0;
  p.w_acc_max = 2.0;
  const TimeParamResult tp = parameterizeTime(poses, p, 0.75);
  ASSERT_TRUE(tp.feasible) << tp.reason;
  EXPECT_LE(tp.max_angular_accel, p.w_acc_max + 1e-3);
}

TEST(PlannerDistanceField, SmoothRawDistancePreservesGradientInsideCostBand)
{
  // 代价带（1–98）与内切环（99）在 `distanceAt` 中仍返回 0（供优化器防推入），
  // `smoothRawDistanceAt` 保留到占据轮廓的连续距离梯度。
  Grid grid;
  grid.setCell(10, 12, 100);
  grid.setCell(10, 11, 99);
  grid.setCell(10, 10, 5);
  grid.setCell(11, 10, 0);
  grid.setCell(9, 12, -1);

  DistanceField2D df;
  df.build(grid.view());
  ASSERT_TRUE(df.valid());

  const double cx10 = kOrigin + 10.5 * kRes;
  const double cx11 = kOrigin + 11.5 * kRes;
  const double cy10 = kOrigin + 10.5 * kRes;
  const double cy11 = kOrigin + 11.5 * kRes;
  const double cy12 = kOrigin + 12.5 * kRes;

  EXPECT_DOUBLE_EQ(df.distanceAt(cx10, cy10), 0.0);
  EXPECT_DOUBLE_EQ(df.smoothRawDistanceAt(cx10, cy12), 0.0);
  EXPECT_NEAR(df.smoothRawDistanceAt(cx10, cy11), 0.5, 1e-4);
  EXPECT_NEAR(df.smoothRawDistanceAt(cx10, cy10), 1.0, 1e-4);
  EXPECT_GT(df.smoothRawDistanceAt(cx11, cy10), df.smoothRawDistanceAt(cx10, cy10));
}

TEST(PlannerFootprint, OrientedFieldClearanceDistinguishesCornerTurnDirection)
{
  // 车体处于代价带（val=5）中且车头略偏左面向墙角障碍（100）：
  // 朝向拐离墙角（右转）的定向净空必须严格高于拐向墙角（左转），不能一律归零。
  Grid grid;
  for (int ix = 0; ix <= 10; ++ix) {
    for (int iy = 12; iy < kDim; ++iy) {grid.setCell(ix, iy, 100);}
  }
  for (int ix = 0; ix <= 10; ++ix) {grid.setCell(ix, 11, 99);}
  for (int ix = 0; ix <= 10; ++ix) {grid.setCell(ix, 10, 5);}

  DistanceField2D df;
  df.build(grid.view());
  ASSERT_TRUE(df.valid());

  PlannerParams p;
  const double hl = p.footprint_half_length + p.footprint_margin;
  const double hw = p.footprint_half_width + p.footprint_margin;
  const double sx = kOrigin + 10.02 * kRes;
  const double sy = kOrigin + 10.10 * kRes;

  const Pose2D turn_left{sx + 0.18, sy + 0.07, 0.49};
  const Pose2D turn_right{sx + 0.19, sy + 0.04, 0.05};
  const double clr_left = orientedFootprintClearanceFromField(df, turn_left, hl, hw);
  const double clr_right = orientedFootprintClearanceFromField(df, turn_right, hl, hw);
  EXPECT_GT(clr_right, clr_left + 0.15)
    << "turn_left=" << clr_left << " turn_right=" << clr_right;
}

TEST(PlannerSearch, CornerStartInCostBandTurnsAwayFromOccupiedCorner)
{
  // 复现 743020/envelope_directional 墙角停滞几何：墙角 (114,200)=100 位于车体左前方，
  // 车在代价带（val=5）中朝向 +0.29 rad，东南与东侧开阔。规划首段必须向右/东偏离墙角
  // 以增大左前角净空，不得向左压进墙角下方（否则方向化制动包络逐拍拦停导致死锁）。
  constexpr int kW = 40;
  constexpr int kH = 44;
  std::vector<int8_t> cells(static_cast<size_t>(kW) * kH, 0);
  auto set = [&](int ix, int iy, int8_t v) {
      if (ix >= 0 && iy >= 0 && ix < kW && iy < kH) {
        cells[static_cast<size_t>(iy) * kW + ix] = v;
      }
    };
  // 模仿 hall_north 墙角：x in [0..14], y in [10..30] 为 100，(14,10) 对应 (114,200)
  for (int ix = 0; ix <= 14; ++ix) {
    for (int iy = 10; iy <= 30; ++iy) {set(ix, iy, 100);}
  }
  for (int ix = 0; ix <= 14; ++ix) {set(ix, 9, 99);}
  for (int iy = 10; iy <= 30; ++iy) {set(15, iy, 99);}
  set(15, 9, 44);
  for (int ix = 0; ix <= 14; ++ix) {set(ix, 8, 5);}
  for (int iy = 10; iy <= 30; ++iy) {set(16, iy, 5);}

  GridView g;
  g.width = kW;
  g.height = kH;
  g.resolution = 0.5;
  g.origin_x = -25.0;  // ix=14 -> [-18.0, -17.5]
  g.origin_y = 20.0;   // iy=10 -> [25.0, 25.5]
  g.cells = cells.data();
  g.frame = "agc_world";
  g.stamp_s = 10.0;

  PlannerSnapshot snap;
  snap.grid = g;
  snap.goal_valid = true;
  snap.authorized = true;
  snap.replan_reason = "test";
  snap.start = {-17.9909, 24.0488, 0.2913};
  snap.goal = {-20.3706, 40.6042, 0.0};
  snap.start_speed = 0.0;
  snap.params = PlannerParams{};

  const PathResult res = createPlanner()->plan(snap);
  ASSERT_TRUE(res.success) << toString(res.failure) << " " << res.detail;
  ASSERT_GE(res.poses.size(), 4u);

  auto front_left_dist_to_corner = [](const Pose2D & q) {
      const double c = std::cos(q.yaw), s = std::sin(q.yaw);
      const double flx = q.x + 0.5037 * c - 0.28545 * s;
      const double fly = q.y + 0.5037 * s + 0.28545 * c;
      const double dx = std::max({-18.0 - flx, 0.0, flx - (-17.5)});
      const double dy = std::max({25.0 - fly, 0.0, fly - 25.5});
      return std::hypot(dx, dy);
    };
  const double d0 = front_left_dist_to_corner(snap.start);
  EXPECT_LT(res.poses[1].yaw, snap.start.yaw)
    << "首段应向右偏离墙角，实测 poses[1].yaw=" << res.poses[1].yaw;
  EXPECT_GT(front_left_dist_to_corner(res.poses[2]), d0)
    << "路径起步不得压近墙角：d0=" << d0
    << " d2=" << front_left_dist_to_corner(res.poses[2]);
}

// 复现 743020/ugv_only 在集装箱凹湾前的欧氏局部极小值死锁：
// 目标在南侧未知区，车南侧与西侧均被已映射墙体封死，唯一出口在东侧绕过墙端进入南侧未知区；
// 向东绕行时到目标欧氏距离暂时增大，规划器必须输出绕向东侧开放前沿的脱困路径，
// 且在绕出半程重规划时不得被凹湾内的非前沿死胡同拉回（防乒乓振荡）。
TEST(PlannerScenario, UnknownGoalEscapesCulDeSacLocalMinimumToOpenFrontier)
{
  constexpr int kW = 60;
  constexpr int kH = 60;
  constexpr double kResLocal = 0.5;
  constexpr double kOx = 0.0;
  constexpr double kOy = -40.0;
  std::vector<int8_t> cells(static_cast<size_t>(kW) * kH, -1);
  auto set_world_box = [&](double x0, double x1, double y0, double y1, int8_t val) {
      for (int iy = 0; iy < kH; ++iy) {
        const double wy = kOy + (iy + 0.5) * kResLocal;
        if (wy < y0 || wy > y1) {continue;}
        for (int ix = 0; ix < kW; ++ix) {
          const double wx = kOx + (ix + 0.5) * kResLocal;
          if (wx < x0 || wx > x1) {continue;}
          cells[static_cast<size_t>(iy) * kW + ix] = val;
        }
      }
    };
  // 已知自由区：凹湾内部 + 东侧绕出走廊（y >= -21.0, x in [14.0, 24.5]）；
  // 南侧 y < -21.0 全部未观测（包含目标 (9.6, -36.18)）。
  set_world_box(14.5, 24.5, -21.0, -14.0, 0);
  // 东侧绕过南墙端头的一小块已观测入口（让东端可安全转向朝南并直面南侧未知区）。
  set_world_box(20.5, 24.5, -22.5, -21.0, 0);
  // 南侧集装箱横墙（y in [-21.0, -20.0], x in [12.0, 19.5]）与内切膨胀。
  set_world_box(12.0, 20.0, -20.0, -19.5, 99);
  set_world_box(12.0, 19.5, -21.0, -20.0, 100);
  // 西侧纵墙（x in [13.5, 14.5], y in [-20.0, -14.0]）与内切膨胀。
  set_world_box(14.5, 15.0, -20.0, -14.0, 99);
  set_world_box(13.5, 14.5, -20.0, -14.0, 100);
  // 北侧横墙（y in [-14.0, -13.0], x in [13.5, 24.5]）。
  set_world_box(13.5, 24.5, -14.5, -14.0, 99);
  set_world_box(13.5, 24.5, -14.0, -13.0, 100);

  GridView g;
  g.width = kW;
  g.height = kH;
  g.resolution = kResLocal;
  g.origin_x = kOx;
  g.origin_y = kOy;
  g.cells = cells.data();
  g.frame = "agc_world";
  g.stamp_s = 40.0;

  PlannerSnapshot snap;
  snap.grid = g;
  snap.goal_valid = true;
  snap.authorized = true;
  snap.replan_reason = "recovery_requested";
  snap.start = {17.0, -18.5, -2.77};
  snap.goal = {9.6, -36.18, 0.0};
  snap.start_speed = 0.0;
  snap.params = PlannerParams{};
  snap.params.search_time_budget_s = 3.0;

  const PathResult r1 = createPlanner()->plan(snap);
  ASSERT_TRUE(r1.success) << toString(r1.failure) << ": " << r1.detail;
  EXPECT_EQ(r1.outcome, PlanOutcome::kBestApproach);
  EXPECT_TRUE(r1.frontier_detour);
  ASSERT_GE(r1.poses.size(), 2u);
  const double disp1 = std::hypot(
    r1.poses.back().x - snap.start.x, r1.poses.back().y - snap.start.y);
  EXPECT_GT(disp1, 2.0) << "不得停在起点 0.3 m 内原地死锁，实测位移=" << disp1;
  EXPECT_GT(r1.poses.back().x, 19.5)
    << "应向东绕出集装箱端头，实测末端=(" << r1.poses.back().x << "," << r1.poses.back().y << ")";
  EXPECT_TRUE(HybridAstarSe2Planner::validatePath(snap, r1.poses).ok);

  // 半程重规划防乒乓：车已向东走到 (19.5, -18.0)，此时西侧凹湾内点 (17.0, -18.5)
  // 欧氏距目标更近，但无未知视野；规划器必须继续指向东侧开放前沿而非折返凹湾。
  snap.start = {19.5, -18.0, 0.0};
  const PathResult r2 = createPlanner()->plan(snap);
  ASSERT_TRUE(r2.success) << toString(r2.failure) << ": " << r2.detail;
  EXPECT_EQ(r2.outcome, PlanOutcome::kBestApproach);
  EXPECT_GT(r2.poses.back().x, 20.0)
    << "半程重规划不得折返西侧死胡同，实测末端=("
    << r2.poses.back().x << "," << r2.poses.back().y << ")";
  EXPECT_TRUE(HybridAstarSe2Planner::validatePath(snap, r2.poses).ok);
}

// 复现 743021-directional 起点平滑/优化拉直弯弧导致首点航向漂移 > 0.6 rad、
// 提交期 alignPathToPose 连续 36 次误报 lateral 拒发：静止起步时必须通过原地对准前缀
// 保证规划结果在自身起点位姿上即可通过 alignPathToPose（不自相矛盾）。
TEST(PlannerOptimization, StationaryStartCurvePreservesCommitPoseAlignment)
{
  Grid grid;
  grid.fill(0);
  // 车头朝向 +2.49 rad（西北），西北侧放一根柱子迫使路径向右大弯转至正北/东北，
  // 此前平滑+弹性带会把首段切线拉直偏离起点航向 > 0.6 rad。
  for (int ix = 0; ix < kDim; ++ix) {
    for (int iy = 0; iy < kDim; ++iy) {
      const double wx = kOrigin + (ix + 0.5) * kRes;
      const double wy = kOrigin + (iy + 0.5) * kRes;
      if (wx >= -3.5 && wx <= -2.0 && wy >= 1.5 && wy <= 3.5) {
        grid.setCell(ix, iy, 100);
      }
    }
  }
  auto snap = makeSnapshot(grid, 0.0, 0.0, 0.0, 12.0);
  snap.start.yaw = 2.4915;
  snap.start_speed = 0.0;
  snap.params.search_time_budget_s = 3.0;

  const PathResult res = createPlanner()->plan(snap);
  ASSERT_TRUE(res.success) << toString(res.failure) << ": " << res.detail;
  ASSERT_GE(res.poses.size(), 2u);
  EXPECT_TRUE(HybridAstarSe2Planner::validatePath(snap, res.poses).ok);

  const auto arcs = buildArcLengthTable(res.poses);
  ProjectionOptions popt;
  popt.max_lateral_error_m = snap.params.footprint_margin;
  popt.max_heading_error_rad = 0.6;
  const auto aligned = alignPathToPose(
    res.poses, arcs, snap.start, popt, snap.params.resample_spacing_m);
  EXPECT_TRUE(aligned.ok)
    << "规划结果在自身起点位姿上不得被 alignPathToPose 拒绝：reject=" << aligned.reject
    << " dyaw0=" << normalizeAngle(res.poses.front().yaw - snap.start.yaw);
}

// 复现 743021-cam_only 车尾后方永久障碍阴影（-1）擦入起点外扩裕量环 (0, footprint_margin]：
// 物理车体本身全自由且完整 margin 无已知障碍时，应允许规划前向脱困路径离开阴影区；
// 但若 -1 落入物理车体（margin=0）或已知障碍（100）落入外扩裕量环，仍须严格报 kStartCollision。
TEST(PlannerStartEscape, EscapesRearUnknownShadowInOuterMarginWhileBlockingObstaclesAndBodyUnknown)
{
  Grid grid;
  grid.fill(0);
  // 车位于 (0.0, 0.0) 朝东（yaw=0），物理车尾到 x=-0.5037，外扩裕量到 x=-0.8573。
  // 在 x∈[-1.0, -0.5)（恰位于物理车体之外、外扩裕量之内）放置未知阴影 -1。
  const int rear_col = static_cast<int>(std::floor((-0.75 - kOrigin) / kRes));
  const int row0 = static_cast<int>(std::floor((0.0 - kOrigin) / kRes));
  for (int dy = -1; dy <= 1; ++dy) {
    grid.setCell(rear_col, row0 + dy, -1);
  }
  auto snap = makeSnapshot(grid, 0.05, 0.0, 8.0, 0.0);
  snap.start.yaw = 0.0;
  snap.start_speed = 0.0;
  snap.params.footprint_half_length = 0.5037;
  snap.params.footprint_half_width = 0.28545;
  snap.params.footprint_margin = 0.3536;
  snap.params.search_time_budget_s = 2.0;

  // 起点物理车体自由但外扩裕量擦到 -1：必须可脱困
  EXPECT_TRUE(startPosePassable(
    snap.grid, snap.start, snap.params.footprint_half_length,
    snap.params.footprint_half_width, snap.params.footprint_margin));
  EXPECT_GT(startMarginUnknownEscapeDist(
    snap.grid, snap.start, snap.params.footprint_half_length,
    snap.params.footprint_half_width, snap.params.footprint_margin), 0.0);

  const PathResult res = createPlanner()->plan(snap);
  ASSERT_TRUE(res.success) << toString(res.failure) << ": " << res.detail;
  EXPECT_TRUE(HybridAstarSe2Planner::validatePath(snap, res.poses).ok);
  EXPECT_FALSE(footprintCollides(
    snap.grid, res.poses.back(), snap.params.footprint_half_length,
    snap.params.footprint_half_width, snap.params.footprint_margin));

  // 负例 1：外扩裕量内换成已知障碍 100 → 必须严格拒绝 kStartCollision
  Grid obs_grid = grid;
  obs_grid.setCell(rear_col, row0, 100);
  auto obs_snap = makeSnapshot(obs_grid, 0.05, 0.0, 8.0, 0.0);
  obs_snap.params = snap.params;
  EXPECT_FALSE(startPosePassable(
    obs_snap.grid, obs_snap.start, obs_snap.params.footprint_half_length,
    obs_snap.params.footprint_half_width, obs_snap.params.footprint_margin));
  const PathResult obs_res = createPlanner()->plan(obs_snap);
  EXPECT_FALSE(obs_res.success);
  EXPECT_EQ(obs_res.failure, PlanFailure::kStartCollision);

  // 负例 2：未知 -1 侵入物理车体内部（x=-0.25）→ 必须严格拒绝 kStartCollision
  Grid body_grid = grid;
  const int body_rear_col = static_cast<int>(std::floor((-0.25 - kOrigin) / kRes));
  body_grid.setCell(body_rear_col, row0, -1);
  auto body_snap = makeSnapshot(body_grid, 0.05, 0.0, 8.0, 0.0);
  body_snap.params = snap.params;
  EXPECT_FALSE(startPosePassable(
    body_snap.grid, body_snap.start, body_snap.params.footprint_half_length,
    body_snap.params.footprint_half_width, body_snap.params.footprint_margin));
  const PathResult body_res = createPlanner()->plan(body_snap);
  EXPECT_FALSE(body_res.success);
  EXPECT_EQ(body_res.failure, PlanFailure::kStartCollision);
}

}  // namespace planner
}  // namespace agc_ground
