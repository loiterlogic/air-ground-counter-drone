// 目标改选与到位判定的纯逻辑测试（ADR-0048 的目标改选一节）。
// 钉住两条判据：候选必须离自车超过到位容差；唯一候选在车脚下 → 按已到位。
#include <cmath>
#include <vector>

#include <gtest/gtest.h>

#include "agc_ground/goal_projection.hpp"
#include "agc_ground/planner_types.hpp"

namespace
{

using agc_ground::planner::GoalProjection;
using agc_ground::planner::GridView;
using agc_ground::planner::PlannerParams;
using agc_ground::planner::Pose2D;
using agc_ground::planner::projectGoalToPassable;

constexpr int kSize = 200;          // 100 m × 100 m，0.5 m 格
constexpr double kHalf = 50.0;

class Grid
{
public:
  Grid()
  : cells_(kSize * kSize, 0)
  {
    grid_.resolution = 0.5;
    grid_.origin_x = -kHalf;
    grid_.origin_y = -kHalf;
    grid_.width = kSize;
    grid_.height = kSize;
    grid_.frame = "agc_world";
    grid_.stamp_s = 0.0;
    grid_.cells = cells_.data();
  }

  void fill(int value)
  {
    for (auto & c : cells_) {c = static_cast<int8_t>(value);}
  }

  void freeBox(double x0, double x1, double y0, double y1)
  {
    for (int j = 0; j < kSize; ++j) {
      for (int i = 0; i < kSize; ++i) {
        const double x = -kHalf + (static_cast<double>(i) + 0.5) * 0.5;
        const double y = -kHalf + (static_cast<double>(j) + 0.5) * 0.5;
        if (x >= x0 && x <= x1 && y >= y0 && y <= y1) {cells_[j * kSize + i] = 0;}
      }
    }
  }

  void blockDisk(double cx, double cy, double radius_m, int value = 100)
  {
    for (int j = 0; j < kSize; ++j) {
      for (int i = 0; i < kSize; ++i) {
        const double x = -kHalf + (static_cast<double>(i) + 0.5) * 0.5;
        const double y = -kHalf + (static_cast<double>(j) + 0.5) * 0.5;
        if (std::hypot(x - cx, y - cy) <= radius_m) {cells_[j * kSize + i] = value;}
      }
    }
  }

  const GridView & view() const {return grid_;}

private:
  std::vector<int8_t> cells_;
  GridView grid_;
};

Pose2D pose(double x, double y)
{
  Pose2D p;
  p.x = x;
  p.y = y;
  p.yaw = 0.0;
  return p;
}

constexpr double kArrivalTol = 0.3;
constexpr double kMaxOffset = 3.0;

}  // namespace

// 可通行的 goal：逐值不变（绝大多数场景走这条）。
TEST(GoalProjection, PassableGoalIsUnchanged)
{
  Grid g;
  const auto proj = projectGoalToPassable(
    g.view(), pose(0.0, 0.0), pose(5.0, 0.0), PlannerParams{}, kMaxOffset, kArrivalTol);
  EXPECT_TRUE(proj.ok);
  EXPECT_FALSE(proj.projected);
  EXPECT_EQ(proj.pose.x, 0.0);
  EXPECT_EQ(proj.pose.y, 0.0);
}

TEST(GoalProjection, UnobservedGoalKeepsItsExplorationDirection)
{
  const auto goal = pose(4.25, 0.25);
  const auto start = pose(0.0, 0.25);
  for (const double unknown_x : {4.25, 4.75}) {
    Grid g;
    g.blockDisk(unknown_x, 0.25, 0.1, -1);
    const auto proj = projectGoalToPassable(
      g.view(), goal, start, PlannerParams{}, kMaxOffset, kArrivalTol);
    EXPECT_TRUE(proj.ok);
    EXPECT_FALSE(proj.projected);
    EXPECT_FALSE(proj.at_car);
    EXPECT_DOUBLE_EQ(proj.pose.x, goal.x);
    EXPECT_DOUBLE_EQ(proj.pose.y, goal.y);
  }

  Grid mixed;
  mixed.blockDisk(4.75, 0.25, 0.1, -1);
  mixed.blockDisk(4.25, 0.25, 0.1, 100);
  const auto blocked = projectGoalToPassable(
    mixed.view(), goal, start, PlannerParams{}, kMaxOffset, kArrivalTol);
  ASSERT_TRUE(blocked.ok);
  EXPECT_TRUE(blocked.projected);
}

// 不可通行的 goal：改选到离原目标最近、且离自车超过到位容差的候选。
TEST(GoalProjection, BlockedGoalIsProjectedAwayFromTheCar)
{
  Grid g;
  g.blockDisk(0.0, 0.0, 1.2);
  const auto proj = projectGoalToPassable(
    g.view(), pose(0.0, 0.0), pose(5.0, 0.0), PlannerParams{}, kMaxOffset, kArrivalTol);
  ASSERT_TRUE(proj.ok);
  EXPECT_TRUE(proj.projected);
  EXPECT_FALSE(proj.at_car);
  EXPECT_GT(proj.offset_m, 1.0);
  EXPECT_GT(std::hypot(proj.pose.x - 5.0, proj.pose.y - 0.0), kArrivalTol);
}

// 可通行区整个落在到位容差内（一个小房间，goal 在房间外）：按「已到位」上报。
// 这是实测场景的抽象：车开到目标旁，目标不可通行，最近的几个候选都在车脚下。
TEST(GoalProjection, OnlyCandidateAtCarIsReportedAsArrived)
{
  Grid g;
  g.fill(100);
  g.freeBox(-1.0, 1.0, -1.0, 1.0);
  const double tol = 1.5;   // 房间角点距车 1.41 m < 1.5 ⇒ 所有候选都在容差内
  const auto proj = projectGoalToPassable(
    g.view(), pose(0.0, 2.0), pose(0.0, 0.0), PlannerParams{}, kMaxOffset, tol);
  ASSERT_TRUE(proj.ok);
  EXPECT_TRUE(proj.projected);
  EXPECT_TRUE(proj.at_car);
  EXPECT_LE(std::hypot(proj.pose.x - 0.0, proj.pose.y - 0.0), tol);
}

// 投影半径内没有任何可通行点：如实失败，不外扩、不改写目标。
TEST(GoalProjection, UnreachableWithinRadiusFailsHonestly)
{
  Grid g;
  g.blockDisk(0.0, 0.0, 3.5);
  const auto proj = projectGoalToPassable(
    g.view(), pose(0.0, 0.0), pose(5.0, 0.0), PlannerParams{}, kMaxOffset, kArrivalTol);
  EXPECT_FALSE(proj.ok);
  EXPECT_EQ(proj.pose.x, 0.0);
  EXPECT_EQ(proj.pose.y, 0.0);
}

// 关闭投影（半径 0）时不得改选。
TEST(GoalProjection, ZeroRadiusDisablesProjection)
{
  Grid g;
  g.blockDisk(0.0, 0.0, 1.2);
  const auto proj = projectGoalToPassable(
    g.view(), pose(0.0, 0.0), pose(5.0, 0.0), PlannerParams{}, 0.0, kArrivalTol);
  EXPECT_TRUE(proj.ok);
  EXPECT_FALSE(proj.projected);
}

// 粘滞：已采用的改选点在后续拍**原样沿用**，不随栅格边缘翻转而换点。
//
// 病灶（实测一轮 48 s）：同一原始 goal 在 (-3.65,2.77) / (-2.21,1.47) / (-2.70,-0.98) /
// (-2.50,-1.00) 之间来回跳——原始 goal 从头没动，变的只是障碍边缘的 log-odds。
TEST(GoalProjection, AdoptedProjectionIsStickyAcrossFrames)
{
  Grid g;
  g.blockDisk(0.0, 0.0, 1.2);
  const auto fresh = projectGoalToPassable(
    g.view(), pose(0.0, 0.0), pose(5.0, 0.0), PlannerParams{}, kMaxOffset, kArrivalTol);
  ASSERT_TRUE(fresh.ok);
  ASSERT_TRUE(fresh.projected);
  ASSERT_FALSE(fresh.at_car);

  // 一个**不同于**本次扫描结果的合法改选点（更远、但仍在上限内且可通行）。
  // 它模拟"上一拍栅格给出的点"：本轮重扫本来会给出另一个点。
  Pose2D keep = pose(0.0, 2.8);
  ASSERT_GT(std::hypot(keep.x - fresh.pose.x, keep.y - fresh.pose.y), 1e-6);

  const auto kept = projectGoalToPassable(
    g.view(), pose(0.0, 0.0), pose(5.0, 0.0), PlannerParams{}, kMaxOffset, kArrivalTol, &keep);
  ASSERT_TRUE(kept.ok);
  EXPECT_TRUE(kept.projected);
  EXPECT_DOUBLE_EQ(kept.pose.x, keep.x);
  EXPECT_DOUBLE_EQ(kept.pose.y, keep.y);
  // 朝向 = **车 → 候选点**的行进方向（与搜索的收尾航向同式，不是"车头对着原目标"）。
  EXPECT_NEAR(kept.pose.yaw, std::atan2(keep.y - 0.0, keep.x - 5.0), 1e-9);
}

// 粘滞**不得**凌驾于安全性：沿用点变得不可通行时必须重新扫。
TEST(GoalProjection, StaleKeepIsRejectedWhenItBecomesBlocked)
{
  Grid g;
  g.blockDisk(0.0, 0.0, 1.2);
  const auto first = projectGoalToPassable(
    g.view(), pose(0.0, 0.0), pose(5.0, 0.0), PlannerParams{}, kMaxOffset, kArrivalTol);
  ASSERT_TRUE(first.ok);
  ASSERT_TRUE(first.projected);

  // 把那个点本身压成障碍 → 必须放弃沿用。
  Grid g2;
  g2.blockDisk(0.0, 0.0, 1.2);
  g2.blockDisk(first.pose.x, first.pose.y, 1.0);
  const auto kept = projectGoalToPassable(
    g2.view(), pose(0.0, 0.0), pose(5.0, 0.0), PlannerParams{}, kMaxOffset, kArrivalTol,
    &first.pose);
  ASSERT_TRUE(kept.ok);
  EXPECT_TRUE(kept.projected);
  EXPECT_TRUE(std::hypot(kept.pose.x - first.pose.x, kept.pose.y - first.pose.y) > 1e-9);
}

// 曲率容差是标定量：0 与 >0.5 都必须被拒绝（放大到 2 倍超限就不是「采样残差」）。
TEST(PlannerParams, CurvatureToleranceIsValidated){
  PlannerParams p;
  EXPECT_EQ(agc_ground::planner::validateParams(p), "");

  p.curvature_tolerance_frac = 0.0;
  EXPECT_NE(agc_ground::planner::validateParams(p).find("curvature_tolerance_frac"),
            std::string::npos);

  p.curvature_tolerance_frac = 0.6;
  EXPECT_NE(agc_ground::planner::validateParams(p).find("curvature_tolerance_frac"),
            std::string::npos);

  p.curvature_tolerance_frac = 0.0625;
  EXPECT_EQ(agc_ground::planner::validateParams(p), "");
}
