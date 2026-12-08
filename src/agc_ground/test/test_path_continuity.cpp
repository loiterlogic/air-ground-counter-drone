// 连续锚点纯工具单测（path_continuity）：投影 / 限界 / 锚点 / 拼接 / 桥段复核。
// 全部合成小图，不启 ROS、不启仿真。

#include <gtest/gtest.h>

#include <cmath>
#include <string>
#include <vector>

#include "agc_ground/occupancy_grid_view.hpp"
#include "agc_ground/path_continuity.hpp"
#include "agc_ground/planner_types.hpp"
#include "agc_ground/spline_optimizer_2d.hpp"

namespace agc_ground
{
namespace planner
{
namespace
{

constexpr int kDim = 16;
constexpr double kRes = 0.5;
constexpr double kOrigin = -4.0;

struct Grid
{
  std::vector<int8_t> cells =
    std::vector<int8_t>(static_cast<size_t>(kDim) * static_cast<size_t>(kDim), 0);

  void setWorld(double x, double y, int v)
  {
    const int ix = static_cast<int>(std::floor((x - kOrigin) / kRes));
    const int iy = static_cast<int>(std::floor((y - kOrigin) / kRes));
    if (ix < 0 || iy < 0 || ix >= kDim || iy >= kDim) {return;}
    cells[static_cast<size_t>(iy) * kDim + ix] = static_cast<int8_t>(v);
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
    g.stamp_s = 1.0;
    return g;
  }
};

Pose2D P(double x, double y, double yaw)
{
  Pose2D p;
  p.x = x;
  p.y = y;
  p.yaw = yaw;
  return p;
}

std::vector<Pose2D> straightPath(double x0, double y0, double x1, double y1, double step)
{
  std::vector<Pose2D> out;
  const double len = std::hypot(x1 - x0, y1 - y0);
  const double yaw = std::atan2(y1 - y0, x1 - x0);
  const int n = std::max(1, static_cast<int>(std::ceil(len / step)));
  for (int i = 0; i <= n; ++i) {
    const double t = static_cast<double>(i) / static_cast<double>(n);
    out.push_back(P(x0 + t * (x1 - x0), y0 + t * (y1 - y0), yaw));
  }
  return out;
}

// 1. 投影到**线段**：不是最近离散点；横向误差如实给出。
TEST(PathContinuity, ProjectionOnSegment)
{
  const std::vector<Pose2D> path = straightPath(0.0, 0.0, 10.0, 0.0, 1.0);
  const ArcLengthTable arcs = buildArcLengthTable(path);
  ASSERT_NEAR(arcs.length, 10.0, 1e-9);

  ProjectionOptions opt;
  opt.max_lateral_error_m = 0.35;
  opt.max_heading_error_rad = 1.2;
  PathProjection pr = projectOntoPath(path, arcs, P(2.4, 0.2, 0.0), opt);
  ASSERT_TRUE(pr.valid);
  EXPECT_NEAR(pr.s, 2.4, 1e-9);          // 线段插值：不是 2.0 或 3.0 的离散点
  EXPECT_NEAR(pr.pose_on_path.x, 2.4, 1e-9);
  EXPECT_NEAR(pr.lateral_error_m, 0.2, 1e-9);
  EXPECT_NEAR(pr.remaining_m, 7.6, 1e-9);

  // 横向超限：拒绝，且如实给出原因（不是「无候选」）。
  PathProjection far = projectOntoPath(path, arcs, P(2.4, 0.9, 0.0), opt);
  EXPECT_FALSE(far.valid);
  EXPECT_EQ(far.reject_reason, "lateral");

  // 航向反向（折返支路）：拒绝。
  PathProjection reversed = projectOntoPath(path, arcs, P(2.4, 0.0, M_PI), opt);
  EXPECT_FALSE(reversed.valid);
  EXPECT_EQ(reversed.reject_reason, "heading");
}

// 2. 限界搜索：远离上一进度的折返段不能被选成「最近点」。
TEST(PathContinuity, ProjectionBoundedWindowRejectsParallelBranch)
{
  // U 形绕行：回程车道与去程平行（航向相同），所以**航向过滤排除不了它**。
  std::vector<Pose2D> path;
  for (const Pose2D & p : straightPath(0.0, 0.0, 5.0, 0.0, 1.0)) {path.push_back(p);}
  for (const Pose2D & p : straightPath(5.0, 0.0, 5.0, 1.0, 0.5)) {path.push_back(p);}
  for (const Pose2D & p : straightPath(5.0, 1.0, 0.0, 1.0, 1.0)) {path.push_back(p);}
  for (const Pose2D & p : straightPath(0.0, 1.0, 0.0, 0.15, 0.85)) {path.push_back(p);}
  for (const Pose2D & p : straightPath(0.0, 0.15, 6.0, 0.15, 1.0)) {path.push_back(p);}
  const ArcLengthTable arcs = buildArcLengthTable(path);

  // 无界搜索：回程车道离车 0.05 m，去程 0.10 m → 选中**错误支路**（同航向，排除不了）。
  ProjectionOptions unbounded;
  unbounded.max_lateral_error_m = 0.35;
  unbounded.max_heading_error_rad = 0.2;
  const PathProjection loose = projectOntoPath(path, arcs, P(2.0, 0.1, 0.0), unbounded);
  ASSERT_TRUE(loose.valid) << loose.reject_reason;
  EXPECT_GT(loose.s, 12.0);

  // 限界到上一进度附近：选中正确支路（s≈2），不跳到回程车道。
  ProjectionOptions bounded;
  bounded.bounded = true;
  bounded.s_hint = 2.0;
  bounded.back_m = 0.5;
  bounded.forward_m = 0.5;
  bounded.max_lateral_error_m = 0.35;
  bounded.max_heading_error_rad = 0.2;
  const PathProjection br = projectOntoPath(path, arcs, P(2.0, 0.1, 0.0), bounded);
  ASSERT_TRUE(br.valid) << br.reject_reason;
  EXPECT_NEAR(br.s, 2.0, 1e-9);
  EXPECT_LT(br.lateral_error_m, 0.15);

  // 进度提示滞后（车已越过窗口）时不得把远处的段拉进来：如实按窗口报拒绝。
  ProjectionOptions stale = bounded;
  stale.s_hint = 0.2;
  stale.back_m = 0.1;
  stale.forward_m = 0.1;
  const PathProjection lag = projectOntoPath(path, arcs, P(2.0, 0.1, 0.0), stale);
  EXPECT_FALSE(lag.valid);
  EXPECT_EQ(lag.reject_reason, "lateral");
}

// 3. 锚点插值：s_anchor = s_car + ahead，位姿取切线；剩余路径不足即拒绝。
TEST(PathContinuity, AnchorInterpolationAndRemainingGate)
{
  const std::vector<Pose2D> path = straightPath(5.0, 0.0, 0.0, 3.0, 0.5);
  const ArcLengthTable arcs = buildArcLengthTable(path);

  ProjectionOptions opt;
  opt.max_heading_error_rad = 1.2;
  const PathProjection pr = projectOntoPath(path, arcs, P(3.5, 0.9, std::atan2(3.0, -5.0)), opt);
  ASSERT_TRUE(pr.valid);

  const AnchorDecision ok = selectAnchor(path, arcs, pr, 1.5, 1.0);
  ASSERT_TRUE(ok.ok) << ok.reject;
  EXPECT_NEAR(ok.s_anchor, pr.s + 1.5, 1e-9);
  EXPECT_NEAR(ok.anchor.x, path.front().x + (pr.s + 1.5) * std::cos(pr.pose_on_path.yaw), 1e-6);
  EXPECT_NEAR(ok.anchor.yaw, pr.pose_on_path.yaw, 1e-9);

  // 提前量远超剩余 → **夹紧**到「末端 - 最小余量」，仍接受（不整次丢弃锚定）。
  const AnchorDecision too_far = selectAnchor(path, arcs, pr, 100.0, 1.0);
  ASSERT_TRUE(too_far.ok) << too_far.reject;
  EXPECT_TRUE(too_far.clamped);
  EXPECT_NEAR(too_far.s_anchor, arcs.length - 1.0, 1e-9);

  // 车已经贴近末端、夹紧后连最小提前量都不够 → 如实拒绝。
  const PathProjection at_end = projectOntoPath(path, arcs, P(0.2, 2.9, std::atan2(3.0, -5.0)), opt);
  ASSERT_TRUE(at_end.valid);
  const AnchorDecision blocked = selectAnchor(path, arcs, at_end, 1.0, 1.0);
  EXPECT_FALSE(blocked.ok);
  EXPECT_EQ(blocked.reject, "remaining");
}

// 4. 未执行的原地旋转是硬屏障：锚点不得跨过它。
TEST(PathContinuity, RotationBarrierBlocksAnchor)
{
  std::vector<Pose2D> path;
  for (const Pose2D & p : straightPath(0.0, 0.0, 3.0, 0.0, 1.0)) {path.push_back(p);}
  path.back().yaw = 0.0;
  path.push_back(P(3.0, 0.0, 1.2));       // 原地旋转：位置不变、航向变
  path.push_back(P(3.0, 1.0, 1.2));
  path.push_back(P(3.0, 2.0, 1.2));
  const ArcLengthTable arcs = buildArcLengthTable(path);

  ProjectionOptions opt;
  opt.max_heading_error_rad = 0.2;
  const PathProjection pr = projectOntoPath(path, arcs, P(1.0, 0.0, 0.0), opt);
  ASSERT_TRUE(pr.valid);
  EXPECT_NEAR(pr.s, 1.0, 1e-9);

  const AnchorDecision across = selectAnchor(path, arcs, pr, 2.5, 0.5);
  EXPECT_FALSE(across.ok);
  EXPECT_EQ(across.reject, "rotation_barrier");

  const AnchorDecision before = selectAnchor(path, arcs, pr, 1.5, 0.5);
  EXPECT_TRUE(before.ok) << before.reject;

  // 车正好停在旋转点上：边界取闭，同样不得锚定（先转完再谈前缀）。
  PathProjection at_barrier = pr;
  at_barrier.s = 3.0;
  at_barrier.pose_on_path = P(3.0, 0.0, 1.2);
  const AnchorDecision at = selectAnchor(path, arcs, at_barrier, 1.0, 0.5);
  EXPECT_FALSE(at.ok);
  EXPECT_EQ(at.reject, "rotation_barrier");
}

// 5. 前缀提取：端点精确、点距均匀、原地旋转点原样保留。
TEST(PathContinuity, ExtractKeepsRotationAndResamples)
{
  std::vector<Pose2D> path;
  for (const Pose2D & p : straightPath(0.0, 0.0, 2.0, 0.0, 0.1)) {path.push_back(p);}
  for (int i = 1; i <= 3; ++i) {
    path.push_back(P(2.0, 0.0, 0.35 * static_cast<double>(i)));   // 旋转点
  }
  for (const Pose2D & p : straightPath(2.0, 0.0, 2.0, 3.0, 0.1)) {path.push_back(p);}
  const ArcLengthTable arcs = buildArcLengthTable(path);

  const std::vector<Pose2D> sub = extractByArcLength(path, arcs, 0.5, 1.5, 0.1);
  ASSERT_GE(sub.size(), 2u);
  EXPECT_NEAR(std::hypot(sub.front().x, sub.front().y), 0.5, 1e-6);
  EXPECT_NEAR(sub.front().x, 0.5, 1e-6);
  EXPECT_NEAR(sub.front().y, 0.0, 1e-6);
  EXPECT_NEAR(std::hypot(sub.back().x - 1.5, sub.back().y), 0.0, 1e-6);

  // 跨越旋转点：旋转点必须在提取结果里（否则一次转向被抹掉）。
  const std::vector<Pose2D> across = extractByArcLength(path, arcs, 1.5, 2.5, 0.1);
  ASSERT_GE(across.size(), 2u);
  bool has_rotation = false;
  for (size_t i = 0; i + 1 < across.size(); ++i) {
    const double ds = std::hypot(
      across[i + 1].x - across[i].x, across[i + 1].y - across[i].y);
    if (ds < 1e-6 && std::fabs(normalizeAngle(across[i + 1].yaw - across[i].yaw)) > 1e-3) {
      has_rotation = true;
    }
  }
  EXPECT_TRUE(has_rotation);
}

// 6. 拼接：桥段 + 后缀，去重、接缝连续、锚点不匹配 / 接缝跳变即拒绝。
TEST(PathContinuity, AssembleBridgeAndSuffix)
{
  const std::vector<Pose2D> prefix = straightPath(0.0, 0.0, 10.0, 0.0, 0.25);
  const ArcLengthTable arcs = buildArcLengthTable(prefix);
  const std::vector<Pose2D> suffix = straightPath(3.0, 0.0, 3.5, 0.0, 0.25);

  const PathAssembly a = assemblePath(prefix, arcs, 1.0, 3.0, suffix, 0.1, 0.15);
  ASSERT_TRUE(a.ok) << a.reject;
  EXPECT_NEAR(a.bridge_length_m, 2.0, 1e-9);
  EXPECT_NEAR(a.seam_heading_jump_rad, 0.0, 1e-9);
  EXPECT_NEAR(a.poses.front().x, 1.0, 1e-6);
  EXPECT_NEAR(a.poses.back().x, 3.5, 1e-6);
  // 首点必须是车附近的投影点，而不是锚点（禁止裸 suffix）。
  EXPECT_NEAR(a.poses.front().x, 1.0, 1e-6);

  // 接缝航向跳变（后缀拐 90°）→ 拒绝，不发布半成品。
  const std::vector<Pose2D> turned = straightPath(3.0, 0.0, 3.0, 0.5, 0.25);
  const PathAssembly bad = assemblePath(prefix, arcs, 1.0, 3.0, turned, 0.1, 0.15);
  EXPECT_FALSE(bad.ok);
  EXPECT_EQ(bad.reject, "seam_heading");

  // 后缀首点与锚点不一致 → 拒绝（不能靠一段 XY 直线补洞）。
  const std::vector<Pose2D> shifted = straightPath(3.5, 0.0, 3.8, 0.0, 0.25);
  const PathAssembly gap = assemblePath(prefix, arcs, 1.0, 3.0, shifted, 0.1, 0.15);
  EXPECT_FALSE(gap.ok);
  EXPECT_EQ(gap.reject, "anchor_mismatch");

  // 锚点未超过起点 → 桥段为空。
  const PathAssembly empty = assemblePath(prefix, arcs, 3.0, 3.0, suffix, 0.1, 0.15);
  EXPECT_FALSE(empty.ok);
  EXPECT_EQ(empty.reject, "bridge_too_short");
}

TEST(PathContinuity, Case9AnchoredBridgeDoesNotInventTurns)
{
  // 预检第 9 项诊断路径 41.652000000 取回的桥段起点、接缝和后缀坐标。
  const Pose2D start = P(13.95781025408992, -3.5016640037766456, -1.5704347959653735);
  const Pose2D seam = P(13.958328703732723, -4.935703863980939, -1.5704347959653735);
  const Pose2D suffix_start = P(seam.x, seam.y, -1.605869541917941);
  const std::vector<Pose2D> prefix{start, seam};
  const std::vector<Pose2D> suffix{
    suffix_start,
    P(13.806882462034466, -9.251935966767865, -1.603402976240705),
    P(13.6841853391965, -13.013550184791447, -1.603402976240705)
  };
  const auto arcs = buildArcLengthTable(prefix);
  const auto result = assemblePath(
    prefix, arcs, 0.0, arcs.length, resampleByArcLength(suffix, 2.0), 0.1, 0.15);
  ASSERT_TRUE(result.ok) << result.reject;
  EXPECT_NEAR(result.seam_heading_jump_rad, 0.0354347, 1e-6);
  for (size_t i = 1; i < result.poses.size(); ++i) {
    const auto & previous = result.poses[i - 1];
    const auto & current = result.poses[i];
    EXPECT_GT(std::hypot(current.x - previous.x, current.y - previous.y), 1e-3)
      << "duplicate pose at index " << i << ": " << previous.yaw << " -> " << current.yaw;
  }
}

// 7. 桥段复核区分「阻挡 / 未知」：两者都拒绝，但归因不同（A1：复核必须可解释）。
TEST(PathContinuity, BridgeSweepClassification)
{
  Grid grid;
  grid.setWorld(2.05, 0.05, 100);   // 真占据
  const std::vector<Pose2D> poses{P(2.0, 0.0, 0.0)};
  const SweepReport blocked = classifySweep(grid.view(), poses, 0.2, 0.15, 0.0);
  EXPECT_FALSE(blocked.ok());
  EXPECT_EQ(blocked.worst, SweepBand::kBlocked);
  EXPECT_EQ(blocked.pose_index, 0);

  Grid unknown;
  unknown.setWorld(2.05, 0.05, -1);
  const SweepReport unk = classifySweep(unknown.view(), poses, 0.2, 0.15, 0.0);
  EXPECT_FALSE(unk.ok());
  EXPECT_EQ(unk.worst, SweepBand::kUnknown);

  Grid free;
  const SweepReport ok = classifySweep(free.view(), poses, 0.2, 0.15, 0.0);
  EXPECT_TRUE(ok.ok());
  EXPECT_EQ(ok.worst, SweepBand::kFree);

  // 没有地图 = 无法证明安全（失败方向与 footprintCollides 一致）。
  GridView bad;
  const SweepReport no_map = classifySweep(bad, poses, 0.2, 0.15, 0.0);
  EXPECT_FALSE(no_map.ok());
  EXPECT_EQ(no_map.worst, SweepBand::kUnknown);
}

// 8. 同一输入重复调用必须给出相同结果（可回放 / 可对拍）。
TEST(PathContinuity, Deterministic)
{
  const std::vector<Pose2D> path = straightPath(0.0, 0.0, 8.0, 0.0, 0.25);
  const ArcLengthTable arcs = buildArcLengthTable(path);
  ProjectionOptions opt;
  const PathProjection a = projectOntoPath(path, arcs, P(2.0, 0.1, 0.0), opt);
  const PathProjection b = projectOntoPath(path, arcs, P(2.0, 0.1, 0.0), opt);
  ASSERT_TRUE(a.valid && b.valid);
  EXPECT_DOUBLE_EQ(a.s, b.s);
  EXPECT_DOUBLE_EQ(a.lateral_error_m, b.lateral_error_m);
}


// 提前量越过旧路径余量时**夹紧**到「末端 - 最小余量」，而不是整次拒绝（A1）。
TEST(PathContinuity, AnchorClampsAheadToRemaining)
{
  const std::vector<Pose2D> path = straightPath(0.0, 0.0, 10.0, 0.0, 0.25);
  const ArcLengthTable arcs = buildArcLengthTable(path);
  ProjectionOptions opt;
  const PathProjection pr = projectOntoPath(path, arcs, P(6.0, 0.0, 0.0), opt);
  ASSERT_TRUE(pr.valid);

  const AnchorDecision d = selectAnchor(path, arcs, pr, 4.0, 0.5);
  ASSERT_TRUE(d.ok) << d.reject;
  EXPECT_TRUE(d.clamped);
  EXPECT_NEAR(d.s_anchor, arcs.length - 0.5, 1e-9);
  EXPECT_NEAR(d.ahead_m, d.s_anchor - pr.s, 1e-9);
}

// 提交期对齐：车在等待复核期间前进了 ds，路径按弧长**截断**，几何不变。
TEST(PathContinuity, CommitRealignTruncatesInsteadOfMovingFirstPoint)
{
  const std::vector<Pose2D> path = straightPath(0.0, 0.0, 10.0, 0.0, 0.25);
  const ArcLengthTable arcs = buildArcLengthTable(path);
  ProjectionOptions opt;

  const auto r = alignPathToPose(path, arcs, P(3.0, 0.0, 0.0), opt, 0.25);
  ASSERT_TRUE(r.ok) << r.reject;
  EXPECT_NEAR(r.advance_m, 3.0, 0.05);
  EXPECT_GT(r.poses.size(), 2u);
  EXPECT_NEAR(r.poses.front().x, 3.0, 0.05);     // 首点 = 投影点，就在车处
  EXPECT_NEAR(r.poses.back().x, path.back().x, 1e-6);
  // **只切不重采样**：点距保持原折线步长（不是被重采样成 0.25 m 均匀段）。
  // 首段长度等于「切点残余 + 一个原始步长」的实测值，且远小于 0.25 m。
  EXPECT_GT(r.poses[1].x - r.poses[0].x, 0.0);
  EXPECT_LT(r.poses[1].x - r.poses[0].x, 0.25 + 1e-6);
  // 子集性质：除首点外每个点都能在原路径上找到同点。
  size_t j = 0;
  for (size_t i = 1; i < r.poses.size(); ++i) {
    while (j < path.size() && std::hypot(path[j].x - r.poses[i].x, path[j].y - r.poses[i].y) > 1e-9) {
      ++j;
    }
    ASSERT_LT(j, path.size()) << "点 " << i << " 不在原路径上（说明被重采样了）";
  }

  // 横向偏离超过容差 → 拒绝（不得悄悄把路径挪到车脚下）。
  const auto off = alignPathToPose(path, arcs, P(3.0, 1.0, 0.0), opt, 0.25);
  EXPECT_FALSE(off.ok);
  EXPECT_EQ(off.reject, "lateral");
}

// 提交期对齐不得抹掉中段原地旋转点（位置重合但航向递增）。
TEST(PathContinuity, CommitRealignPreservesMidPathInPlaceRotation)
{
  std::vector<Pose2D> path;
  for (int i = 0; i <= 8; ++i) {
    path.push_back(P(i * 0.25, 0.0, 0.0));
  }
  // 在 x=2.0 原地旋转 0.5 rad（若被抹掉，0.5/0.25 = 2.0 /m 曲率尖峰会直接判死整条路径）。
  for (int k = 1; k <= 5; ++k) {
    path.push_back(P(2.0, 0.0, 0.1 * static_cast<double>(k)));
  }
  const double th = 0.5;
  for (int i = 1; i <= 8; ++i) {
    path.push_back(P(2.0 + i * 0.25 * std::cos(th), i * 0.25 * std::sin(th), th));
  }
  const ArcLengthTable arcs = buildArcLengthTable(path);
  ProjectionOptions opt;
  opt.max_lateral_error_m = 0.35;
  opt.max_heading_error_rad = 0.6;

  // 静止在起点（deferred_commit 典型场景）与前行半段后，均须完整保留中段旋转点。
  for (const double car_x : {0.0, 0.5}) {
    const auto r = alignPathToPose(path, arcs, P(car_x, 0.0, 0.0), opt, 0.25);
    ASSERT_TRUE(r.ok) << r.reject;
    int rot_steps = 0;
    for (size_t i = 1; i < r.poses.size(); ++i) {
      const double ds = std::hypot(
        r.poses[i].x - r.poses[i - 1].x, r.poses[i].y - r.poses[i - 1].y);
      const double dyaw = std::fabs(normalizeAngle(r.poses[i].yaw - r.poses[i - 1].yaw));
      if (ds < 1e-6 && dyaw > 1e-3) {++rot_steps;}
    }
    EXPECT_EQ(rot_steps, 5) << "car_x=" << car_x;
    const auto k = computeCurvature(r.poses);
    for (double v : k) {
      EXPECT_LE(std::fabs(v), 1e-3) << "旋转点保留后不应在转角处产生曲率尖峰";
    }
  }
}

// 回归 743021：路径以起点原地旋转开场、远端另有弯段与初始航向一致时，静止在起点的
// deferred_commit 复核不得跳过起点旋转并误报 "lateral"。
TEST(PathContinuity, CommitRealignPreservesLeadingInPlaceRotation)
{
  std::vector<Pose2D> path;
  // 起点原地旋转 0.0 -> 1.2 rad（超出 max_heading_error_rad=0.6）
  for (int k = 0; k <= 6; ++k) {
    path.push_back(P(0.0, 0.0, 0.2 * static_cast<double>(k)));
  }
  const double th = 1.2;
  for (int i = 1; i <= 12; ++i) {
    path.push_back(P(i * 0.25 * std::cos(th), i * 0.25 * std::sin(th), th));
  }
  // 远端再折回航向 0.0（旧实现会跳过起点旋转并匹配到这里，从而误报 lateral）
  const Pose2D bend = path.back();
  for (int i = 1; i <= 8; ++i) {
    path.push_back(P(bend.x + i * 0.25, bend.y, 0.0));
  }
  const ArcLengthTable arcs = buildArcLengthTable(path);
  ProjectionOptions opt;
  opt.max_lateral_error_m = 0.35;
  opt.max_heading_error_rad = 0.6;

  // 1) 车静止在起点（yaw=0.0）：必须通过并完整保留 6 步起点旋转。
  const auto r0 = alignPathToPose(path, arcs, P(0.0, 0.0, 0.0), opt, 0.25);
  ASSERT_TRUE(r0.ok) << r0.reject;
  EXPECT_NEAR(r0.advance_m, 0.0, 1e-9);
  EXPECT_NEAR(r0.poses.front().yaw, 0.0, 1e-9);
  int rot_steps = 0;
  for (size_t i = 1; i < r0.poses.size(); ++i) {
    const double ds = std::hypot(
      r0.poses[i].x - r0.poses[i - 1].x, r0.poses[i].y - r0.poses[i - 1].y);
    const double dyaw = std::fabs(normalizeAngle(r0.poses[i].yaw - r0.poses[i - 1].yaw));
    if (ds < 1e-6 && dyaw > 1e-3) {++rot_steps;}
  }
  EXPECT_EQ(rot_steps, 6);

  // 2) 车已在起点转过一半（yaw=0.55）：必须保留剩余旋转至 1.2 rad。
  const auto r_mid = alignPathToPose(path, arcs, P(0.0, 0.0, 0.55), opt, 0.25);
  ASSERT_TRUE(r_mid.ok) << r_mid.reject;
  EXPECT_NEAR(r_mid.poses.front().yaw, 0.55, 1e-9);
  EXPECT_NEAR(r_mid.poses.back().x, path.back().x, 1e-6);

  // 3) 车横向偏离起点 1.0 m：仍须拒绝（不得放宽横向红线）。
  const auto r_off = alignPathToPose(path, arcs, P(0.0, -1.0, 0.0), opt, 0.25);
  EXPECT_FALSE(r_off.ok);
  EXPECT_EQ(r_off.reject, "lateral");

  // 4) 车已转完并沿平移段前进：走常规截断。
  const auto r_fwd = alignPathToPose(
    path, arcs, P(1.0 * std::cos(th), 1.0 * std::sin(th), th), opt, 0.25);
  ASSERT_TRUE(r_fwd.ok) << r_fwd.reject;
  EXPECT_NEAR(r_fwd.advance_m, 1.0, 0.05);
}

}  // namespace
}  // namespace planner
}  // namespace agc_ground
