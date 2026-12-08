// path_continuity —— 重规划连续锚点的纯工具：弧长 / 投影 / 锚点 / 拼接与复核。
// 不 include ROS，可脱 ROS 单测（ADR-0018）；语义见 ADR-0048 (h) 与路径契约 ADR-0013。
// 锚点方案只改变**规划起点**，桥段与后缀合为一条完整路径后才发布（不发布裸 suffix）。

#ifndef AGC_GROUND__PATH_CONTINUITY_HPP_
#define AGC_GROUND__PATH_CONTINUITY_HPP_

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include "agc_ground/footprint_checker.hpp"
#include "agc_ground/kinodynamic_search.hpp"
#include "agc_ground/motion_primitive.hpp"
#include "agc_ground/occupancy_grid_view.hpp"
#include "agc_ground/planner_types.hpp"
#include "agc_ground/spline_optimizer_2d.hpp"

namespace agc_ground
{
namespace planner
{

// 路径的累计弧长表：`s[i]` 是第 i 点到首点的弧长；`s` 与 `poses` 等长。
struct ArcLengthTable
{
  std::vector<double> s;
  double length{0.0};
};

inline ArcLengthTable buildArcLengthTable(const std::vector<Pose2D> & poses)
{
  ArcLengthTable t;
  t.s.assign(poses.size(), 0.0);
  for (size_t i = 1; i < poses.size(); ++i) {
    t.s[i] = t.s[i - 1] + std::hypot(poses[i].x - poses[i - 1].x, poses[i].y - poses[i - 1].y);
  }
  t.length = t.s.empty() ? 0.0 : t.s.back();
  return t;
}

// 弧长 s 处的位姿（插值到线段；航向取所在平移段的切线）。
// 原地旋转段弧长为 0，不参与插值：落在它上面的 s 由相邻平移段回答。
inline bool poseAtArcLength(
  const std::vector<Pose2D> & poses, const ArcLengthTable & arcs, double s, Pose2D * out)
{
  if (out == nullptr || poses.size() < 2) {return false;}
  const double len = arcs.length;
  if (!(len > 1e-9) || s < -1e-9 || s > len + 1e-9) {return false;}
  const double target = std::clamp(s, 0.0, len);
  // 取「包含 s 且有位移」的那一段；边界优先取前向段（前进语义）。
  for (size_t i = 0; i + 1 < poses.size(); ++i) {
    const double seg = arcs.s[i + 1] - arcs.s[i];
    if (!(seg > 1e-6)) {continue;}
    if (target < arcs.s[i] - 1e-9 || target > arcs.s[i + 1] + 1e-9) {continue;}
    const double t = std::clamp((target - arcs.s[i]) / seg, 0.0, 1.0);
    out->x = poses[i].x + t * (poses[i + 1].x - poses[i].x);
    out->y = poses[i].y + t * (poses[i + 1].y - poses[i].y);
    out->yaw = std::atan2(poses[i + 1].y - poses[i].y, poses[i + 1].x - poses[i].x);
    return true;
  }
  // 整条路径都是原地旋转（或没有可用平移段）：保留末点语义。
  *out = poses.back();
  return true;
}

// 相邻两段切线夹角（跳过零位移段；不足两段时记 0）。
inline double tangentJumpBetween(
  const std::vector<Pose2D> & a, const std::vector<Pose2D> & b)
{
  double dir_a = 0.0, dir_b = 0.0;
  bool have_a = false, have_b = false;
  for (size_t i = 0; i + 1 < a.size(); ++i) {
    const double ds = std::hypot(a[i + 1].x - a[i].x, a[i + 1].y - a[i].y);
    if (ds < 1e-6) {continue;}
    dir_a = std::atan2(a[i + 1].y - a[i].y, a[i + 1].x - a[i].x);
    have_a = true;
  }
  for (size_t i = 0; i + 1 < b.size(); ++i) {
    const double ds = std::hypot(b[i + 1].x - b[i].x, b[i + 1].y - b[i].y);
    if (ds < 1e-6) {continue;}
    dir_b = std::atan2(b[i + 1].y - b[i].y, b[i + 1].x - b[i].x);
    have_b = true;
    break;
  }
  if (!have_a || !have_b) {return 0.0;}
  return std::fabs(normalizeAngle(dir_b - dir_a));
}

// ---------------------------------------------------------------------------------
// 投影：投影到**线段**（不是最近离散点），在上一进度附近限界搜索。
// ---------------------------------------------------------------------------------

struct ProjectionOptions
{
  bool bounded{false};          // true = 只在 [hint-back, hint+forward] 内找
  double s_hint{0.0};           // 上一拍的投影弧长（bounded 时使用）
  double back_m{1.0};
  double forward_m{6.0};
  double max_lateral_error_m{0.35};
  double max_heading_error_rad{1.2};   // 排除反向 / 交叉支路
};

struct PathProjection
{
  bool valid{false};
  std::string reject_reason;   // empty / window / lateral / heading
  size_t segment{0};
  double s{0.0};
  Pose2D pose_on_path;         // 投影点，航向 = 段切线
  double lateral_error_m{std::numeric_limits<double>::infinity()};
  double heading_error_rad{std::numeric_limits<double>::infinity()};
  double remaining_m{0.0};
};

inline PathProjection projectOntoPath(
  const std::vector<Pose2D> & path, const ArcLengthTable & arcs,
  const Pose2D & car, const ProjectionOptions & opt)
{
  PathProjection best;              // 满足航向的最近候选
  PathProjection nearest;           // 纯最近（诊断用）
  if (path.size() < 2 || arcs.s.size() != path.size() || !(arcs.length > 1e-6)) {
    best.reject_reason = "empty";
    return best;
  }
  double lo = 0.0, hi = arcs.length;
  if (opt.bounded) {
    lo = std::max(0.0, opt.s_hint - std::max(opt.back_m, 0.0));
    hi = std::min(arcs.length, opt.s_hint + std::max(opt.forward_m, 0.0));
    if (!(hi > lo)) {
      best.reject_reason = "window";
      return best;
    }
  }
  for (size_t i = 0; i + 1 < path.size(); ++i) {
    const double seg = arcs.s[i + 1] - arcs.s[i];
    if (!(seg > 1e-6)) {continue;}               // 原地旋转段：不是可投影的平移段
    if (arcs.s[i] > hi + 1e-9 || arcs.s[i + 1] < lo - 1e-9) {continue;}
    const double dx = path[i + 1].x - path[i].x;
    const double dy = path[i + 1].y - path[i].y;
    // 线段上允许的参数区间（把限界窗口映射到段内）
    const double t_lo = std::clamp((lo - arcs.s[i]) / seg, 0.0, 1.0);
    const double t_hi = std::clamp((hi - arcs.s[i]) / seg, 0.0, 1.0);
    const double proj_t = std::clamp(
      ((car.x - path[i].x) * dx + (car.y - path[i].y) * dy) / (seg * seg), t_lo, t_hi);
    Pose2D q;
    q.x = path[i].x + proj_t * dx;
    q.y = path[i].y + proj_t * dy;
    q.yaw = std::atan2(dy, dx);
    const double lateral = std::hypot(car.x - q.x, car.y - q.y);
    const double heading = std::fabs(normalizeAngle(car.yaw - q.yaw));
    const double s = arcs.s[i] + proj_t * seg;
    if (lateral < nearest.lateral_error_m) {
      nearest.lateral_error_m = lateral;
      nearest.heading_error_rad = heading;
      nearest.segment = i;
      nearest.s = s;
      nearest.pose_on_path = q;
      nearest.remaining_m = arcs.length - s;
    }
    if (heading > opt.max_heading_error_rad) {continue;}
    if (lateral < best.lateral_error_m) {
      best.lateral_error_m = lateral;
      best.heading_error_rad = heading;
      best.segment = i;
      best.s = s;
      best.pose_on_path = q;
      best.remaining_m = arcs.length - s;
    }
  }
  if (!std::isfinite(nearest.lateral_error_m)) {
    best.reject_reason = "window";
    return best;
  }
  if (!std::isfinite(best.lateral_error_m)) {
    // 只有航向不符的候选：如实报航向，供「折返 / 反向支路」归因。
    best = nearest;
    best.reject_reason = "heading";
    return best;
  }
  if (best.lateral_error_m > opt.max_lateral_error_m) {
    best.reject_reason = "lateral";
    return best;
  }
  best.valid = true;
  return best;
}

// 未执行的原地旋转是**硬屏障**：锚点不得跨过一个还没转完的旋转段（A1）。
struct RotationBarrier
{
  bool found{false};
  double s{0.0};
  double dtheta{0.0};
};

inline RotationBarrier findRotationBarrier(
  const std::vector<Pose2D> & path, const ArcLengthTable & arcs,
  double s0, double s1)
{
  RotationBarrier b;
  if (path.size() != arcs.s.size()) {return b;}
  for (size_t i = 0; i + 1 < path.size(); ++i) {
    const double ds = std::hypot(path[i + 1].x - path[i].x, path[i + 1].y - path[i].y);
    if (ds >= 1e-6) {continue;}
    const double dyaw = std::fabs(normalizeAngle(path[i + 1].yaw - path[i].yaw));
    if (dyaw < 1e-3) {continue;}
    // 边界取**闭**：车正好停在旋转点上时也不得锚定（先转完再谈前缀）。
    if (arcs.s[i] >= s0 - 1e-6 && arcs.s[i] <= s1 + 1e-6) {
      b.found = true;
      b.s = arcs.s[i];
      b.dtheta = dyaw;
      return b;
    }
  }
  return b;
}

// 锚点候选：s_anchor = s_car + ahead，`ahead` 由调用方按固定 / 自适应口径给出。
struct AnchorDecision
{
  bool ok{false};
  std::string reject;        // 空 = 接受；否则是拒绝原因（进 planner status）
  double s_car{0.0};
  double ahead_m{0.0};       // 实际使用的提前量
  double s_anchor{0.0};
  double remaining_m{0.0};   // 锚点之后的旧路径剩余弧长
  bool clamped{false};       // 提前量被旧路径余量夹紧（仍满足最小提前量）
  Pose2D anchor;             // 锚点位姿（航向 = 旧路径切线）
};

// 夹紧后的最小提前量：小于它等于「车还压在交接点上」，宁可从当前位姿重算。
constexpr double kAnchorMinAheadM = 0.5;

inline AnchorDecision selectAnchor(
  const std::vector<Pose2D> & path, const ArcLengthTable & arcs,
  const PathProjection & proj, double ahead_m, double min_remaining_m)
{
  AnchorDecision d;
  if (!proj.valid) {
    d.reject = proj.reject_reason.empty() ? "projection" : proj.reject_reason;
    return d;
  }
  d.s_car = proj.s;
  d.ahead_m = ahead_m;
  if (!(ahead_m > 1e-3)) {
    d.reject = "ahead_zero";
    return d;
  }
  // 提前量优先，但**不得越过**「旧路径剩余 - 最小余量」。夹紧后仍要够车走到
  // 交接点（否则等于在车身后交接），不足才如实拒绝。
  const double want = proj.s + ahead_m;
  const double s_limit = arcs.length - std::max(min_remaining_m, 0.0);
  d.s_anchor = std::min(want, s_limit);
  d.clamped = d.s_anchor < want - 1e-9;
  d.ahead_m = d.s_anchor - proj.s;
  d.remaining_m = arcs.length - d.s_anchor;
  if (!(d.ahead_m > std::max(kAnchorMinAheadM, 1e-3))) {
    d.reject = "remaining";
    return d;
  }
  const RotationBarrier barrier = findRotationBarrier(path, arcs, proj.s, d.s_anchor);
  if (barrier.found) {
    d.reject = "rotation_barrier";
    return d;
  }
  if (!poseAtArcLength(path, arcs, d.s_anchor, &d.anchor)) {
    d.reject = "interp";
    return d;
  }
  d.ok = true;
  return d;
}

// ---------------------------------------------------------------------------------
// 前缀子段：保留原顶点与原地旋转点，再按弧长重采样成均匀点距。
// ---------------------------------------------------------------------------------

inline std::vector<Pose2D> extractByArcLength(
  const std::vector<Pose2D> & path, const ArcLengthTable & arcs,
  double s0, double s1, double step_m)
{
  if (path.size() < 2 || arcs.s.size() != path.size()) {return {};}
  const double len = arcs.length;
  s0 = std::clamp(s0, 0.0, len);
  s1 = std::clamp(s1, 0.0, len);
  if (!(s1 > s0 + 1e-6)) {return {};}
  std::vector<Pose2D> raw;
  Pose2D q0;
  if (!poseAtArcLength(path, arcs, s0, &q0)) {return {};}
  raw.push_back(q0);
  for (size_t i = 0; i < path.size(); ++i) {
    if (arcs.s[i] <= s0 + 1e-9 || arcs.s[i] >= s1 - 1e-9) {continue;}
    if (std::hypot(path[i].x - raw.back().x, path[i].y - raw.back().y) < 1e-9 &&
      std::fabs(normalizeAngle(path[i].yaw - raw.back().yaw)) < 1e-9)
    {
      continue;
    }
    raw.push_back(path[i]);
  }
  Pose2D q1;
  if (!poseAtArcLength(path, arcs, s1, &q1)) {return {};}
  if (std::hypot(q1.x - raw.back().x, q1.y - raw.back().y) < 1e-9) {
    raw.back() = q1;   // 锚点航向以切线为准
  } else {
    raw.push_back(q1);
  }
  std::vector<Pose2D> out = resampleByArcLength(raw, step_m);
  if (out.size() < 2) {return {};}
  return out;
}

// ---------------------------------------------------------------------------------
// 提交期对齐：车在等待复核期间沿路径前进了 ds，把路径**截断**到当前位置。
// ---------------------------------------------------------------------------------

struct PathRealign
{
  bool ok{false};
  std::string reject;
  double advance_m{0.0};        // 等待期间沿路径前进的弧长
  std::vector<Pose2D> poses;    // 截断后的路径（首点在路径上，航向 = 切线）
};

// **只替换首点是不够的**：首点跳到新车位、第二点仍是搜索时的点，首段方向与长度
// 突变 —— 实测曲率 4.2 /m 被复核判死、整次规划作废。正确做法是按弧长截断：
// [0, s_now) 是车已经走过的段，丢弃；首点取路径上的投影点（几何不变，曲率不变）。
inline PathRealign alignPathToPose(
  const std::vector<Pose2D> & path, const ArcLengthTable & arcs,
  const Pose2D & car, const ProjectionOptions & opt, double step_m)
{
  PathRealign r;
  if (path.size() < 2 || arcs.s.size() != path.size() || !(arcs.length > 1e-6)) {
    r.reject = "empty";
    return r;
  }
  // 起点原地旋转前缀（s == 0 上多个位置重合、航向递增的点）：`projectOntoPath` 会跳过
  // 零位移段，导致车在起点尚未转完时无法投影到首段平移，甚至在非限界搜索中误匹配到
  // 远端同向弯段并误报 "lateral"。当车仍停在起点旋转轴上且航向落在旋转弧容差内时，
  // 必须完整保留剩余的起点旋转段与后续平移路径。
  size_t rot_end = 0;
  while (rot_end + 1 < path.size() && arcs.s[rot_end + 1] <= 1e-6) {
    ++rot_end;
  }
  bool has_leading_rotation = false;
  for (size_t i = 1; i <= rot_end; ++i) {
    if (std::fabs(normalizeAngle(path[i].yaw - path[0].yaw)) >= 1e-3) {
      has_leading_rotation = true;
      break;
    }
  }
  if (has_leading_rotation &&
    std::hypot(car.x - path[0].x, car.y - path[0].y) <= opt.max_lateral_error_m)
  {
    const double rem_yaw = std::fabs(normalizeAngle(path[rot_end].yaw - car.yaw));
    if (rem_yaw >= 1e-3) {
      double min_yaw_err = std::numeric_limits<double>::infinity();
      for (size_t i = 0; i <= rot_end; ++i) {
        min_yaw_err = std::min(min_yaw_err, std::fabs(normalizeAngle(car.yaw - path[i].yaw)));
        if (i < rot_end) {
          const double step_yaw = normalizeAngle(path[i + 1].yaw - path[i].yaw);
          const double off_yaw = normalizeAngle(car.yaw - path[i].yaw);
          if ((step_yaw > 0.0 && off_yaw >= 0.0 && off_yaw <= step_yaw) ||
            (step_yaw < 0.0 && off_yaw <= 0.0 && off_yaw >= step_yaw))
          {
            min_yaw_err = 0.0;
          }
        }
      }
      if (min_yaw_err <= opt.max_heading_error_rad) {
        r.advance_m = 0.0;
        if (arcs.length < std::max(step_m, 1e-3)) {
          r.reject = "remaining";
          return r;
        }
        if (std::fabs(normalizeAngle(car.yaw - path[0].yaw)) < 1e-3) {
          r.poses = removeDuplicates(path);
        } else {
          r.poses.clear();
          r.poses.push_back(Pose2D{path[0].x, path[0].y, car.yaw});
          for (size_t i = 1; i <= rot_end; ++i) {
            const double dist_to_end = std::fabs(normalizeAngle(path[rot_end].yaw - path[i].yaw));
            if (i == rot_end || dist_to_end < rem_yaw - 1e-6) {
              r.poses.push_back(path[i]);
            }
          }
          for (size_t i = rot_end + 1; i < path.size(); ++i) {
            r.poses.push_back(path[i]);
          }
          r.poses = removeDuplicates(r.poses);
        }
        if (r.poses.size() < 2) {
          r.poses.clear();
          r.reject = "too_short";
          return r;
        }
        r.ok = true;
        return r;
      }
    }
  }
  const PathProjection pr = projectOntoPath(path, arcs, car, opt);
  if (!pr.valid) {
    r.reject = pr.reject_reason.empty() ? "projection" : pr.reject_reason;
    return r;
  }
  r.advance_m = pr.s;
  if (pr.remaining_m < std::max(step_m, 1e-3)) {
    r.reject = "remaining";
    return r;
  }
  // **只切、不重采样**：截断后的折线是原折线的子集，几何、点距、曲率全部不变。
  // 重采样会让首段从「切点残余的短段」变成整段、方向随之改变 —— 实车前 0.5 m
  // 有内切格时首点探针直接压进去（`footprint collision`），归因错位成路径不可行。
  r.poses.clear();
  Pose2D q0 = pr.pose_on_path;
  r.poses.push_back(q0);
  for (size_t i = 0; i < path.size(); ++i) {
    if (arcs.s[i] <= pr.s + 1e-9) {continue;}
    // 原地旋转点位置相同、航向不同：与 `extractByArcLength` / `removeDuplicates` 同口径，
    // 只有位置与航向都重合才是冗余；只判位置会把中段旋转整段抹掉，造出折角曲率尖峰。
    if (std::hypot(path[i].x - r.poses.back().x, path[i].y - r.poses.back().y) < 1e-9 &&
      std::fabs(normalizeAngle(path[i].yaw - r.poses.back().yaw)) < 1e-9)
    {
      continue;
    }
    r.poses.push_back(path[i]);
  }
  // 末点必须仍是原路径末端（终点身份不变）。
  if (std::hypot(r.poses.back().x - path.back().x, r.poses.back().y - path.back().y) > 1e-9) {
    r.poses.push_back(path.back());
  }
  r.poses = removeDuplicates(r.poses);
  if (r.poses.size() < 2) {
    r.poses.clear();
    r.reject = "too_short";
    return r;
  }
  r.ok = true;
  return r;
}

// ---------------------------------------------------------------------------------
// 拼接：旧路径 [s_start, s_anchor] 的桥段 + 以锚点为起点的**新后缀**。
// 失败即拒绝（不发布半成品；调用方退回当前位姿重算）。
// ---------------------------------------------------------------------------------

struct PathAssembly
{
  bool ok{false};
  std::string reject;
  std::vector<Pose2D> poses;
  double bridge_length_m{0.0};
  double seam_heading_jump_rad{0.0};
  bool seam_rotation{false};   // 后缀首段是原地旋转（位置不变、航向变）
};

inline PathAssembly assemblePath(
  const std::vector<Pose2D> & prefix_path, const ArcLengthTable & arcs,
  double s_start, double s_anchor,
  const std::vector<Pose2D> & suffix,
  double bridge_step_m, double seam_tol_rad)
{
  PathAssembly a;
  if (suffix.size() < 2) {
    a.reject = "suffix_too_short";
    return a;
  }
  std::vector<Pose2D> bridge = extractByArcLength(
    prefix_path, arcs, s_start, s_anchor, std::max(bridge_step_m, 1e-3));
  if (bridge.size() < 2) {
    a.reject = "bridge_too_short";
    return a;
  }
  // 接缝：桥段末段切线 vs 后缀首段切线（首段为纯旋转时不构成切线缺陷）。
  const double first_ds = std::hypot(
    suffix[1].x - suffix[0].x, suffix[1].y - suffix[0].y);
  a.seam_rotation = first_ds < 1e-6;
  a.seam_heading_jump_rad = a.seam_rotation ? 0.0 : tangentJumpBetween(bridge, suffix);
  a.bridge_length_m = s_anchor - s_start;
  if (!a.seam_rotation && a.seam_heading_jump_rad > seam_tol_rad) {
    a.reject = "seam_heading";
    return a;
  }
  const double gap = std::hypot(
    suffix.front().x - bridge.back().x, suffix.front().y - bridge.back().y);
  if (gap > 1e-3) {
    a.reject = "anchor_mismatch";
    return a;
  }
  a.poses = bridge;
  a.poses.insert(a.poses.end(), suffix.begin() + 1, suffix.end());
  a.poses = removeDuplicates(a.poses);
  KinodynamicSearch::normalizeTerminalHeading(&a.poses);
  if (a.poses.size() < 2) {
    a.reject = "degenerate";
    return a;
  }
  a.ok = true;
  return a;
}

// ---------------------------------------------------------------------------------
// 桥段独立复核：区分阻挡与未知（footprint 口径与最终复核完全相同）。
// ---------------------------------------------------------------------------------

enum class SweepBand
{
  kFree = 0,
  kCost = 1,      // 有代价但可通行：不构成拒绝
  kUnknown = 2,   // 未知 / 越界
  kBlocked = 3,   // 内切或真占据
};

struct SweepReport
{
  SweepBand worst{SweepBand::kFree};
  int pose_index{-1};
  bool ok() const {return worst != SweepBand::kUnknown && worst != SweepBand::kBlocked;}
};

// 与 `footprintCollides` 用同一组探针，但把「哪一档」保留下来供归因。
inline SweepReport classifySweep(
  const GridView & g, const std::vector<Pose2D> & poses,
  double half_length, double half_width, double margin)
{
  SweepReport r;
  if (!gridGeometryOk(g)) {
    r.worst = SweepBand::kUnknown;
    return r;
  }
  const std::vector<Pose2D> & probes = footprintProbesCached(
    half_length + margin, half_width + margin, g.resolution);
  for (size_t i = 0; i < poses.size(); ++i) {
    {
      int cx = 0, cy = 0;
      SweepBand cband = SweepBand::kFree;
      if (!worldToCell(g, poses[i].x, poses[i].y, &cx, &cy)) {
        cband = SweepBand::kUnknown;
      } else {
        const CellBand cb = classifyPlanningCell(cellValueAtWorld(g, poses[i].x, poses[i].y));
        if (cb == CellBand::kUnknown) {
          cband = SweepBand::kUnknown;
        } else if (footprintBlocks(cb)) {
          cband = SweepBand::kBlocked;
        } else if (cb == CellBand::kCost) {
          cband = SweepBand::kCost;
        }
      }
      if (static_cast<int>(cband) > static_cast<int>(r.worst)) {
        r.worst = cband;
        r.pose_index = static_cast<int>(i);
      }
      if (!r.ok()) {return r;}
    }
    for (const Pose2D & pr : probes) {
      const Pose2D w = localToWorld(poses[i], pr.x, pr.y);
      int ix = 0, iy = 0;
      SweepBand band = SweepBand::kFree;
      if (!worldToCell(g, w.x, w.y, &ix, &iy)) {
        band = SweepBand::kUnknown;
      } else {
        const CellBand cb = classifyPlanningCell(cellValueAtWorld(g, w.x, w.y));
        if (cb == CellBand::kUnknown) {
          band = SweepBand::kUnknown;
        } else if (footprintEdgeBlocks(cb)) {
          band = SweepBand::kBlocked;
        } else if (cb == CellBand::kCost || cb == CellBand::kInscribed) {
          band = SweepBand::kCost;
        }
      }
      if (static_cast<int>(band) > static_cast<int>(r.worst)) {
        r.worst = band;
        r.pose_index = static_cast<int>(i);
      }
      if (!r.ok()) {return r;}
    }
  }
  return r;
}

inline const char * toString(SweepBand b)
{
  switch (b) {
    case SweepBand::kFree: return "free";
    case SweepBand::kCost: return "cost";
    case SweepBand::kUnknown: return "unknown";
    case SweepBand::kBlocked: return "blocked";
  }
  return "?";
}

}  // namespace planner
}  // namespace agc_ground

#endif  // AGC_GROUND__PATH_CONTINUITY_HPP_