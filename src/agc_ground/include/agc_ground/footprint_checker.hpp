// footprint_checker —— 车体 footprint 的栅格碰撞与扫掠（纯逻辑，不 include ROS）。
// 登记过的同一类错误一致：障碍用外接圆会把长条 box 放大 3 倍以上，造出「必须移出」的假阳性。
// 见 ADR-0035、ADR-0048。

#ifndef AGC_GROUND__FOOTPRINT_CHECKER_HPP_
#define AGC_GROUND__FOOTPRINT_CHECKER_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <vector>

#include "agc_ground/distance_field_2d.hpp"
#include "agc_ground/occupancy_grid_view.hpp"
#include "agc_ground/planner_types.hpp"

namespace agc_ground
{
namespace planner
{

namespace detail
{

// The enclosing scan validates the grid once before sampling it.
inline CellBand bandAtInValidGrid(const GridView & grid, double x, double y)
{
  const double fx = (x - grid.origin_x) / grid.resolution;
  const double fy = (y - grid.origin_y) / grid.resolution;
  if (!(fx >= 0.0 && fx < grid.width && fy >= 0.0 && fy < grid.height)) {
    return CellBand::kUnknown;
  }
  const int ix = static_cast<int>(fx);
  const int iy = static_cast<int>(fy);
  return classifyPlanningCell(grid.cells[static_cast<size_t>(iy) *
    static_cast<size_t>(grid.width) + static_cast<size_t>(ix)]);
}

template<typename Blocks>
inline bool probesHit(
  const GridView & grid, const Pose2D & pose, const std::vector<Pose2D> & probes, Blocks blocks)
{
  const double c = std::cos(pose.yaw), s = std::sin(pose.yaw);
  for (const Pose2D & probe : probes) {
    const double x = pose.x + probe.x * c - probe.y * s;
    const double y = pose.y + probe.x * s + probe.y * c;
    if (blocks(bandAtInValidGrid(grid, x, y))) {return true;}
  }
  return false;
}

inline bool footprintCollidesInValidGrid(
  const GridView & grid, const Pose2D & pose, const std::vector<Pose2D> & probes)
{
  return footprintBlocks(bandAtInValidGrid(grid, pose.x, pose.y)) ||
         probesHit(grid, pose, probes, footprintEdgeBlocks);
}

}  // namespace detail

// footprint 探针点（相对车体的局部坐标 (u, v)：u 沿车头，v 沿车体左侧）。
//
// 按半格步长加密；`res` 是地图分辨率。返回的局部坐标不含 `margin`，
// 由调用方在判定时统一加外扩（这样同一组探针可复用于不同 margin 的判定）。
inline std::vector<Pose2D> footprintProbes(double half_length, double half_width, double res)
{
  std::vector<Pose2D> out;
  const double step = std::max(res * 0.5, 1e-3);
  const int nu = std::max(1, static_cast<int>(std::ceil(2.0 * half_length / step)));
  const int nv = std::max(1, static_cast<int>(std::ceil(2.0 * half_width / step)));
  out.reserve(static_cast<size_t>(nu + 1) * static_cast<size_t>(nv + 1));
  for (int i = 0; i <= nu; ++i) {
    const double u = -half_length + (2.0 * half_length) * static_cast<double>(i) /
      static_cast<double>(nu);
    for (int j = 0; j <= nv; ++j) {
      const double v = -half_width + (2.0 * half_width) * static_cast<double>(j) /
        static_cast<double>(nv);
      Pose2D p;
      p.x = u;
      p.y = v;
      out.push_back(p);
    }
  }
  return out;
}

// 局部 (u,v) → world。
inline Pose2D localToWorld(const Pose2D & pose, double u, double v)
{
  const double c = std::cos(pose.yaw), s = std::sin(pose.yaw);
  Pose2D out;
  out.x = pose.x + u * c - v * s;
  out.y = pose.y + u * s + v * c;
  out.yaw = pose.yaw;
  return out;
}

// **探针表缓存**：探针只由 (hl, hw, 分辨率) 决定，而搜索里每次 footprint 判定都要用
// 同一组参数。早先每次调用都新建一个 ~48 元素的 vector —— 每个基元 5 个位姿 × 34 个
// 控制量 × 每个扩展节点 ⇒ 每节点上百次堆分配。缓存后单节点开销降一个量级，
// 语义**完全不变**（同参数同探针）。`thread_local`：执行器单线程（ADR-0048 (m)），
// 但即使将来改成多线程也不会串数据。
inline const std::vector<Pose2D> & footprintProbesCached(
  double half_length, double half_width, double res)
{
  struct Cache
  {
    double hl{-1.0};
    double hw{-1.0};
    double res{-1.0};
    std::vector<Pose2D> probes;
  };
  static thread_local Cache cache;
  if (cache.hl == half_length && cache.hw == half_width && cache.res == res) {
    return cache.probes;
  }
  cache.hl = half_length;
  cache.hw = half_width;
  cache.res = res;
  cache.probes = footprintProbes(half_length, half_width, res);
  return cache.probes;
}

// 位姿的 footprint 是否与「不可压档」相交。
//
// `margin` 是全向外扩（半格量化 + 定位/跟踪误差）。**不是** `d_collision=2.0`：
// 那会造出全向 2 m 禁行区，`dense_map` 上直接无解（ADR-0045 的教训）。
//
// **探针必须覆盖完整的「外扩后矩形」**（不是「未外扩矩形 + 8 个外扩角」）。
// 这是抓到的缺陷：只查 8 个外扩角时，一个 0.5 m 的障碍格可以整个落在
// 角点之间（用例：障碍格心在局部 (0.75, 0.05)，距最近的角点 (0.857,0) 有 0.12 m，
// 而格只有 0.1 m 宽 ⇒ 漏检）。这与「不能只检查中心点」是同一条纪律的另一半。
//
// 返回 true 表示**碰撞**（含未知与越界）。
inline bool footprintCollides(
  const GridView & g, const Pose2D & pose,
  double half_length, double half_width, double margin)
{
  if (!gridGeometryOk(g)) {return true;}
  const auto & probes = footprintProbesCached(
    half_length + margin, half_width + margin, g.resolution);
  return detail::footprintCollidesInValidGrid(g, pose, probes);
}

// 仅检查已知障碍阻挡（忽略未知 `-1`）：车心入 `99/100` 或外扩矩形触 `100`。
// 与 `footprintCollides` 保持严格同口径，用于区分「真障碍碰撞」与「仅触及未知前沿」。
inline bool footprintHitsObstacle(
  const GridView & g, const Pose2D & pose,
  double half_length, double half_width, double margin)
{
  if (!gridGeometryOk(g)) {return true;}
  const CellBand center = detail::bandAtInValidGrid(g, pose.x, pose.y);
  if (center == CellBand::kInscribed || center == CellBand::kLethal) {
    return true;
  }
  const auto & probes = footprintProbesCached(
    half_length + margin, half_width + margin, g.resolution);
  return detail::probesHit(g, pose, probes, [](CellBand band) {return band == CellBand::kLethal;});
}

// 仅对「外扩量化裕量环 `(0, margin]` 内的未知格 `-1`」放行：
//  · 已知障碍（`99/100`）仍按完整 `margin` 严禁碰撞；
//  · 物理车体本身（`margin = 0`）与车心仍严禁触碰未知格 `-1`。
// 用于单源俯视相机（cam_only）车停在障碍阴影边缘时，允许从物理全自由的起点规划前向脱困路径，
// 避免因车尾外 0.35 m 裕量环擦到永久阴影格而 `start_evidence_missing` 僵死。
inline bool footprintCollidesRelaxingMarginUnknown(
  const GridView & g, const Pose2D & pose,
  double half_length, double half_width, double margin)
{
  return footprintCollides(g, pose, half_length, half_width, 0.0) ||
         footprintHitsObstacle(g, pose, half_length, half_width, margin);
}

// 若起点满足「物理车体全自由 + 完整 margin 零已知障碍，仅外扩裕量环触及未知 `-1`」，
// 返回脱困弧长上限（m）；普通起点或真实受阻起点一律返回 0.0（零副作用）。
inline double startMarginUnknownEscapeDist(
  const GridView & g, const Pose2D & start,
  double half_length, double half_width, double margin)
{
  if (!(margin > 0.0) || !gridGeometryOk(g)) {return 0.0;}
  if (!footprintCollides(g, start, half_length, half_width, margin)) {return 0.0;}
  if (footprintCollidesRelaxingMarginUnknown(g, start, half_length, half_width, margin)) {
    return 0.0;
  }
  return std::max(0.8, 2.0 * margin + g.resolution);
}

// footprint 到最近**阻挡格**的距离（m）；无阻挡时返回 +inf。
//
// **实现用距离场查表，不是逐圈扫描**。早先的逐圈版本对每个位姿要做
// `ceil(max_scan/step) × 16` 次栅格查询； 1.4 µs/次看似便宜，但搜索里每个基元
// 有十几个采样位姿、每个位姿在扩展循环里被反复查，累计把单次规划推到秒级。
// 距离场是 O(1) 查表（0.0 µs 量级）。
//
// 语义差异（**如实登记**）：距离场给的是「车心到最近阻挡格心」的距离，而本函数的
// 契约是「车体外缘到最近阻挡格」。两者差一个车体外接半径，因此这里减去
// `hypot(half_length, half_width)` 作为保守近似 —— 只用于**代价项**与诊断，
// 不用于硬判据（硬判据是 `footprintCollides`，它逐探针精确判定）。
inline double footprintClearanceFromField(
  const DistanceField2D & df, const Pose2D & pose,
  double half_length, double half_width)
{
  const double d = df.distanceAt(pose.x, pose.y);
  if (!std::isfinite(d)) {return d;}
  // 车体外缘比车心更靠近障碍：扣掉外接半径（保守方向 = 净空更小）。
  const double r = std::hypot(half_length, half_width);
  return std::max(0.0, d - r);
}

// 贴障盲区（`footprintClearanceFromField == 0`，如处于 `kCost` 代价带或距 `kLethal`
// 不足外接圆半径）的定向 footprint 到占据轮廓的距离（m）。
// 沿车体航向取最小覆盖双圆 + 四角查连续 `smoothRawDistanceAt`，用于区分「拐向墙角」
// 与「拐离墙角」，仅作搜索边代价的连续延拓，不改变硬碰撞或开阔区语义。
inline double orientedFootprintClearanceFromField(
  const DistanceField2D & df, const Pose2D & pose,
  double half_length, double half_width)
{
  if (!df.valid() || !std::isfinite(pose.x) || !std::isfinite(pose.y) ||
    !std::isfinite(pose.yaw))
  {
    return 0.0;
  }
  const double c = std::cos(pose.yaw), s = std::sin(pose.yaw);
  const double hl = std::max(0.0, half_length);
  const double hw = std::max(0.0, half_width);
  auto query = [&](double u, double v) {
      return df.smoothRawDistanceAt(pose.x + u * c - v * s, pose.y + u * s + v * c);
    };
  double d_disk = std::numeric_limits<double>::infinity();
  double r_cover = 0.0;
  if (hl >= hw) {
    const double du = 0.5 * hl;
    r_cover = std::hypot(0.5 * hl, hw);
    d_disk = std::min(query(+du, 0.0), query(-du, 0.0));
  } else {
    const double dv = 0.5 * hw;
    r_cover = std::hypot(hl, 0.5 * hw);
    d_disk = std::min(query(0.0, +dv), query(0.0, -dv));
  }
  const double d_corners = std::min({
    query(+hl, +hw), query(+hl, -hw), query(-hl, +hw), query(-hl, -hw)});
  if (!std::isfinite(d_disk) && !std::isfinite(d_corners)) {
    return std::numeric_limits<double>::infinity();
  }
  const double clr_disk = std::isfinite(d_disk)
    ? std::max(0.0, d_disk - r_cover)
    : std::numeric_limits<double>::infinity();
  const double clr_corner = std::isfinite(d_corners)
    ? std::max(0.0, d_corners)
    : std::numeric_limits<double>::infinity();
  return std::min(clr_disk, clr_corner);
}

// 旧接口保留（逐圈扫描），供不构距离场的调用方（单测/一次性诊断）使用。
inline double footprintClearance(
  const GridView & g, const Pose2D & pose,
  double half_length, double half_width, double margin, double max_scan_m)
{
  if (!gridGeometryOk(g)) {return 0.0;}
  const double hl = half_length + margin;
  const double hw = half_width + margin;
  // 从外缘向外逐圈扩，找到第一圈有阻挡即返回该圈距离。
  // 圈步长取格宽的一半：比格宽细，但不会把开销放大到不可接受。
  const double step = std::max(g.resolution * 0.5, 1e-3);
  for (double d = 0.0; d <= max_scan_m; d += step) {
    // 只查该圈的**外边界**：8 个方向足够（矩形外缘到格心的距离判定不需要更密）。
    for (int k = 0; k < 16; ++k) {
      const double a = 2.0 * M_PI * static_cast<double>(k) / 16.0;
      const double u = (hl + d) * std::cos(a);
      const double v = (hw + d) * std::sin(a);
      const Pose2D w = localToWorld(pose, u, v);
      const int val = cellValueAtWorld(g, w.x, w.y);
      if (footprintBlocks(classifyPlanningCell(val))) {return d;}
    }
  }
  return std::numeric_limits<double>::infinity();
}

// 沿位姿的**运动方向**、车体宽度带内的纵向间隙（m）；带内无阻挡返回 -1。
//
// 语义与安全层 `d_corridor` **同构**（同一条几何定义），但**阻挡档不同**：
// 这里只看 `kLethal`（真实障碍），安全层看 `{99,100}`。
// 这个差异是**有意**的，理由见 `corridorBlocks` 的注释与 ADR-0048 的「走廊双阻挡集」。
//
// **为什么间隙从车体外缘量起而不是车心**：`gap = |u| - half_length - margin`。
// 用「车心到障碍」会把车长算成净空，系统性乐观 0.5 m（半个车长）。
// 再扣半格对角：格心到格边还有半个格对角的不确定（与安全层 `extra_half_diag` 同口径）。
// `block_unknown`：提交门 / 近场执行用 `true`（未知格同样算阻挡，与安全层一致）；
// 搜索内的乐观近似用 `false`（只挡 `kLethal`，否则未知前沿会让搜索无解）。
// 两者是**同一个几何定义 + 同一份栅格分类**，差别只在未知格是否参与阻挡。
inline double corridorClearance(
  const GridView & g, const Pose2D & pose,
  double half_length, double half_width, double margin,
  double max_scan_m, double direction_sign, bool block_unknown = false)
{
  if (!gridGeometryOk(g)) {return 0.0;}
  const double c = std::cos(pose.yaw), s = std::sin(pose.yaw);
  // 带宽按**阻挡集**分开（ADR-0057 (d) 修订）：
  //  · lethal 档沿用 `half_width + margin`——质量偏好，宁可提前减速；
  //  · 未知档只用 `half_width`——**不含** footprint 外扩量。外扩量是给「已知障碍的
  //    定位/跟踪误差」留的余量，拿它去扫未知会把车侧后方的自车遮挡残格卷进前向带：
  //    航向偏 55° 时 `margin=0.354` 让带宽从 0.285 涨到 0.639，侧后格落进带内，
  //    于是每拍都报 `unknown within braking horizon`（实测 `sparse_map` 连拒 4 次）。
  //    未知本来就等于「没证明能停住」，它不需要再叠加障碍余量。
  const double band = block_unknown ? half_width : (half_width + margin);
  const double half_diag = std::hypot(g.resolution * 0.5, g.resolution * 0.5);
  const double dir = (direction_sign >= 0.0) ? 1.0 : -1.0;

  // 沿前进轴从**车体外缘**走到 `max_scan_m`，每步只查带宽内的 5 个横向点。
  //
  // **为什么不再扫方框**：早先取 `±(max_scan + half_length)` 的方框（29×29 = 841 格）
  // 再逐格过滤「是否在带内」。但真正关心的只是「宽 ~3 格 × 长 ~12 格」的带。
  // 这是搜索的主要瓶颈：每基元 4 采样位姿 × 34 控制量 × 841 格 ⇒ 单节点 ~924 µs，
  // 3 s 预算只够 3 千节点，`s19` 那种 34 m 绕障路线直接超时。
  // 沿带步进后总量降到 ~60 格，快一个数量级。
  const double step = std::max(g.resolution * 0.5, 1e-3);
  const double u_start = half_length + margin;
  const double u_end = u_start + std::max(0.0, max_scan_m);
  std::array<double, 5> offsets;
  for (size_t k = 0; k < offsets.size(); ++k) {
    offsets[k] = -band + 2.0 * band * static_cast<double>(k) / 4.0;
  }
  for (double u = u_start; u <= u_end + 1e-9; u += step) {
    const double lu = dir * u;
    const double center_x = pose.x + lu * c;
    const double center_y = pose.y + lu * s;
    for (const double v : offsets) {
      const double px = center_x - v * s;
      const double py = center_y + v * c;
      const CellBand band_c = detail::bandAtInValidGrid(g, px, py);
      if (!corridorBlocks(band_c) &&
        !(block_unknown && band_c == CellBand::kUnknown))
      {
        continue;
      }
      // 同一步上已有阻挡：更远的都不会更近，直接返回。
      return std::max(0.0, u - half_length - half_diag);
    }
  }
  return -1.0;
}

// 一段位姿序列的整段扫掠检查（每个位姿都查 footprint）。
//
// **为什么不在两个采样位姿之间插值**：调用方（基元/解析连接/最终复核）已经按
// `primitive_max_step_m` 或格宽量级采样，位姿之间没有空隙；再插值只是重复劳动。
// 但「采样是否足够密」这件事必须由调用方保证 —— 这里只检查给定的位姿。
inline bool sweepCollides(
  const GridView & g, const std::vector<Pose2D> & poses,
  double half_length, double half_width, double margin, double max_scan_m,
  double * clearance_min, const DistanceField2D * df = nullptr)
{
  double worst = std::numeric_limits<double>::infinity();
  if (poses.empty()) {
    if (clearance_min != nullptr) {*clearance_min = worst;}
    return false;
  }
  if (!gridGeometryOk(g)) {
    if (clearance_min != nullptr) {*clearance_min = 0.0;}
    return true;
  }
  const double hl = half_length + margin;
  const double hw = half_width + margin;
  const auto & probes = footprintProbesCached(hl, hw, g.resolution);
  for (const Pose2D & p : poses) {
    if (detail::footprintCollidesInValidGrid(g, p, probes)) {
      if (clearance_min != nullptr) {*clearance_min = 0.0;}
      return true;
    }
  }

  if (clearance_min == nullptr) {return false;}
  if (df != nullptr && df->valid()) {
    const double radius = std::hypot(hl, hw);
    for (const Pose2D & p : poses) {
      const double distance = df->distanceAt(p.x, p.y);
      const double clearance = std::isfinite(distance) ?
        std::max(0.0, distance - radius) : distance;
      if (clearance < worst) {worst = clearance;}
    }
  } else {
    for (const Pose2D & p : poses) {
      const double clearance = footprintClearance(g, p, half_length, half_width, margin, max_scan_m);
      if (clearance < worst) {worst = clearance;}
    }
  }
  *clearance_min = worst;
  return false;
}

inline bool sweepCollidesWithStartEscape(
  const GridView & g, const std::vector<Pose2D> & poses,
  double half_length, double half_width, double margin, double max_scan_m,
  double start_escape_m, double * clearance_min, const DistanceField2D * df = nullptr)
{
  if (!(start_escape_m > 0.0)) {
    return sweepCollides(g, poses, half_length, half_width, margin, max_scan_m, clearance_min, df);
  }
  double worst = std::numeric_limits<double>::infinity();
  if (poses.empty()) {
    if (clearance_min != nullptr) {*clearance_min = worst;}
    return false;
  }
  if (!gridGeometryOk(g)) {
    if (clearance_min != nullptr) {*clearance_min = 0.0;}
    return true;
  }
  const double hl = half_length + margin;
  const double hw = half_width + margin;
  const auto & probes = footprintProbesCached(hl, hw, g.resolution);
  double s = 0.0;
  for (size_t i = 0; i < poses.size(); ++i) {
    if (i > 0) {
      s += std::hypot(poses[i].x - poses[i - 1].x, poses[i].y - poses[i - 1].y);
    }
    const bool collided = (s <= start_escape_m + 1e-9) ?
      footprintCollidesRelaxingMarginUnknown(g, poses[i], half_length, half_width, margin) :
      detail::footprintCollidesInValidGrid(g, poses[i], probes);
    if (collided) {
      if (clearance_min != nullptr) {*clearance_min = 0.0;}
      return true;
    }
  }

  if (clearance_min == nullptr) {return false;}
  if (df != nullptr && df->valid()) {
    const double radius = std::hypot(hl, hw);
    for (const Pose2D & p : poses) {
      const double distance = df->distanceAt(p.x, p.y);
      const double clearance = std::isfinite(distance) ?
        std::max(0.0, distance - radius) : distance;
      if (clearance < worst) {worst = clearance;}
    }
  } else {
    for (const Pose2D & p : poses) {
      const double clearance = footprintClearance(g, p, half_length, half_width, margin, max_scan_m);
      if (clearance < worst) {worst = clearance;}
    }
  }
  *clearance_min = worst;
  return false;
}

}  // namespace planner
}  // namespace agc_ground

#endif  // AGC_GROUND__FOOTPRINT_CHECKER_HPP_
