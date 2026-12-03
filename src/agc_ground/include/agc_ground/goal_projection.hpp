// 目标可达性：不可通行的 goal 改选到「离自车足够远」的最近可通行点。
// 车脚下唯一候选 → 报 at_car，由调用方判「已到位」（ADR-0048 的目标改选一节）。
// 几何判定不依赖 ROS，可离线单测。
#pragma once

#include <cmath>

#include "agc_ground/footprint_checker.hpp"
#include "agc_ground/occupancy_grid_view.hpp"
#include "agc_ground/planner_types.hpp"

namespace agc_ground
{
namespace planner
{

struct GoalProjection
{
  Pose2D pose;
  double offset_m{0.0};   // 相对原 goal 的位移
  bool projected{false};  // 改选过（原 goal 不可通行）
  bool ok{true};          // false = 投影半径内没有任何可通行候选，原样交回当失败
  bool at_car{false};     // 唯一可通行候选就在到位容差内 → 调用方按「已到位」处理
};

// 扫描顺序**必须确定性**：半径升序、角度 0..2π 等分——同一栅格上的结果可复现。
//
// `keep`：上一次**已采用**的改选结果（没有则传 `nullptr`）。这是**粘滞**（滞回）的唯一入口：
// 只要它还满足「可通行 + 仍在 `max_offset_m` 内 + 离自车超过到位容差」，就**原样沿用**，
// 不按本帧栅格重新扫一遍。
//
// **为什么必须有粘滞**：扫描按半径升序取"第一个可通行点"，而 0.5 m 栅格上障碍边缘的
// log-odds 翻转是常态（感知每 0.5 s 重建一次）。同一原始 goal 于是每拍给出**不同的**改选点
// （实测一轮 48 s 内在 (-3.65,2.77) / (-2.21,1.47) / (-2.70,-0.98) / (-2.50,-1.00) 之间跳），
// 等于给下游一个**每拍漂移的**目标：路径终点跟着换、锚定拼接判定跟着失效，
// 而原始 goal 从头到尾没动过。粘滞把"改选"从"每拍重算"变成"一次性决定、失效才重算"。
inline GoalProjection projectGoalToPassable(
  const GridView & grid, const Pose2D & goal_raw, const Pose2D & car,
  const PlannerParams & p, double max_offset_m, double arrival_tol_m,
  const Pose2D * keep = nullptr)
{
  GoalProjection out;
  out.pose = goal_raw;
  out.pose.yaw = 0.0;
  if (!(max_offset_m > 0.0) || !gridGeometryOk(grid)) {return out;}

  const auto passable = [&](const Pose2D & q) {
      return !footprintCollides(
        grid, q, p.footprint_half_length, p.footprint_half_width, p.footprint_margin);
    };

  // **到达航向必须与搜索的收尾航向同式**，否则同一候选点会"投影说通、搜索说堵"。
  //
  // 搜索把收尾方向定为 `atan2(goal−start)`（即车 → 目标点的行进方向，
  // 见 `kinodynamic_search.hpp` 的「终端航向口径」）。投影这边早先用的是
  // `atan2(原goal − 候选)`（车头对着原目标），两者相差可达数十度——
  // 而 footprint 是 0.5×0.29 m 的矩形，差这点角度就足以让覆盖格整个翻转。
  // 实测后果：投影确认可通行、交给搜索立刻 `goal_collision`（`expanded=0`），
  // 一轮 9 次、每次白烧一拍。这里一律改用**同一式**。
  const auto travelYaw = [&](const Pose2D & q) {
      return std::atan2(q.y - car.y, q.x - car.x);
    };

  // 检查原 goal 时也要用它实际会被采用的航向（不是 0）。
  out.pose.yaw = travelYaw(out.pose);
  if (passable(out.pose)) {return out;}
  int goal_ix, goal_iy;
  if (worldToCell(grid, out.pose.x, out.pose.y, &goal_ix, &goal_iy) &&
    !footprintHits(grid, out.pose, p.footprint_half_length, p.footprint_half_width,
      p.footprint_margin, [](CellBand band) {
        return band == CellBand::kInscribed || band == CellBand::kLethal;
      }))
  {
    // Keep an unobserved goal for frontier planning and the normal stopping checks.
    return out;
  }
  out.pose.yaw = 0.0;

  out.projected = true;
  // ---- 粘滞：沿用上一次已采用的改选点（若它仍然合法）----
  if (keep != nullptr) {
    const double keep_offset = std::hypot(keep->x - goal_raw.x, keep->y - goal_raw.y);
    const double keep_to_car = std::hypot(keep->x - car.x, keep->y - car.y);
    Pose2D kept = *keep;
    kept.yaw = travelYaw(kept);
    if (keep_offset <= max_offset_m + 1e-9 && keep_to_car > arrival_tol_m && passable(kept)) {
      out.pose = kept;
      out.offset_m = keep_offset;
      return out;
    }
  }
  const double step = std::max(grid.resolution, 1e-3);
  const int kDirs = 32;
  GoalProjection at_car_candidate;
  bool have_at_car = false;
  for (double r = step; r <= max_offset_m + 1e-9; r += step) {
    for (int k = 0; k < kDirs; ++k) {
      const double a = 2.0 * M_PI * static_cast<double>(k) / kDirs;
      Pose2D cand;
      cand.x = goal_raw.x + r * std::cos(a);
      cand.y = goal_raw.y + r * std::sin(a);
      // 与搜索同一式（车 → 候选点的行进方向）。
      cand.yaw = travelYaw(cand);
      if (!passable(cand)) {continue;}
      out.offset_m = r;
      if (std::hypot(cand.x - car.x, cand.y - car.y) > arrival_tol_m) {
        out.pose = cand;
        return out;
      }
      if (!have_at_car) {
        have_at_car = true;
        at_car_candidate = out;
        at_car_candidate.pose = cand;
      }
    }
  }
  if (have_at_car) {
    at_car_candidate.at_car = true;
    return at_car_candidate;
  }
  out.ok = false;
  return out;
}

}  // namespace planner
}  // namespace agc_ground
