#ifndef AGC_GROUND__TEST__REPLAY_CHANNEL_SEARCH_HPP_
#define AGC_GROUND__TEST__REPLAY_CHANNEL_SEARCH_HPP_

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <optional>
#include <queue>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include "agc_ground/planner_engine.hpp"

namespace agc_ground::planner::replay
{

using Clock = std::chrono::steady_clock;

struct Gate
{
  int begin;
  int end;
};

struct Guide
{
  int gate{-1};
  std::vector<double> distance;
  std::vector<Pose2D> route;
};

struct ChannelSection
{
  int column{-1};
  std::vector<Gate> gates;
};

// 搜索引导强度（本批消融的唯一两个可调系数）。默认值即现行 B 的取值，
// GUI 与生产路径始终用默认值；只有离线回放的 --open-bias / --gate-deviation
// 会覆盖它们。衰减范围 4 m 与优先级权的其余部分不在本批可调范围内。
struct GuideWeights
{
  double open_bias{3.0};
  double gate_deviation{0.6};
};

inline bool guideCellOpen(const GridView & grid, int x, int y)
{
  const CellBand band = cellBandAt(grid, x, y);
  return band == CellBand::kFree || band == CellBand::kCost;
}

inline ChannelSection findSection(const PlannerSnapshot & snap, const Clock::time_point deadline)
{
  const auto & grid = snap.grid;
  int sx, sy, gx, gy;
  if (!worldToCell(grid, snap.start.x, snap.start.y, &sx, &sy) ||
    !worldToCell(grid, snap.goal.x, snap.goal.y, &gx, &gy) ||
    !guideCellOpen(grid, gx, gy))
  {
    return {};
  }

  ChannelSection section;
  int most_blocked = 0;
  const double midpoint = 0.5 * (sx + gx);
  for (int x = std::min(sx, gx) + 1; x < std::max(sx, gx); ++x) {
    if (Clock::now() >= deadline) {return {};}
    int blocked = 0;
    for (int y = 0; y < grid.height; ++y) {
      if (!guideCellOpen(grid, x, y)) {++blocked;}
    }
    if (blocked > most_blocked || (blocked == most_blocked && blocked > 0 &&
      std::abs(x - midpoint) < std::abs(section.column - midpoint)))
    {
      most_blocked = blocked;
      section.column = x;
    }
  }
  if (section.column < 0) {return section;}

  const double width = 2.0 * (snap.params.footprint_half_width + snap.params.footprint_margin);
  int y = 0;
  while (y < grid.height) {
    if (!guideCellOpen(grid, section.column, y)) {
      ++y;
      continue;
    }
    const int begin = y++;
    while (y < grid.height && guideCellOpen(grid, section.column, y)) {++y;}
    if ((y - begin) * grid.resolution > width) {section.gates.push_back({begin, y});}
  }
  return section;
}

inline int crossingGate(
  const GridView & grid, const ChannelSection & section, const std::vector<Pose2D> & path)
{
  if (section.column < 0 || path.size() < 2) {return -1;}
  const double x = grid.origin_x + (section.column + 0.5) * grid.resolution;
  int gate = -1;
  for (size_t i = 1; i < path.size(); ++i) {
    const auto & a = path[i - 1];
    const auto & b = path[i];
    if ((a.x < x) == (b.x < x)) {continue;}
    if (gate != -1) {return -1;}
    const double y = a.y + (b.y - a.y) * (x - a.x) / (b.x - a.x);
    const double row = (y - grid.origin_y) / grid.resolution;
    for (size_t g = 0; g < section.gates.size(); ++g) {
      if (row >= section.gates[g].begin && row < section.gates[g].end) {
        gate = static_cast<int>(g);
        break;
      }
    }
    if (gate < 0) {return -1;}
  }
  return gate;
}

inline Guide buildGuide(
  const PlannerSnapshot & snap, const ChannelSection & section, int gate,
  const std::vector<uint8_t> & open, const Clock::time_point deadline,
  const GuideWeights & weights = GuideWeights{})
{
  const auto & grid = snap.grid;
  int sx, sy, gx, gy;
  if (!worldToCell(grid, snap.start.x, snap.start.y, &sx, &sy) ||
    !worldToCell(grid, snap.goal.x, snap.goal.y, &gx, &gy))
  {
    return {};
  }
  const auto index = [&](int x, int y) {return y * grid.width + x;};
  const int start = index(sx, sy), goal = index(gx, gy);
  if (!open[start] || !open[goal]) {return {};}
  const Gate target = section.gates[gate];
  const double center = 0.5 * (target.begin + target.end - 1);
  const double resolution = grid.resolution;
  const double inf = std::numeric_limits<double>::infinity();
  Guide guide{gate, std::vector<double>(open.size(), inf), {}};
  std::vector<int> next(open.size(), -1);
  using Entry = std::pair<double, int>;
  std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> pending;
  const auto relax = [&](int from, int nx, int ny, int dx, int dy) {
      const int x = from % grid.width, y = from / grid.width;
      const int neighbor = index(nx, ny);
      if (dx && dy && (!open[index(nx, y)] || !open[index(x, ny)])) {return;}
      const double wall_distance = std::abs(0.5 * (x + nx) - section.column) * resolution;
      const double gate_distance = std::abs(0.5 * (y + ny) - center) * resolution;
      const double bias = weights.gate_deviation *
        std::max(0.0, 1.0 - wall_distance / 4.0) * gate_distance;
      const double candidate = guide.distance[from] +
        (1.0 + bias) * std::hypot(dx, dy) * resolution;
      if (candidate >= guide.distance[neighbor]) {return;}
      guide.distance[neighbor] = candidate;
      next[neighbor] = from;
      pending.emplace(candidate, neighbor);
    };
  guide.distance[goal] = 0.0;
  pending.emplace(0.0, goal);
  while (!pending.empty()) {
    if (Clock::now() >= deadline) {return {};}
    const auto [distance, cell] = pending.top();
    pending.pop();
    if (distance > guide.distance[cell]) {continue;}
    const int x = cell % grid.width, y = cell / grid.width;
    for (int dy = -1; dy <= 1; ++dy) {
      for (int dx = -1; dx <= 1; ++dx) {
        if (dx == 0 && dy == 0) {continue;}
        const int nx = x + dx, ny = y + dy;
        if (nx < 0 || nx >= grid.width || ny < 0 || ny >= grid.height) {continue;}
        if (!open[index(nx, ny)]) {continue;}
        relax(cell, nx, ny, dx, dy);
      }
    }
  }
  if (next[start] < 0) {return {};}
  for (int cell = start; cell != -1; cell = next[cell]) {
    Pose2D pose;
    cellToWorld(grid, cell % grid.width, cell / grid.width, &pose.x, &pose.y);
    guide.route.push_back(pose);
  }
  if (crossingGate(grid, section, guide.route) != gate) {return {};}
  return guide;
}

inline std::vector<uint8_t> guideOpenMask(
  const PlannerSnapshot & snap, const Clock::time_point deadline)
{
  const auto & grid = snap.grid;
  const auto & p = snap.params;
  std::vector<uint8_t> open(static_cast<size_t>(grid.width) * grid.height);
  int start_x = 0, start_y = 0;
  if (!worldToCell(grid, snap.start.x, snap.start.y, &start_x, &start_y)) {return {};}
  for (int y = 0; y < grid.height; ++y) {
    if (Clock::now() >= deadline) {return {};}
    for (int x = 0; x < grid.width; ++x) {
      Pose2D pose;
      cellToWorld(grid, x, y, &pose.x, &pose.y);
      open[y * grid.width + x] = guideCellOpen(grid, x, y) && !footprintCollides(
        grid, pose, p.footprint_half_length, p.footprint_half_width, p.footprint_margin);
    }
  }
  // 起始格只按格档放行：格心足迹是路由代理，停在门边时它会误判关闭整条引导。
  // 真实起点可行性由 SE(2) 搜索的起始复核裁决，掩码不重复否决。
  open[start_y * grid.width + start_x] = guideCellOpen(grid, start_x, start_y);
  return open;
}

inline std::vector<Guide> buildGuides(
  const PlannerSnapshot & snap, const ChannelSection & section, const Clock::time_point deadline,
  const GuideWeights & weights = GuideWeights{})
{
  const auto & grid = snap.grid;
  if (section.gates.size() < 2) {return {};}
  std::vector<int> order(section.gates.size());
  for (size_t i = 0; i < order.size(); ++i) {order[i] = static_cast<int>(i);}
  const auto through_gate_length = [&](int index) {
      const Gate gate = section.gates[index];
      const double x = grid.origin_x + (section.column + 0.5) * grid.resolution;
      const double y = grid.origin_y + 0.5 * (gate.begin + gate.end) * grid.resolution;
      return std::hypot(x - snap.start.x, y - snap.start.y) +
             std::hypot(x - snap.goal.x, y - snap.goal.y);
    };
  std::stable_sort(order.begin(), order.end(), [&](int a, int b) {
      return through_gate_length(a) < through_gate_length(b);
    });
  const auto open = guideOpenMask(snap, deadline);
  if (open.empty()) {return {};}
  std::vector<Guide> guides;
  for (size_t i = 0; i < std::min<size_t>(2, order.size()); ++i) {
    auto guide = buildGuide(snap, section, order[i], open, deadline, weights);
    if (!guide.route.empty()) {
      guides.push_back(std::move(guide));
    } else {
      Guide missing;
      missing.gate = order[i];
      guides.push_back(std::move(missing));
    }
  }
  return guides;
}

inline double priorityBias(
  const GridView & grid, const Guide & guide, const Pose2D & pose,
  const GuideWeights & weights = GuideWeights{})
{
  int x, y;
  if (!worldToCell(grid, pose.x, pose.y, &x, &y)) {return 0.0;}
  double bias = 0.0;
  double total_weight = 0.0;
  const double fx = (pose.x - grid.origin_x) / grid.resolution - 0.5;
  const double fy = (pose.y - grid.origin_y) / grid.resolution - 0.5;
  const int left = static_cast<int>(std::floor(fx)), bottom = static_cast<int>(std::floor(fy));
  for (int iy = bottom; iy <= bottom + 1; ++iy) {
    for (int ix = left; ix <= left + 1; ++ix) {
      if (ix < 0 || ix >= grid.width || iy < 0 || iy >= grid.height) {continue;}
      const double distance = guide.distance[iy * grid.width + ix];
      if (!std::isfinite(distance)) {continue;}
      const double weight = (1.0 - std::abs(ix - fx)) * (1.0 - std::abs(iy - fy));
      bias += weight * distance;
      total_weight += weight;
    }
  }
  const double cell_distance = guide.distance[y * grid.width + x];
  if (total_weight > 0.0) {return weights.open_bias * bias / total_weight;}
  // Grid guidance is undefined here. A finite penalty lets SE(2) leave the grid route.
  return weights.open_bias * (std::isfinite(cell_distance) ? cell_distance :
                (grid.width + grid.height) * grid.resolution);
}

// 单次链直接搜索；双槽首槽取一半上限，复核失败时在槽内最多重试一次。
// 重试与次槽均从请求的剩余预算扣减（ADR-0057）。
struct SlotRun
{
  int retries{0};
  bool retry_triggered{false};
  bool retry_skipped{false};
  std::string retry_reason;
  PathResult result;
  int expansion_limit{0};
  double search_limit_s{0.0};
};

inline SlotRun runSlot(
  HybridAstarSe2Planner & planner, const PlannerSnapshot & snap, const ChannelSection & section,
  const Guide * guide, const DistanceField2D & field, Clock::time_point slot_deadline,
  int expansion_cap, double optimization_cap, bool allow_retry,
  const GuideWeights & weights = GuideWeights{})
{
  SlotRun run;
  int expanded = 0;
  double optimization_s = 0.0;
  // A 是冻结的单次链：一次搜索、无槽内重试。只有 B/S 的槽才有这一机制。
  const int max_retry = allow_retry ? 1 : 0;
  for (int retry = 0; retry <= max_retry; ++retry) {
    auto input = snap;
    input.params.search_time_budget_s = std::chrono::duration<double>(
      slot_deadline - Clock::now()).count();
    input.params.max_expanded_nodes = expansion_cap - expanded;
    input.params.optimization_time_budget_s = std::max(0.0, optimization_cap - optimization_s);
    run.expansion_limit = input.params.max_expanded_nodes;
    run.search_limit_s = input.params.search_time_budget_s;
    if (input.params.search_time_budget_s <= 0.0 || input.params.max_expanded_nodes <= 0) {
      if (retry > 0) {run.retry_skipped = true;}
      break;
    }
    run.retries = retry;
    std::optional<SearchPriorityBias> bias;
    if (guide != nullptr) {
      const double scale = retry == 0 ? 1.0 : 4.0 / 3.0;
      const GridView grid = snap.grid;
      const Guide target = *guide;
      bias = SearchPriorityBias([grid, target, scale, weights](const Pose2D & pose) {
            return scale * priorityBias(grid, target, pose, weights);
          });
    }
    run.result = input.params.search_time_budget_s > 0.0 ?
      planner.plan(input, &field, bias ? &*bias : nullptr) : PathResult{};
    expanded += run.result.expanded_nodes;
    optimization_s += run.result.optimization_time_s;
    if (guide != nullptr && run.result.success &&
      run.result.search_outcome != PlanOutcome::kBestApproach &&
      crossingGate(snap.grid, section, run.result.poses) != guide->gate)
    {
      run.result.success = false;
      run.result.poses.clear();
      run.result.failure = PlanFailure::kValidationFailed;
      run.result.detail = "full path crossed a different gate";
    }
    if (retry == 1) {
      run.result.detail += " [same-slot retry after " + run.retry_reason + "]";
    }
    if (run.result.failure != PlanFailure::kValidationFailed &&
      run.result.failure != PlanFailure::kDynamicsInfeasible)
    {
      break;
    }
    run.retry_reason = toString(run.result.failure);
    if (retry == 0 && allow_retry) {
      const double left = std::chrono::duration<double>(slot_deadline - Clock::now()).count();
      if (left <= 0.0 || expanded >= expansion_cap || optimization_s >= optimization_cap) {
        run.retry_skipped = true;
        break;
      }
      run.retry_triggered = true;
    }
  }
  run.result.expanded_nodes = expanded;
  run.result.optimization_time_s = optimization_s;
  return run;
}


// 单元测试入口：单门引导的单次（可含槽内重试）搜索，语义与 B 的每槽一致。
inline PathResult planGuidedChannel(
  HybridAstarSe2Planner & planner, const PlannerSnapshot & snap,
  const ChannelSection & section, const Guide & guide, const DistanceField2D & field,
  Clock::time_point deadline)
{
  const SlotRun run = runSlot(
    planner, snap, section, &guide, field, deadline, snap.params.max_expanded_nodes,
    snap.params.optimization_time_budget_s, true);
  return run.result;
}

enum class Mode {kBaseline, kUnguidedSplit, kGuided};

struct Attempt
{
  int slot{0};
  int guide_gate{-1};
  int path_gate{-1};
  int expansion_limit{0};
  double search_limit_s{0.0};
  double elapsed_s{0.0};
  int retries{0};
  bool retry_triggered{false};
  bool retry_skipped{false};
  std::string retry_reason;
  PathResult result;
  bool valid{false};
  bool complete{false};
  double travel_s{0.0};
};

struct Comparison
{
  ChannelSection section;
  std::vector<Guide> guides;
  std::vector<Attempt> attempts;
  int selected{-1};
  int expansions{0};
  bool timed_out{false};
  double field_s{0.0};
  double guide_s{0.0};
  double search_s{0.0};
  double elapsed_s{0.0};
  double used_optimization_s{0.0};
  bool search_window_exhausted{false};
  bool admitted{false};
  std::string admission_detail;
  int slots{0};
  bool fallback_to_baseline{false};
};

// 离线准入守卫（等价于 GUI 侧 try_gate 的空引导 / 空距离场拦截）：
// 两条引导都要有非空路线、距离表覆盖整张图、各走自己登记的门、门号不同。
inline std::string admissionCheck(
  const PlannerSnapshot & snap, const ChannelSection & section, const std::vector<Guide> & guides)
{
  if (section.column < 0) {return "no channel section";}
  if (section.gates.size() < 2) {return "fewer than two gates";}
  if (guides.size() < 2) {return "fewer than two guides";}
  const size_t cells = static_cast<size_t>(snap.grid.width) * snap.grid.height;
  int first_gate = -1;
  int sx, sy, gx, gy;
  if (!worldToCell(snap.grid, snap.start.x, snap.start.y, &sx, &sy) ||
    !worldToCell(snap.grid, snap.goal.x, snap.goal.y, &gx, &gy))
  {
    return "start or goal outside grid";
  }
  for (size_t i = 0; i < 2; ++i) {
    const Guide & g = guides[i];
    const std::string tag = "guide " + std::to_string(i) + " ";
    if (g.route.empty()) {return tag + "has empty route";}
    if (g.distance.size() != cells) {return tag + "distance table does not cover the grid";}
    if (!std::isfinite(g.distance[static_cast<size_t>(sy) * snap.grid.width + sx]) ||
      !std::isfinite(g.distance[static_cast<size_t>(gy) * snap.grid.width + gx]))
    {
      return tag + "distance table does not cover endpoints";
    }
    if (g.gate < 0 || static_cast<size_t>(g.gate) >= section.gates.size()) {
      return tag + "gate index out of range";
    }
    if (crossingGate(snap.grid, section, g.route) != g.gate) {
      return tag + "route does not pass its registered gate";
    }
    if (i == 0) {
      first_gate = g.gate;
    } else if (g.gate == first_gate) {
      return "both guides share one gate";
    }
  }
  return "";
}

inline Comparison compare(
  const PlannerSnapshot & snap, Mode mode, Clock::time_point request_start,
  double total_s, double search_s, double optimization_s,
  const GuideWeights & weights = GuideWeights{})
{
  Comparison comparison;
  const auto deadline = request_start + std::chrono::duration_cast<Clock::duration>(
    std::chrono::duration<double>(total_s));
  const auto search_deadline = request_start + std::chrono::duration_cast<Clock::duration>(
    std::chrono::duration<double>(search_s));
  const auto remaining = [](Clock::time_point end) {
      return std::chrono::duration<double>(end - Clock::now()).count();
    };
  DistanceField2D field;
  const auto field_start = Clock::now();
  field.build(snap.grid);
  comparison.field_s = -remaining(field_start);

  // A：测量段省略通道截面与引导计算（冻结口径）。B：先建引导再准入。
  if (mode == Mode::kGuided) {
    const auto guide_start = Clock::now();
    comparison.section = findSection(snap, search_deadline);
    if (validateParams(snap.params).empty() && comparison.section.column >= 0) {
      comparison.guides = buildGuides(snap, comparison.section, search_deadline, weights);
    }
    comparison.guide_s = -remaining(guide_start);
    comparison.admission_detail = admissionCheck(snap, comparison.section, comparison.guides);
    comparison.admitted = comparison.admission_detail.empty();
    comparison.fallback_to_baseline = !comparison.admitted;
  }
  const bool guided = mode == Mode::kGuided && comparison.admitted;
  const bool split = mode == Mode::kUnguidedSplit || guided;
  comparison.slots = split ? 2 : 1;

  HybridAstarSe2Planner planner;
  const auto distance_to_goal = [&](const Pose2D & pose) {
      return std::hypot(snap.goal.x - pose.x, snap.goal.y - pose.y);
    };
  const auto rank = [&](const Attempt & attempt) {
      const double metric = attempt.complete ? attempt.travel_s :
        distance_to_goal(attempt.result.poses.back());
      return std::make_tuple(!attempt.complete, metric, -attempt.result.clearance_min_m);
    };
  const int expansion_budget = snap.params.max_expanded_nodes;
  const auto search_begin = Clock::now();
  for (int slot = 0; slot < comparison.slots; ++slot) {
    const bool first = slot == 0;
    double slot_search_s = remaining(search_deadline);
    int slot_expansions = expansion_budget - comparison.expansions;
    double slot_optimization_s = std::max(0.0, optimization_s - comparison.used_optimization_s);
    if (split && first) {
      slot_search_s = std::min(slot_search_s, search_s / 2.0);
      slot_expansions = expansion_budget / 2;
      slot_optimization_s = optimization_s / 2.0;
    }
    if (slot_search_s <= 0.0 || slot_expansions <= 0) {break;}
    const auto slot_start = Clock::now();
    const auto slot_deadline = slot_start + std::chrono::duration_cast<Clock::duration>(
      std::chrono::duration<double>(slot_search_s));
    const Guide * guide = guided ? &comparison.guides[static_cast<size_t>(slot)] : nullptr;
    const SlotRun run = runSlot(
      planner, snap, comparison.section, guide, field, slot_deadline, slot_expansions,
      slot_optimization_s, split, weights);
    const double elapsed = -remaining(slot_start);
    comparison.expansions += run.result.expanded_nodes;
    comparison.used_optimization_s += run.result.optimization_time_s;
    HybridAstarSe2Planner::ValidateResult validation;
    if (run.result.success) {validation = HybridAstarSe2Planner::validatePath(snap, run.result.poses);}
    const int gate = comparison.section.column >= 0 ?
      crossingGate(snap.grid, comparison.section, run.result.poses) : -1;
    const bool complete = validation.ok && run.result.success &&
      run.result.search_outcome != PlanOutcome::kBestApproach &&
      !run.result.poses.empty() &&
      distance_to_goal(run.result.poses.back()) <= snap.params.goal_position_tolerance_m;
    comparison.attempts.push_back({
      slot, guide != nullptr ? guide->gate : -1, gate,
      run.expansion_limit, run.search_limit_s, elapsed, run.retries, run.retry_triggered,
      run.retry_skipped, run.retry_reason, run.result, validation.ok, complete,
      validation.time_param.total_time_s});
    const auto & trial = comparison.attempts.back();
    if (!trial.valid) {continue;}
    if (comparison.selected < 0 ||
      rank(trial) < rank(comparison.attempts[static_cast<size_t>(comparison.selected)]))
    {
      comparison.selected = slot;
    }
  }
  comparison.search_s = -remaining(search_begin);
  comparison.elapsed_s = -remaining(request_start);
  comparison.timed_out = Clock::now() >= deadline;
  // 搜索窗口耗尽 + 没有可用候选：显式失败，不把「预算用完」记成「无路径」。
  comparison.search_window_exhausted = comparison.selected < 0 && !comparison.timed_out &&
    Clock::now() >= search_deadline;
  if (comparison.timed_out) {comparison.selected = -1;}
  // 诊断用截面：仅 A/S 需要事后归属实际过门，放在计时结束之后，不进测量。
  if (comparison.section.column < 0 && !comparison.attempts.empty()) {
    comparison.section = findSection(snap, Clock::now() + std::chrono::seconds(60));
    if (comparison.section.column >= 0) {
      for (auto & attempt : comparison.attempts) {
        attempt.path_gate = crossingGate(snap.grid, comparison.section, attempt.result.poses);
      }
    }
  }
  return comparison;
}

}  // namespace agc_ground::planner::replay

#endif  // AGC_GROUND__TEST__REPLAY_CHANNEL_SEARCH_HPP_
