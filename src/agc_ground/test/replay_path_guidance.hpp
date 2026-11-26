#ifndef AGC_GROUND__TEST__REPLAY_PATH_GUIDANCE_HPP_
#define AGC_GROUND__TEST__REPLAY_PATH_GUIDANCE_HPP_

#include <optional>

#include "agc_ground/path_continuity.hpp"
#include "replay_channel_search.hpp"

namespace agc_ground::planner::replay
{

using TranslationSpan = std::pair<size_t, size_t>;

inline std::vector<TranslationSpan> translationSpans(const std::vector<Pose2D> & path)
{
  std::vector<TranslationSpan> spans;
  size_t first = 0;
  for (size_t i = 1; i < path.size(); ++i) {
    if (std::hypot(path[i].x - path[i - 1].x, path[i].y - path[i - 1].y) >= 1e-3) {continue;}
    if (i - first >= 2) {spans.emplace_back(first, i);}
    first = i;
  }
  if (path.size() - first >= 2) {spans.emplace_back(first, path.size());}
  return spans;
}

inline std::vector<Pose2D> alignReference(
  const std::vector<Pose2D> & initial, const std::vector<Pose2D> & raw,
  const std::vector<TranslationSpan> & spans)
{
  const auto raw_spans = translationSpans(raw);
  if (spans.size() != raw_spans.size()) {return {};}
  auto aligned = initial;
  for (size_t k = 0; k < spans.size(); ++k) {
    const auto [first, end] = spans[k];
    const auto [raw_first, raw_end] = raw_spans[k];
    const std::vector<Pose2D> span(initial.begin() + first, initial.begin() + end);
    const std::vector<Pose2D> reference(raw.begin() + raw_first, raw.begin() + raw_end);
    const auto at_same_position = [](const Pose2D & a, const Pose2D & b) {
        return std::hypot(a.x - b.x, a.y - b.y) < 1e-3;
      };
    if (!at_same_position(span.front(), reference.front()) ||
      !at_same_position(span.back(), reference.back()))
    {
      return {};
    }
    const auto a = buildArcLengthTable(span);
    const auto b = buildArcLengthTable(reference);
    for (size_t i = 1; i + 1 < span.size(); ++i) {
      if (!poseAtArcLength(reference, b, a.s[i] / a.length * b.length, &aligned[first + i])) {
        return {};
      }
    }
  }
  return aligned;
}

inline constexpr int kWarmStartIterations = 40;
inline constexpr double kWarmStartStep = 0.04;
inline constexpr double kGuideWeight = 0.25;
inline constexpr double kTotalBudgetS = 3.6;
inline constexpr double kSearchBudgetS = 3.0;
inline constexpr std::chrono::milliseconds kOptimizationBudget{350};

struct WarmStart
{
  std::vector<Pose2D> initial;
  std::vector<Pose2D> candidate;
  std::string stopped{"not_reached"};
  double reference_gap_m{0.0};
  double max_displacement_m{0.0};
  double elapsed_s{0.0};
  int iterations{0};
  int guard_rejections{0};
};

inline void warmStart(
  const PlannerSnapshot & snap, const std::vector<Pose2D> & raw, double guide_weight,
  Clock::time_point deadline, WarmStart & report)
{
  const auto & initial = report.initial;
  const auto spans = translationSpans(initial);
  const auto reference = alignReference(initial, raw, spans);
  for (size_t i = 0; i < reference.size(); ++i) {
    report.reference_gap_m = std::max(report.reference_gap_m,
      std::hypot(reference[i].x - initial[i].x, reference[i].y - initial[i].y));
  }
  if (spans.empty() || (guide_weight > 0 && report.reference_gap_m <= 1e-6)) {
    report.stopped = "ineffective_reference";
    return;
  }

  auto path = initial;
  report.stopped = "iteration_limit";
  for (int iteration = 0; iteration < kWarmStartIterations; ++iteration) {
    if (Clock::now() >= deadline) {
      report.stopped = "budget";
      return;
    }
    std::vector<double> gx(path.size(), 0.0), gy(path.size(), 0.0);
    // Gradient of half the sum of squared second differences on each translation span.
    for (const auto & [first, end] : spans) {
      for (size_t i = first + 1; i + 1 < end; ++i) {
        const double dx = path[i - 1].x - 2.0 * path[i].x + path[i + 1].x;
        const double dy = path[i - 1].y - 2.0 * path[i].y + path[i + 1].y;
        gx[i - 1] += dx; gx[i] -= 2.0 * dx; gx[i + 1] += dx;
        gy[i - 1] += dy; gy[i] -= 2.0 * dy; gy[i + 1] += dy;
      }
    }
    auto candidate = path;
    for (const auto & [first, end] : spans) {
      for (size_t i = first + 1; i + 1 < end; ++i) {
        if (guide_weight > 0) {
          gx[i] += guide_weight * (path[i].x - reference[i].x);
          gy[i] += guide_weight * (path[i].y - reference[i].y);
        }
        double step = kWarmStartStep;
        const double gradient = std::hypot(gx[i], gy[i]);
        if (step * gradient > snap.params.optimization_max_step_m) {
          step = snap.params.optimization_max_step_m / gradient;
        }
        candidate[i].x -= step * gx[i];
        candidate[i].y -= step * gy[i];
      }
    }
    KinodynamicSearch::normalizeTerminalHeading(&candidate);
    const auto & p = snap.params;
    if (sweepCollides(snap.grid, candidate, p.footprint_half_length, p.footprint_half_width,
        p.footprint_margin, 0.0, nullptr))
    {
      ++report.guard_rejections;
      report.stopped = "footprint_guard";
      break;
    }
    path = std::move(candidate);
    ++report.iterations;
  }
  if (Clock::now() >= deadline) {
    report.stopped = "budget";
    return;
  }
  for (size_t i = 0; i < path.size(); ++i) {
    report.max_displacement_m = std::max(report.max_displacement_m,
      std::hypot(path[i].x - initial[i].x, path[i].y - initial[i].y));
  }
  if (report.max_displacement_m > 1e-6) {
    report.candidate = std::move(path);
  } else if (report.guard_rejections == 0) {
    report.stopped = "no_displacement";
  }
}

struct PathGuidanceArm
{
  PathResult path;
  HybridAstarSe2Planner::ValidateResult validation;
  WarmStart warm_start;
  double elapsed_s{0.0};
  double final_review_s{0.0};
  bool timed_out{false};
  bool complete{false};
};

struct PathGuidanceComparison
{
  std::string setup_failure;
  SearchOutput search;
  PathGuidanceArm stock;
  PathGuidanceArm unguided;
  PathGuidanceArm guided;
  double map_s{0.0};
  double routing_s{0.0};
  double common_s{0.0};
  bool compared{false};
};

inline PathGuidanceComparison comparePathGuidance(
  PlannerSnapshot snap, const Clock::time_point request_start, bool guided_first)
{
  PathGuidanceComparison report;
  const auto seconds = [](Clock::duration d) {return std::chrono::duration<double>(d).count();};
  const auto duration = [](double s) {
      return std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(s));
    };
  const auto search_deadline = request_start + duration(kSearchBudgetS);
  const auto map_start = Clock::now();
  DistanceField2D field;
  field.build(snap.grid);
  const auto routing_start = Clock::now();
  report.map_s = seconds(routing_start - map_start);
  const auto section = findSection(snap, search_deadline);
  if (section.gates.size() != 1) {
    report.setup_failure = "expected exactly one gate";
    return report;
  }
  const auto mask = guideOpenMask(snap, search_deadline);
  const auto guide = mask.empty() ? Guide{} : buildGuide(snap, section, 0, mask, search_deadline);
  const auto search_start = Clock::now();
  report.routing_s = seconds(search_start - routing_start);
  if (guide.route.empty() || search_start >= search_deadline) {
    report.setup_failure = "single-gate reference search unavailable";
    return report;
  }
  const SearchPriorityBias bias = [&](const Pose2D & p) {return priorityBias(snap.grid, guide, p);};
  auto search_params = snap.params;
  search_params.search_time_budget_s = seconds(search_deadline - search_start);
  report.search = KinodynamicSearch().search(
    {snap.grid, snap.start, snap.goal, search_params, &field, &bias});
  if (report.search.failure != PlanFailure::kNone ||
    report.search.outcome == PlanOutcome::kBestApproach ||
    crossingGate(snap.grid, section, report.search.poses) != 0 ||
    Clock::now() >= search_deadline)
  {
    report.setup_failure = "no complete search candidate through gate 0 within budget";
    return report;
  }
  const auto common_elapsed = Clock::now() - request_start;
  report.common_s = seconds(common_elapsed);

  snap.params.optimization_time_budget_s = seconds(kOptimizationBudget);
  const auto run_arm = [&](PathGuidanceArm & arm, std::optional<double> weight) {
      // Each arm is charged the same frozen map preparation and search time.
      const auto start = Clock::now() - common_elapsed;
      const auto deadline = start + duration(kTotalBudgetS);
      HybridAstarSe2Planner::SmoothingCandidate warm;
      if (weight) {
        warm = [&](const auto & initial) {
            const auto warm_begin = Clock::now();
            auto & stats = arm.warm_start;
            stats.initial = initial;
            warmStart(snap, report.search.poses, *weight,
              std::min(deadline, warm_begin + kOptimizationBudget), stats);
            stats.elapsed_s = seconds(Clock::now() - warm_begin);
            return stats.candidate;
          };
      }
      arm.path = HybridAstarSe2Planner::finishSearch(
        snap, report.search, field, start, kTotalBudgetS, warm);
      const auto final_review_start = Clock::now();
      if (arm.path.success && final_review_start < deadline) {
        arm.validation = HybridAstarSe2Planner::validatePath(snap, arm.path.poses);
      }
      const bool complete = arm.validation.ok &&
        arm.path.outcome != PlanOutcome::kBestApproach &&
        crossingGate(snap.grid, section, arm.path.poses) == 0 &&
        std::hypot(arm.path.poses.back().x - snap.goal.x, arm.path.poses.back().y - snap.goal.y) <=
        snap.params.goal_position_tolerance_m;
      const auto end = Clock::now();
      arm.final_review_s = seconds(end - final_review_start);
      arm.elapsed_s = seconds(end - start);
      arm.timed_out = end >= deadline;
      arm.complete = !arm.timed_out && complete;
    };
  run_arm(report.stock, std::nullopt);
  if (guided_first) {
    run_arm(report.guided, kGuideWeight);
    run_arm(report.unguided, 0.0);
  } else {
    run_arm(report.unguided, 0.0);
    run_arm(report.guided, kGuideWeight);
  }
  report.compared = true;
  return report;
}

}  // namespace agc_ground::planner::replay

#endif  // AGC_GROUND__TEST__REPLAY_PATH_GUIDANCE_HPP_
