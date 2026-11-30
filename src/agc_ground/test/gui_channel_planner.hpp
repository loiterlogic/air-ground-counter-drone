#ifndef AGC_GROUND__TEST__GUI_CHANNEL_PLANNER_HPP_
#define AGC_GROUND__TEST__GUI_CHANNEL_PLANNER_HPP_

#include "replay_channel_search.hpp"

namespace agc_ground::planner::replay
{

class GuiChannelPlanner final : public IPlanner
{
public:
  explicit GuiChannelPlanner(int gate)
  : gate_(gate)
  {
    if (gate < 0 || gate > 1) {throw std::invalid_argument("experiment.gate must be 0 or 1");}
  }

  std::string name() const override {return "gui_channel_hybrid_astar";}

  PathResult plan(const PlannerSnapshot & snapshot) override
  {
    const auto started = Clock::now();
    const auto elapsed = [&]() {
        return std::chrono::duration<double>(Clock::now() - started).count();
      };
    const auto fail = [&](PlanFailure failure, const std::string & detail) {
        PathResult result;
        result.failure = result.strict_search_failure = failure;
        result.replan_reason = snapshot.replan_reason;
        result.planning_time_s = elapsed();
        result.detail = detail;
        return result;
      };
    const auto & grid = snapshot.grid;
    const auto & params = snapshot.params;
    if (!gridGeometryOk(grid) || grid.frame != "agc_world" || !snapshot.authorized ||
      !snapshot.goal_valid || !validateParams(params).empty())
    {
      return planner_.plan(snapshot);
    }
    const auto deadline = started + std::chrono::duration_cast<Clock::duration>(
      std::chrono::duration<double>(params.search_time_budget_s));
    if (section_.column < 0) {
      auto section = findSection(snapshot, deadline);
      if (section.gates.size() == 2) {section_ = std::move(section);}
    }
    if (Clock::now() >= deadline) {
      return fail(PlanFailure::kSearchTimeout, "GUI channel setup exceeded search budget");
    }
    if (section_.column < 0) {
      return fail(PlanFailure::kSearchExhausted, "GUI fixture has no two-gate section");
    }

    const double section_x = grid.origin_x + (section_.column + 0.5) * grid.resolution;
    const bool cross_section = (snapshot.start.x < section_x) != (snapshot.goal.x < section_x);
    auto input = snapshot;
    auto run_same_side = [&]() {
        input.params.search_time_budget_s -= elapsed();
        if (input.params.search_time_budget_s <= 0.0) {
          return fail(PlanFailure::kSearchTimeout, "GUI channel setup exceeded search budget");
        }
        auto result = planner_.plan(input);
        result.planning_time_s = elapsed();
        result.detail += " [experiment gate=" + std::to_string(gate_) + ", same-side baseline]";
        return result;
      };
    if (!cross_section) {return run_same_side();}

    const auto guides = buildGuides(snapshot, section_, deadline);
    if (Clock::now() >= deadline) {
      return fail(PlanFailure::kSearchTimeout, "GUI channel guide exceeded search budget");
    }
    DistanceField2D field;
    field.build(grid);
    const auto try_gate = [&](int gate, const PlannerSnapshot & input) {
        const auto guide = std::find_if(guides.begin(), guides.end(), [&](const auto & path) {
            return path.gate == gate;
          });
        // 空 route = buildGuide 拒绝（例如锚点起点正好落在 section 列格心，
        // crossingGate 的严格不等号不计该次穿越）。必须按「无引导」处理，
        // 否则 planGuidedChannel 会用空 distance 建启发式 → 越界/段错误。
        if (guide == guides.end() || guide->route.empty() || guide->distance.empty()) {
          PathResult missing = fail(
            PlanFailure::kSearchExhausted, "GUI fixture cannot guide gate " + std::to_string(gate));
          return missing;
        }
        return planGuidedChannel(planner_, input, section_, *guide, field, deadline);
      };
    PathResult preferred = try_gate(gate_, snapshot);
    preferred.planning_time_s = elapsed();
    preferred.detail += " [experiment gate=" + std::to_string(gate_) + ", guided]";
    if (preferred.success || gate_ != 0 || Clock::now() >= deadline)
    {
      return preferred;
    }

    if (preferred.failure != PlanFailure::kValidationFailed &&
      preferred.failure != PlanFailure::kDynamicsInfeasible)
    {
      return preferred;
    }
    auto fallback_snapshot = snapshot;
    fallback_snapshot.params.max_expanded_nodes -= preferred.expanded_nodes;
    if (fallback_snapshot.params.max_expanded_nodes <= 0) {return preferred;}
    auto fallback = try_gate(1, fallback_snapshot);
    fallback.expanded_nodes += preferred.expanded_nodes;
    fallback.planning_time_s = elapsed();
    fallback.detail = "gate0 rejected (" + std::string(toString(preferred.failure)) + ": " +
      preferred.detail + ", expanded=" + std::to_string(preferred.expanded_nodes) +
      ", planning_s=" + std::to_string(preferred.planning_time_s) + "); gate1 candidate: " +
      fallback.detail + ", expanded=" + std::to_string(fallback.expanded_nodes - preferred.expanded_nodes) +
      ", request_expanded=" + std::to_string(fallback.expanded_nodes) +
      ", remaining_expansion_limit=" + std::to_string(fallback_snapshot.params.max_expanded_nodes) +
      " [online gate fallback 0->1]";
    return fallback;
  }

private:
  const int gate_;
  ChannelSection section_;
  HybridAstarSe2Planner planner_;
};

}  // namespace agc_ground::planner::replay

#endif  // AGC_GROUND__TEST__GUI_CHANNEL_PLANNER_HPP_
