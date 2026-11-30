// planner_replay —— 离线回放器：把一份栅格喂给**生产规划器**，输出路径与诊断。
// 这是**可执行工具**，不是测试（与 `safety_replay` 同一定位）。它不订阅任何话题、。

#include <cmath>
#include <chrono>
#include <cstdio>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <locale>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

#include "agc_ground/goal_projection.hpp"
#include "agc_ground/path_continuity.hpp"
#include "agc_ground/planner_engine.hpp"
#include "agc_ground/planner_interface.hpp"
#include "agc_ground/planner_types.hpp"
#include "replay_channel_search.hpp"
#include "replay_path_guidance.hpp"

namespace
{

int fail(const std::string & msg)
{
  std::fprintf(stderr, "planner_replay: %s\n", msg.c_str());
  return 2;
}

#define ASSERT_VALID(cond, msg) do { if (!(cond)) {return fail(msg);} } while (0)

void writeValidationJson(
  std::ostream & out, const agc_ground::planner::PlannerSnapshot & snapshot,
  const std::vector<agc_ground::planner::Pose2D> & poses)
{
  using namespace agc_ground::planner;
  const auto started = std::chrono::steady_clock::now();
  const auto checked = HybridAstarSe2Planner::validatePath(snapshot, poses);
  const double elapsed_ms = std::chrono::duration<double, std::milli>(
    std::chrono::steady_clock::now() - started).count();
  out << "{\"validator_id\":\"agc_se2_sampled_grid_v1\",\"valid\":" <<
    (checked.ok ? "true" : "false") << ",\"reason\":\"" << toString(checked.failure) <<
    "\",\"elapsed_ms\":" << elapsed_ms;
  if (checked.ok) {
    out << ",\"clearance_scan_limit_m\":" << snapshot.params.clearance_target_m * 2.0;
    if (std::isfinite(checked.clearance_min) && checked.clearance_min >= 0.0) {
      out << ",\"clearance_status\":\"measured\",\"minimum_clearance_m\":" << checked.clearance_min;
    } else {
      out << ",\"clearance_status\":\"not_detected_within_scan\",\"minimum_clearance_m\":null";
    }
  }
  out << '}';
}

// 诊断节：逐阶段几何检查证据（不参与搜索决策、不计入任何预算）。用于定位
// 「第一次被拒」：footprint / 走廊含未知 / 曲率 / 角加速度，以及峰值点位置。
void writeTraceJson(
  std::ostream & out, const agc_ground::planner::PlannerSnapshot & snap,
  const std::vector<agc_ground::planner::Pose2D> & poses,
  const agc_ground::planner::HybridAstarSe2Planner::ValidateResult & checked)
{
  using namespace agc_ground::planner;
  const auto & grid = snap.grid;
  out << "{\"n_poses\":" << poses.size() << ",\"ok\":" << (checked.ok ? "true" : "false") <<
    ",\"reason\":\"" << toString(checked.failure) << "\",\"detail\":" <<
    std::quoted(checked.detail) << ",\"unknown_block_index\":" << checked.unknown_block_index <<
    ",\"clearance_min_m\":";
  if (std::isfinite(checked.clearance_min) && checked.clearance_min >= 0.0) {
    out << checked.clearance_min;
  } else {
    out << "null";
  }
  // 峰值：曲率与角加速度的 argmax 点（profile 下标与 poses 下标一一对应）。
  const auto & profile = checked.time_param.profile;
  const size_t n = std::min(profile.size(), poses.size());
  const auto peak = [&](bool curvature, const char * name) {
      double best = -1.0;
      size_t at = 0;
      for (size_t i = 0; i < n; ++i) {
        const double value = std::fabs(curvature ? profile[i].kappa : profile[i].v);
        if (std::isfinite(value) && value > best) {best = value; at = i;}
      }
      out << ",\"" << name << "\":{\"value\":" << (best < 0.0 ? 0.0 : best) <<
        ",\"index\":" << (n == 0 ? 0 : at) << ",\"s_m\":" << (n == 0 ? 0.0 : profile[at].s) <<
        ",\"x_m\":" << (n == 0 ? 0.0 : poses[at].x) <<
        ",\"y_m\":" << (n == 0 ? 0.0 : poses[at].y) <<
        ",\"row\":" << (n == 0 ? 0.0 : (poses[at].y - grid.origin_y) / grid.resolution) << "}";
    };
  peak(true, "peak_curvature");
  // 角加速度峰值：按 ds 段估 |Δω|/Δt，逐段记录段起点位置。
  double best_wa = -1.0, best_wa_s = 0.0, best_wa_x = 0.0, best_wa_y = 0.0;
  for (size_t i = 1; i < n; ++i) {
    const double ds = profile[i].s - profile[i - 1].s;
    if (!(ds > 1e-9)) {continue;}
    const double v0 = profile[i - 1].v, v1 = profile[i].v;
    const double w0 = profile[i - 1].kappa * v0, w1 = profile[i].kappa * v1;
    const double dt = (v0 + v1 > 1e-6) ? (2.0 * ds / (v0 + v1)) : 0.0;
    if (dt <= 1e-9) {continue;}
    const double wa = std::fabs(w1 - w0) / dt;
    if (wa > best_wa) {
      best_wa = wa;
      best_wa_s = profile[i].s;
      best_wa_x = poses[i].x;
      best_wa_y = poses[i].y;
    }
  }
  out << ",\"peak_angular_accel\":{\"value\":" << (best_wa < 0.0 ? 0.0 : best_wa) <<
    ",\"s_m\":" << best_wa_s << ",\"x_m\":" << best_wa_x << ",\"y_m\":" << best_wa_y <<
    ",\"row\":" << (poses.empty() ? 0.0 : (best_wa_y - grid.origin_y) / grid.resolution) << "}";
  out << ",\"max_curvature\":" << checked.time_param.max_curvature <<
    ",\"max_angular_accel\":" << checked.time_param.max_angular_accel <<
    ",\"max_linear_accel\":" << checked.time_param.max_linear_accel <<
    ",\"max_linear_decel\":" << checked.time_param.max_linear_decel <<
    ",\"max_angular_velocity\":" << checked.time_param.max_angular_velocity <<
    ",\"travel_s\":" << checked.time_param.total_time_s << ",\"poses\":";
  out << '[';
  for (size_t i = 0; i < poses.size(); ++i) {
    if (i) {out << ',';}
    out << '[' << poses[i].x << ',' << poses[i].y << ',' << poses[i].yaw << ']';
  }
  out << "]}";
}

void writePoses(std::ostream & out, const std::vector<agc_ground::planner::Pose2D> & poses)
{
  out << '[';
  for (size_t i = 0; i < poses.size(); ++i) {
    if (i) {out << ',';}
    out << '[' << poses[i].x << ',' << poses[i].y << ',' << poses[i].yaw << ']';
  }
  out << ']';
}

void writeComparisonJson(
  std::ostream & out, const agc_ground::planner::replay::Comparison & report,
  double total_s, double search_s, int expansion_limit,
  const agc_ground::planner::replay::GuideWeights & guide_weights)
{
  using namespace agc_ground::planner;
  out << "{\"status\":\"" << (report.timed_out ? "timeout" : report.selected < 0 ? "no_path" :
    report.attempts[report.selected].complete ? "candidate" : "partial") <<
    "\",\"search_window_exhausted\":" <<
    (report.search_window_exhausted ? "true" : "false") <<
    ",\"admitted\":" << (report.admitted ? "true" : "false") <<
    ",\"admission_detail\":" << std::quoted(report.admission_detail) <<
    ",\"fallback_to_baseline\":" << (report.fallback_to_baseline ? "true" : "false") <<
    ",\"slots\":" << report.slots <<
    ",\"search_total_s\":" << report.search_s <<
    ",\"request_elapsed_s\":" << report.elapsed_s <<
    ",\"budget_s\":" << total_s << ",\"search_budget_s\":" << search_s <<
    ",\"expansion_limit\":" << expansion_limit << ",\"expanded_nodes\":" << report.expansions <<
    ",\"guide_weights\":{\"open_bias\":" << guide_weights.open_bias <<
    ",\"gate_deviation\":" << guide_weights.gate_deviation << '}' <<
    ",\"elapsed_s\":" << report.elapsed_s << ",\"distance_field_s\":" << report.field_s <<
    ",\"guide_s\":" << report.guide_s << ",\"selected\":" << report.selected <<
    ",\"section_column\":" << report.section.column << ",\"gates\":[";
  for (size_t i = 0; i < report.section.gates.size(); ++i) {
    if (i) {out << ',';}
    const auto & gate = report.section.gates[i];
    out << '[' << gate.begin << ',' << gate.end << ']';
  }
  out << "],\"guides\":[";
  for (size_t i = 0; i < report.guides.size(); ++i) {
    if (i) {out << ',';}
    out << "{\"gate\":" << report.guides[i].gate << ",\"route\":";
    writePoses(out, report.guides[i].route);
    out << '}';
  }
  out << "],\"attempts\":[";
  for (size_t i = 0; i < report.attempts.size(); ++i) {
    if (i) {out << ',';}
    const auto & trial = report.attempts[i];
    const auto & result = trial.result;
    out << "{\"slot\":" << trial.slot << ",\"retries\":" << trial.retries <<
      ",\"retry_triggered\":" << (trial.retry_triggered ? "true" : "false") <<
      ",\"retry_skipped\":" << (trial.retry_skipped ? "true" : "false") <<
      ",\"retry_reason\":" << std::quoted(trial.retry_reason) <<
      ",\"guide_gate\":" << trial.guide_gate << ",\"path_gate\":" << trial.path_gate <<
      ",\"valid\":" << (trial.valid ? "true" : "false") <<
      ",\"complete\":" << (trial.complete ? "true" : "false") <<
      ",\"expansion_limit\":" << trial.expansion_limit <<
      ",\"search_limit_s\":" << trial.search_limit_s <<
      ",\"elapsed_s\":" << trial.elapsed_s << ",\"travel_s\":" << trial.travel_s <<
      ",\"failure\":\"" << toString(result.failure) << "\",\"strict_search_failure\":\"" <<
      toString(result.strict_search_failure) << "\",\"search_outcome\":\"" <<
      toString(result.search_outcome) << "\",\"detail\":" << std::quoted(result.detail) <<
      ",\"expanded_nodes\":" << result.expanded_nodes << ",\"path_length_m\":" <<
      result.path_length_m << ",\"min_clearance_m\":" << fmt(result.clearance_min_m) <<
      ",\"max_curvature\":" << result.max_curvature << ",\"poses\":";
    writePoses(out, result.poses);
    out << '}';
  }
  out << "]}\n";
}

void writePathGuidanceJson(
  std::ostream & out, const agc_ground::planner::replay::PathGuidanceComparison & report,
  const bool guided_first)
{
  using namespace agc_ground::planner;
  using namespace agc_ground::planner::replay;
  out << "{\"compared\":" << report.compared << ",\"setup_failure\":" <<
    std::quoted(report.setup_failure) << ",\"guided_first\":" << guided_first <<
    ",\"budget_s\":" << kTotalBudgetS << ",\"search_budget_s\":" << kSearchBudgetS <<
    ",\"optimization_budget_s\":" << std::chrono::duration<double>(kOptimizationBudget).count() <<
    ",\"warm_start_iterations\":" << kWarmStartIterations <<
    ",\"warm_start_step\":" << kWarmStartStep << ",\"guided_weight\":" << kGuideWeight <<
    ",\"common_s\":" << report.common_s << ",\"map_s\":" << report.map_s <<
    ",\"routing_s\":" << report.routing_s << ",\"search_s\":" << report.search.elapsed_s <<
    ",\"expanded_nodes\":" << report.search.expanded_nodes << ",\"search_outcome\":\"" <<
    toString(report.search.outcome) << "\",\"search_failure\":\"" <<
    toString(report.search.failure) << "\",\"search_poses\":";
  writePoses(out, report.search.poses);
  const auto write_arm = [&](const char * name, const PathGuidanceArm & arm) {
      const auto & path = arm.path;
      const auto & warm = arm.warm_start;
      out << ",\"" << name << "\":{\"complete\":" << arm.complete <<
        ",\"timed_out\":" << arm.timed_out << ",\"valid\":" << arm.validation.ok <<
        ",\"failure\":\"" << toString(path.failure) << "\",\"outcome\":\"" <<
        toString(path.outcome) << "\",\"detail\":" << std::quoted(path.detail) <<
        ",\"final_review_detail\":" << std::quoted(arm.validation.detail) <<
        ",\"elapsed_s\":" << arm.elapsed_s << ",\"final_review_s\":" << arm.final_review_s <<
        ",\"path_length_m\":";
      if (arm.validation.ok) {
        out << path.path_length_m << ",\"travel_s\":" << arm.validation.time_param.total_time_s <<
          ",\"max_curvature\":" << arm.validation.time_param.max_curvature <<
          ",\"max_angular_accel\":" << arm.validation.time_param.max_angular_accel <<
          ",\"minimum_clearance_m\":";
        if (std::isfinite(arm.validation.clearance_min)) {
          out << arm.validation.clearance_min;
        } else {
          out << "null";
        }
      } else {
        out << "null,\"travel_s\":null,\"max_curvature\":null,\"max_angular_accel\":null,"
          "\"minimum_clearance_m\":null";
      }
      out << ",\"elastic_band_ran\":" << path.optimization_ran <<
        ",\"elastic_band_iterations\":" << path.optimization_iterations <<
        ",\"elastic_band_s\":" << path.optimization_time_s <<
        ",\"elastic_band_stop\":" << std::quoted(path.optimization_stopped_reason) <<
        ",\"warm_start\":{\"elapsed_s\":" << warm.elapsed_s <<
        ",\"iterations\":" << warm.iterations << ",\"stopped\":" << std::quoted(warm.stopped) <<
        ",\"guard_rejections\":" << warm.guard_rejections <<
        ",\"reference_gap_m\":" << warm.reference_gap_m <<
        ",\"max_displacement_m\":" << warm.max_displacement_m << ",\"initial\":";
      writePoses(out, warm.initial);
      out << ",\"candidate\":";
      writePoses(out, warm.candidate);
      out << "},\"poses\":";
      writePoses(out, path.poses);
      out << '}';
    };
  if (report.compared) {
    write_arm("stock", report.stock);
    write_arm("unguided", report.unguided);
    write_arm("guided", report.guided);
  }
  out << "}\n";
}

}  // namespace

int main(int argc, char ** argv)
{
  using namespace agc_ground::planner;

  if (argc == 2 && std::string(argv[1]) == "--list-planners") {
    for (const auto & name : registeredPlanners()) {
      std::printf("%s\n", name.c_str());
    }
    return 0;
  }

  if (argc < 2) {
    std::fprintf(
      stderr,
      "usage: %s <grid.txt> [--planner <id>] [--list-planners]\n"
      "       [--no-corridor] [--no-optimization] [--budget <s>]\n"
      "       [--smooth-window <m>] [--kappa-max <1/m>] [--w-acc-max <rad/s2>]\n"
      "       [--anchor <ahead_m>] [--anchor-from <s>] [--start-speed <m/s>]\n"
      "       [--project-goal <radius_m> <arrival_tol_m>] [--benchmark-json <path>] [--validate-path <poses.txt>]\n"
      "       [--channel-comparison baseline|unguided-split|guided]\n"
      "       [--open-bias <x>] [--gate-deviation <x>] [--trace <path>]\n"
      "       [--path-guide-comparison unguided-first|guided-first]\n", argv[0]);
    return 2;
  }

  PlannerParams params;
  std::string planner_id = kDefaultPlannerId;
  double anchor_ahead = -1.0;
  double anchor_from_s = 1.0;
  double start_speed = 0.0;
  std::string benchmark_json;
  std::optional<double> projection_radius;
  double arrival_tolerance = 0.3;
  std::string validation_path;
  std::optional<replay::Mode> comparison_mode;
  std::optional<bool> path_guide_order;
  replay::GuideWeights guide_weights;
  bool weights_given = false;
  std::string trace_path;
  for (int i = 2; i < argc; ++i) {
    const std::string a = argv[i];
    if (a == "--planner" && i + 1 < argc) {
      planner_id = argv[++i];
    } else if (a == "--list-planners") {
      for (const auto & name : registeredPlanners()) {
        std::printf("%s\n", name.c_str());
      }
      return 0;
    } else if (a == "--no-corridor") {
      params.corridor_enabled = false;
    } else if (a == "--no-optimization") {
      params.optimization_enabled = false;
    } else if (a == "--budget" && i + 1 < argc) {
      params.search_time_budget_s = std::atof(argv[++i]);
    } else if (a == "--smooth-window" && i + 1 < argc) {
      params.smoothing_window_m = std::atof(argv[++i]);
    } else if (a == "--kappa-max" && i + 1 < argc) {
      params.kappa_max = std::atof(argv[++i]);
    } else if (a == "--w-acc-max" && i + 1 < argc) {
      params.w_acc_max = std::atof(argv[++i]);
    } else if (a == "--anchor" && i + 1 < argc) {
      anchor_ahead = std::atof(argv[++i]);
    } else if (a == "--anchor-from" && i + 1 < argc) {
      anchor_from_s = std::atof(argv[++i]);
    } else if (a == "--start-speed" && i + 1 < argc) {
      start_speed = std::atof(argv[++i]);
    } else if (a == "--project-goal" && i + 2 < argc) {
      try {
        size_t end = 0;
        const std::string radius = argv[++i];
        projection_radius = std::stod(radius, &end);
        ASSERT_VALID(end == radius.size() && std::isfinite(*projection_radius) &&
          *projection_radius >= 0.0, "invalid projection radius");
        const std::string tolerance = argv[++i];
        arrival_tolerance = std::stod(tolerance, &end);
        ASSERT_VALID(end == tolerance.size() && std::isfinite(arrival_tolerance) &&
          arrival_tolerance >= 0.0, "invalid arrival tolerance");
      } catch (const std::exception &) {
        return fail("invalid projection arguments");
      }
    } else if (a == "--benchmark-json" && i + 1 < argc) {
      benchmark_json = argv[++i];
    } else if (a == "--validate-path" && i + 1 < argc) {
      validation_path = argv[++i];
    } else if (a == "--path-guide-comparison" && i + 1 < argc) {
      const std::string order = argv[++i];
      ASSERT_VALID(order == "unguided-first" || order == "guided-first", "unknown path guide order");
      path_guide_order = order == "guided-first";
    } else if (a == "--trace" && i + 1 < argc) {
      trace_path = argv[++i];
    } else if (a == "--open-bias" && i + 1 < argc) {
      guide_weights.open_bias = std::atof(argv[++i]);
      weights_given = true;
    } else if (a == "--gate-deviation" && i + 1 < argc) {
      guide_weights.gate_deviation = std::atof(argv[++i]);
      weights_given = true;
    } else if (a == "--channel-comparison" && i + 1 < argc) {
      const std::string mode = argv[++i];
      if (mode == "baseline") {
        comparison_mode = replay::Mode::kBaseline;
      } else if (mode == "unguided-split") {
        comparison_mode = replay::Mode::kUnguidedSplit;
      } else if (mode == "guided") {
        comparison_mode = replay::Mode::kGuided;
      } else {
        return fail("unknown channel comparison mode: " + mode);
      }
    } else {
      return fail("unknown or incomplete option: " + a);
    }
  }

  const auto request_start = std::chrono::steady_clock::now();
  std::ifstream f(argv[1]);
  if (!f) {return fail(std::string("cannot open ") + argv[1]);}

  GridView grid;
  int w = 0, h = 0;
  if (!(f >> grid.resolution >> grid.origin_x >> grid.origin_y >> w >> h)) {
    return fail("bad header");
  }
  ASSERT_VALID(w > 0 && h > 0, "nonpositive grid dimensions");
  if (comparison_mode || path_guide_order) {
    ASSERT_VALID(static_cast<size_t>(w) * h <= 250000,
      "channel comparison grid exceeds 250000 cells");
  }
  grid.width = w;
  grid.height = h;
  grid.frame = "agc_world";
  grid.stamp_s = 0.0;
  std::vector<int8_t> data(static_cast<size_t>(w) * static_cast<size_t>(h), 0);
  for (auto & c : data) {
    int v = 0;
    if (!(f >> v)) {return fail("bad grid data");}
    c = static_cast<int8_t>(v);
  }
  grid.cells = data.data();

  PlannerSnapshot snap;
  snap.grid = grid;
  if (!(f >> snap.start.x >> snap.start.y >> snap.start.yaw)) {
    return fail("bad start pose");
  }
  if (!(f >> snap.goal.x >> snap.goal.y)) {return fail("bad goal pose");}
  snap.goal.yaw = 0.0;
  snap.goal_valid = true;
  snap.authorized = true;
  snap.replan_reason = "replay";
  snap.params = params;
  snap.start_speed = start_speed;
  if (projection_radius) {
    ASSERT_VALID(!comparison_mode && !path_guide_order && gridGeometryOk(grid),
      "invalid grid or comparison mode for goal projection");
    snap.goal = projectGoalToPassable(
      grid, snap.goal, snap.start, params, *projection_radius, arrival_tolerance, nullptr).pose;
  }

  if (path_guide_order) {
    ASSERT_VALID(argc == 4,
      "--path-guide-comparison uses the fixed production defaults and accepts no other options");
    ASSERT_VALID(gridGeometryOk(grid), "invalid path guidance grid");
    std::cout.imbue(std::locale::classic());
    std::cout << std::boolalpha << std::setprecision(std::numeric_limits<double>::max_digits10);
    const auto report = replay::comparePathGuidance(snap, request_start, *path_guide_order);
    writePathGuidanceJson(std::cout, report, *path_guide_order);
    return report.compared ? 0 : 1;
  }

  if (comparison_mode) {
    ASSERT_VALID(
      trace_path.empty() || !benchmark_json.empty() == false,
      "--trace writes its own JSON file and does not combine with --benchmark-json");
    ASSERT_VALID(
      validation_path.empty() && benchmark_json.empty() && anchor_ahead < 0.0,
      "--channel-comparison writes its own JSON and accepts no validation or anchor mode");
    // 引导强度只对多通道臂有意义；强度覆盖只在显式给出时生效，默认即现行 B。
    ASSERT_VALID(
      !weights_given || *comparison_mode == replay::Mode::kGuided,
      "guide weights apply only to --channel-comparison guided");
    ASSERT_VALID(
      std::isfinite(guide_weights.open_bias) && guide_weights.open_bias >= 0.0 &&
      std::isfinite(guide_weights.gate_deviation) && guide_weights.gate_deviation >= 0.0,
      "guide weights must be finite and nonnegative");
    ASSERT_VALID(gridGeometryOk(grid), "invalid channel comparison grid");
    const double search_s = params.search_time_budget_s;
    ASSERT_VALID(std::isfinite(search_s) && search_s > 0.0 && search_s <= 60.0,
      "channel comparison search budget must be in (0, 60] seconds");
    constexpr double optimization_s = 0.35;
    constexpr double validation_reserve_s = 0.25;
    const double total_s = search_s + optimization_s + validation_reserve_s;
    const auto report = replay::compare(
      snap, *comparison_mode, request_start, total_s, search_s, optimization_s, guide_weights);
    std::cout.imbue(std::locale::classic());
    std::cout << std::setprecision(std::numeric_limits<double>::max_digits10);
    writeComparisonJson(
      std::cout, report, total_s, search_s, params.max_expanded_nodes, guide_weights);
    if (!trace_path.empty()) {
      // 诊断旁路：对每个已经跑过的候选各做一次独立几何检查，落盘后结束。
      // 它**在计时结束之后**运行，不计入任何臂的时延。
      std::ofstream trace(trace_path);
      ASSERT_VALID(trace, "cannot create trace JSON");
      trace.imbue(std::locale::classic());
      trace << std::setprecision(std::numeric_limits<double>::max_digits10);
      const char * mode_name = *comparison_mode == replay::Mode::kBaseline ? "baseline" :
        (*comparison_mode == replay::Mode::kUnguidedSplit ? "unguided-split" : "guided");
      trace << "{\"mode\":\"" << mode_name << "\",\"attempts\":[";
      for (size_t i = 0; i < report.attempts.size(); ++i) {
        const auto & trial = report.attempts[i];
        if (i) {trace << ',';}
        trace << "{\"slot\":" << trial.slot << ",\"guide_gate\":" << trial.guide_gate <<
          ",\"path_gate\":" << trial.path_gate << ",\"success\":" <<
          (trial.result.success ? "true" : "false") << ",\"failure\":\"" <<
          toString(trial.result.failure) << "\",\"search_outcome\":\"" <<
          toString(trial.result.search_outcome) << "\",\"expanded_nodes\":" <<
          trial.result.expanded_nodes << ",\"poses\":";
        writePoses(trace, trial.result.poses);
        trace << ",\"validation\":";
        const auto checked = HybridAstarSe2Planner::validatePath(snap, trial.result.poses);
        writeTraceJson(trace, snap, trial.result.poses, checked);
        trace << '}';
      }
      trace << "]}\n";
      trace.close();
      ASSERT_VALID(trace, "cannot write trace JSON");
    }
    return report.selected >= 0 ? 0 : 1;
  }

  if (!validation_path.empty()) {
    ASSERT_VALID(benchmark_json.empty(), "--validate-path writes validation JSON to stdout");
    ASSERT_VALID(gridGeometryOk(grid), "invalid validation grid geometry");
    std::ifstream candidate(validation_path);
    ASSERT_VALID(candidate, "cannot open candidate path");
    std::vector<Pose2D> poses;
    Pose2D pose;
    while (candidate >> pose.x) {
      ASSERT_VALID((candidate >> pose.y >> pose.yaw), "path must contain x y yaw triples");
      ASSERT_VALID(
        std::isfinite(pose.x) && std::isfinite(pose.y) && std::isfinite(pose.yaw),
        "nonfinite path pose");
      poses.push_back(pose);
    }
    ASSERT_VALID(candidate.eof(), "invalid path coordinates");
    std::cout.imbue(std::locale::classic());
    std::cout << std::setprecision(std::numeric_limits<double>::max_digits10);
    writeValidationJson(std::cout, snap, poses);
    std::cout << '\n';
    return 0;
  }

  IPlanner::Ptr planner;
  try {
    planner = createPlanner(planner_id);
  } catch (const std::exception & exc) {
    return fail(exc.what());
  }
  const auto started = std::chrono::steady_clock::now();
  const PathResult r = planner->plan(snap);
  const double elapsed_ms = std::chrono::duration<double, std::milli>(
    std::chrono::steady_clock::now() - started).count();
  if (!benchmark_json.empty()) {
    std::ofstream json(benchmark_json);
    ASSERT_VALID(json, "cannot create benchmark JSON");
    json.imbue(std::locale::classic());
    json << std::setprecision(std::numeric_limits<double>::max_digits10);
    const bool partial = r.success && r.search_outcome == PlanOutcome::kBestApproach;
    const char * status = partial ? "partial" : r.success ? "candidate" :
      r.failure == PlanFailure::kSearchTimeout ? "timeout" : "no_path";
    json << "{\"algorithm\":\"" << planner->name() << "\",\"status\":\"" << status <<
      "\",\"elapsed_ms\":" << elapsed_ms <<
      ",\"failure_reason\":\"" << toString(partial ? r.strict_search_failure : r.failure) <<
      "\",\"search_outcome\":\"" << toString(r.search_outcome) << "\",\"expanded_nodes\":" <<
      r.expanded_nodes << ",\"path\":[";
    for (size_t i = 0; i < r.poses.size(); ++i) {
      if (i) {json << ',';}
      json << '[' << r.poses[i].x << ',' << r.poses[i].y << ']';
    }
    json << "],\"poses\":";
    writePoses(json, r.poses);
    if (r.success) {
      json << ",\"validation\":";
      writeValidationJson(json, snap, r.poses);
    }
    json << "}\n";
    json.close();
    ASSERT_VALID(json, "cannot write benchmark JSON");
  }

  std::printf("algorithm=%s success=%d failure=%s outcome=%s points=%zu raw=%d length=%.3f\n",
    planner->name().c_str(), r.success ? 1 : 0, toString(r.failure), toString(r.outcome),
    r.poses.size(), r.raw_path_points, r.path_length_m);
  std::printf(
    "expanded=%d time_ms=%.1f clearance=%.3f curvature=%.4f signature=%s\n",
    r.expanded_nodes, r.planning_time_s * 1e3, r.clearance_min_m,
    r.max_curvature, r.map_signature.c_str());
  std::printf(
    "dynamics peak: a_acc=%.3f a_dec=%.3f w_acc=%.3f w=%.3f\n",
    r.max_linear_accel, r.max_linear_decel, r.max_angular_accel, r.max_angular_velocity);
  // 优化阶段必须可观测：起跑与否、耗时、迭代数、**为什么回退**（ADR-0048 (q)）。
  std::printf(
    "optimization ran=%d time_ms=%.1f iterations=%d stopped=%s\n",
    r.optimization_ran ? 1 : 0, r.optimization_time_s * 1e3,
    r.optimization_iterations,
    r.optimization_stopped_reason.empty() ? "-" : r.optimization_stopped_reason.c_str());
  if (!r.detail.empty()) {std::printf("detail=%s\n", r.detail.c_str());}

  std::printf("poses=");
  for (size_t i = 0; i < r.poses.size(); ++i) {
    if (i > 0) {std::printf(";");}
    std::printf("%.4f,%.4f,%.4f", r.poses[i].x, r.poses[i].y, r.poses[i].yaw);
  }
  std::printf("\n");

  // ---- 可选：离线对拍「连续锚点」（A1/A2）----
  // 模拟车已沿**首条真实路径**走过 `anchor_from_s` 米，然后从前方锚点补规划后缀并拼接。
  // 输出首点 / 锚点 / 桥段长度 / 接缝夹角 / 拼接后复核，作为 GUI 前的离线证据。
  if (anchor_ahead > 0.0 && r.success && r.poses.size() >= 2) {
    const ArcLengthTable arcs = buildArcLengthTable(r.poses);
    Pose2D car;
    ASSERT_VALID(poseAtArcLength(r.poses, arcs, anchor_from_s, &car), "anchor-from out of path");
    ProjectionOptions popt;
    popt.bounded = true;
    popt.s_hint = anchor_from_s;
    popt.back_m = 1.0;
    popt.forward_m = std::max(anchor_ahead, params.resample_spacing_m);
    popt.max_lateral_error_m = 0.35;
    popt.max_heading_error_rad = 1.2;
    const PathProjection pr = projectOntoPath(r.poses, arcs, car, popt);
    const AnchorDecision ad = selectAnchor(r.poses, arcs, pr, anchor_ahead, 2.0);
    std::printf(
      "anchor: projection_ok=%d s_car=%.3f lateral=%.3f s_anchor=%.3f ahead=%.3f "
      "remaining=%.3f reject=%s\n",
      pr.valid ? 1 : 0, pr.s, pr.lateral_error_m, ad.s_anchor, ad.ahead_m,
      ad.remaining_m, ad.reject.empty() ? "-" : ad.reject.c_str());
    if (!ad.ok) {return 1;}

    const std::vector<Pose2D> bridge = extractByArcLength(
      r.poses, arcs, pr.s, ad.s_anchor, 0.1);
    const SweepReport band = classifySweep(
      snap.grid, bridge, params.footprint_half_length, params.footprint_half_width,
      params.footprint_margin);
    std::printf("anchor bridge: points=%zu length=%.3f band=%s\n",
      bridge.size(), ad.s_anchor - pr.s, toString(band.worst));

    PlannerSnapshot sn2 = snap;
    sn2.start = ad.anchor;
    sn2.replan_reason = "anchor";
    // 后缀从锚点起速 0（保守：旧前缀的剖面不进入 Path，不能把当前车速套到未来锚点）。
    sn2.start_speed = 0.0;
    const PathResult suffix = planner->plan(sn2);
    std::printf("anchor suffix: success=%d failure=%s outcome=%s points=%zu time_ms=%.1f\n",
      suffix.success ? 1 : 0, toString(suffix.failure), toString(suffix.outcome),
      suffix.poses.size(), suffix.planning_time_s * 1e3);
    if (!suffix.success) {return 1;}

    const PathAssembly asm_res = assemblePath(
      r.poses, arcs, pr.s, ad.s_anchor, suffix.poses, 0.1, params.seam_heading_tol_rad);
    std::printf(
      "assembly: ok=%d reject=%s points=%zu bridge=%.3f seam_deg=%.3f first=(%.3f,%.3f) "
      "anchor=(%.3f,%.3f)\n",
      asm_res.ok ? 1 : 0, asm_res.reject.c_str(), asm_res.poses.size(),
      asm_res.bridge_length_m, asm_res.seam_heading_jump_rad * 180.0 / M_PI,
      asm_res.poses.empty() ? 0.0 : asm_res.poses.front().x,
      asm_res.poses.empty() ? 0.0 : asm_res.poses.front().y,
      ad.anchor.x, ad.anchor.y);
    if (!asm_res.ok) {return 1;}

    // 拼接路径必须过**与规划器相同**的发布前复核（不是另写一套）。
    const auto val = HybridAstarSe2Planner::validatePath(snap, asm_res.poses);
    std::printf(
      "assembly validation: ok=%d failure=%s detail=%s curvature=%.4f a_acc=%.3f "
      "a_dec=%.3f w_acc=%.3f\n",
      val.ok ? 1 : 0, toString(val.failure), val.detail.c_str(),
      val.time_param.max_curvature, val.time_param.max_linear_accel,
      val.time_param.max_linear_decel, val.time_param.max_angular_accel);
    if (!val.ok) {return 1;}
  }
  return r.success ? 0 : 1;
}
