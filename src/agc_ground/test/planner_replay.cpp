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
#include <sstream>
#include <string>
#include <vector>

#include "agc_ground/path_continuity.hpp"
#include "agc_ground/planner_engine.hpp"
#include "agc_ground/planner_interface.hpp"
#include "agc_ground/planner_types.hpp"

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

}  // namespace

int main(int argc, char ** argv)
{
  using namespace agc_ground::planner;

  if (argc < 2) {
    std::fprintf(
      stderr,
      "usage: %s <grid.txt> [--no-corridor] [--no-optimization] [--budget <s>]\n"
      "       [--smooth-window <m>] [--kappa-max <1/m>] [--w-acc-max <rad/s2>]\n"
      "       [--anchor <ahead_m>] [--anchor-from <s>] [--start-speed <m/s>]\n"
      "       [--benchmark-json <path>] [--validate-path <poses.txt>]\n", argv[0]);
    return 2;
  }

  PlannerParams params;
  double anchor_ahead = -1.0;
  double anchor_from_s = 1.0;
  double start_speed = 0.0;
  std::string benchmark_json;
  std::string validation_path;
  for (int i = 2; i < argc; ++i) {
    const std::string a = argv[i];
    if (a == "--no-corridor") {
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
    } else if (a == "--benchmark-json" && i + 1 < argc) {
      benchmark_json = argv[++i];
    } else if (a == "--validate-path" && i + 1 < argc) {
      validation_path = argv[++i];
    } else {
      return fail("unknown or incomplete option: " + a);
    }
  }

  std::ifstream f(argv[1]);
  if (!f) {return fail(std::string("cannot open ") + argv[1]);}

  GridView grid;
  int w = 0, h = 0;
  if (!(f >> grid.resolution >> grid.origin_x >> grid.origin_y >> w >> h)) {
    return fail("bad header");
  }
  ASSERT_VALID(w > 0 && h > 0, "nonpositive grid dimensions");
  grid.width = w;
  grid.height = h;
  grid.frame = "world";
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

  auto planner = createPlanner();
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
    json << "{\"status\":\"" << status << "\",\"elapsed_ms\":" << elapsed_ms <<
      ",\"failure_reason\":\"" << toString(partial ? r.strict_search_failure : r.failure) <<
      "\",\"search_outcome\":\"" << toString(r.search_outcome) << "\",\"expanded_nodes\":" <<
      r.expanded_nodes << ",\"path\":[";
    for (size_t i = 0; i < r.poses.size(); ++i) {
      if (i) {json << ',';}
      json << '[' << r.poses[i].x << ',' << r.poses[i].y << ']';
    }
    json << ']';
    if (r.success) {
      json << ",\"validation\":";
      writeValidationJson(json, snap, r.poses);
    }
    json << "}\n";
    json.close();
    ASSERT_VALID(json, "cannot write benchmark JSON");
  }

  std::printf("success=%d failure=%s outcome=%s points=%zu raw=%d length=%.3f\n",
    r.success ? 1 : 0, toString(r.failure), toString(r.outcome),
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
