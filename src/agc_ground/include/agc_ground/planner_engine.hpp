// planner_engine —— 四阶段编排，输出纯 `PathResult`（纯逻辑，不 include ROS）。
// 原始路径也不合格才整次失败 —— 这个「回退一层」的语义必须保留。
// 见 ADR-0048。

#ifndef AGC_GROUND__PLANNER_ENGINE_HPP_
#define AGC_GROUND__PLANNER_ENGINE_HPP_

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <limits>
#include <string>
#include <vector>

#include "agc_ground/distance_field_2d.hpp"
#include "agc_ground/footprint_checker.hpp"
#include "agc_ground/kinodynamic_search.hpp"
#include "agc_ground/path_time_parameterizer.hpp"
#include "agc_ground/planner_interface.hpp"
#include "agc_ground/planner_types.hpp"
#include "agc_ground/spline_optimizer_2d.hpp"

namespace agc_ground
{
namespace planner
{

// Hybrid A* 在 SE(2) 上的差速车规划器。
class HybridAstarSe2Planner : public IPlanner
{
public:
  std::string name() const override {return kDefaultPlannerId;}

  std::string validateConfig(const PlannerParams & p) const override
  {
    return validateParams(p);
  }

  PathResult plan(const PlannerSnapshot & snap) override
  {
    return plan(snap, nullptr, nullptr);
  }

  PathResult plan(
    const PlannerSnapshot & snap, const DistanceField2D * prepared_field,
    const SearchPriorityBias * priority_bias)
  {
    PathResult res;
    // wall_clock_ok: diagnostics and the realtime-only deadline.
    const auto t0 = std::chrono::steady_clock::now();
    const PlannerParams & p = snap.params;
    res.replan_reason = snap.replan_reason;

    // ================= 阶段 A：规划前检查 =================
    // 参数自洽性（**先于**任何几何检查）：参数组合矛盾时，失败现象会伪装成
    // 完全无关的形式（转弯半径 < 1/kappa_max 表现为"接缝不连续"）。
    {
      const std::string perr = validateParams(p);
      if (!perr.empty()) {
        return fail(res, PlanFailure::kParamInvalid, perr);
      }
    }
    if (!gridGeometryOk(snap.grid)) {
      return fail(res, PlanFailure::kNoMap, "grid geometry invalid");
    }
    if (snap.grid.frame != "agc_world") {
      return fail(
        res, PlanFailure::kFrameMismatch,
        "frame='" + snap.grid.frame + "' expected 'agc_world'");
    }
    if (!snap.authorized) {
      return fail(res, PlanFailure::kNotAuthorized, "task state does not permit planning");
    }
    if (!snap.goal_valid) {
      return fail(res, PlanFailure::kGoalInvalid, "goal_info valid=false");
    }

    // ================= 阶段 B：搜索 =================
    // 距离场在这里就建（不只给优化用）：搜索的离障代价查表比逐圈扫描快一个数量级。
    // 逐圈版本 ~1 ms/节点，3 s 预算只够 3 千节点，34 m 绕障路线直接超时。
    DistanceField2D df;
    if (prepared_field == nullptr) {
      df.build(snap.grid);
      prepared_field = &df;
    }

    SearchInput si;
    si.grid = snap.grid;
    si.start = snap.start;
    si.goal = snap.goal;
    si.params = p;
    si.distance_field = prepared_field->valid() ? prepared_field : nullptr;
    si.priority_bias = priority_bias;
    KinodynamicSearch search;
    const SearchOutput so = search.search(si);
    return finishSearch(
      snap, so, *prepared_field, t0, p.search_time_budget_s + p.optimization_time_budget_s);
  }

  // Replay can reuse one search result and try a smoothing alternative before the first review.
  using SmoothingCandidate = std::function<std::vector<Pose2D>(const std::vector<Pose2D> &)>;
  static PathResult finishSearch(
    const PlannerSnapshot & snap, const SearchOutput & so, const DistanceField2D & field,
    // wall_clock_ok: diagnostics and the realtime-only deadline origin.
    std::chrono::steady_clock::time_point t0, double budget_s,
    const SmoothingCandidate & smoothing_candidate = {})
  {
    const PlannerParams & p = snap.params;
    PathResult res;
    res.replan_reason = snap.replan_reason;
    res.expanded_nodes = so.expanded_nodes;
    res.search_outcome = so.outcome;
    const bool goal_was_unknown = so.goal_was_unknown;
    res.strict_search_failure = so.strict_search_failure == PlanFailure::kNone ?
      so.failure : so.strict_search_failure;
    if (so.failure != PlanFailure::kNone) {
      res.planning_time_s = elapsed(t0);
      return fail(res, so.failure, so.detail);
    }
    if (so.poses.size() < 2) {
      return fail(res, PlanFailure::kValidationFailed, "search produced <2 poses");
    }
    res.raw_path_points = static_cast<int>(so.poses.size());

    // ================= 阶段 C：重采样 + 平滑 + 去冗余 =================
    // 不能直接把栅格节点中心连成折线交给消费者 —— 那会产生差速车无法执行的尖角
    // （ADR-0048）。重采样让点间距均匀，航向取切线。
    //
    // **平滑是路径构造的一部分，不是可选项**：Hybrid A* 的回溯路径是分段圆弧拼接，
    // 曲率在基元边界处跳变，角加速度复核会把它算成几十 rad/s²（ 16.9 vs 上限 2.0）。
    // 不平滑则搜索路径永远过不了动力学复核，与 ADR-0048「优化失败回退到搜索
    // 原始路径」矛盾。见 `smoothPathMovingAverage` 的注释。
    const double start_escape_m = startMarginUnknownEscapeDist(
      snap.grid, snap.start, p.footprint_half_length, p.footprint_half_width, p.footprint_margin);
    const auto collides = [&](const Pose2D & q) {
        if (start_escape_m > 0.0 &&
          std::hypot(q.x - snap.start.x, q.y - snap.start.y) <= start_escape_m)
        {
          return footprintCollidesRelaxingMarginUnknown(
            snap.grid, q, p.footprint_half_length, p.footprint_half_width, p.footprint_margin);
        }
        return footprintCollides(
          snap.grid, q, p.footprint_half_length, p.footprint_half_width, p.footprint_margin);
      };
    const int smooth_hw = std::max(
      1, static_cast<int>(std::lround(p.smoothing_window_m / std::max(p.resample_spacing_m, 1e-3))));

    // 重采样也要**带碰撞守卫**：它在原折线上插值取点，弦切内角。
    // `sparse_map` 的绕障拐角会因此被切进障碍 —— 那会把一条本来已复核通过的
    // 搜索路径判成 `footprint collision`（原因不在搜索、不在平滑）。
    auto sampled =
      resampleByArcLengthGuarded(so.poses, p.resample_spacing_m, collides);
    if (sampled.size() < 2) {sampled = so.poses;}
    const auto smooth_and_resample = [&](int half_window) {
        auto smoothed = smoothPathMovingAverageGuarded(
          sampled, p.smoothing_passes, half_window, collides, p.resample_spacing_m);
        return resampleByArcLengthGuarded(smoothed, p.resample_spacing_m, collides);
      };
    auto search_path = smooth_and_resample(smooth_hw);
    // 搜索路径必须先通过最终复核，否则谈不上「优化失败时回退」。
    std::vector<Pose2D> alternative;
    const bool wall_budget = p.budget_mode == BudgetMode::kWallTime;
    const auto can_continue = [&]() {return !wall_budget || elapsed(t0) < budget_s;};
    double warm_start_s = 0.0;
    if (smoothing_candidate && can_continue()) {
      // wall_clock_ok: smoothing elapsed time, used for allocation only in realtime.
      const auto smoothing_begin = std::chrono::steady_clock::now();
      alternative = smoothing_candidate(sampled);
      warm_start_s = elapsed(smoothing_begin);
    }
    auto raw_val = validatePath(snap, search_path);
    std::string smoothing_fallback;
    // 回退链全失败时必须留下**每个候选**的结论，否则「曲率超限」无法区分是平滑残差还是
    // 几何真超限（原始折线的失败原因会被默认候选的 detail 覆盖掉）。
    std::string fallback_reject;
    if (!raw_val.ok && !alternative.empty() && can_continue()) {
      auto candidate = resampleByArcLengthGuarded(alternative, p.resample_spacing_m, collides);
      auto candidate_val = validatePath(snap, candidate);
      if (candidate_val.ok) {
        search_path = std::move(candidate);
        raw_val = std::move(candidate_val);
        smoothing_fallback = "additional smoothing candidate";
      } else {
        fallback_reject = "additional smoothing candidate: " + candidate_val.detail;
      }
    }
    if (!raw_val.ok) {
      const int smaller_window = smooth_hw / 2;
      // 最后再试**搜索回溯的原始折线**：基元曲率 <= kappa_max，若连它也超限，
      // 那超限只会来自平滑/重采样本身（折角）——降窗与取消平滑都试过之后，
      // 原始折线是唯一还没被判过的几何。
      std::vector<std::pair<std::string, std::vector<Pose2D>>> alternatives;
      for (const int half_window : {smaller_window, 0}) {
        alternatives.emplace_back(
          half_window > 0 ? "reduced smoothing window" : "validated unsmoothed search path",
          half_window > 0 ? smooth_and_resample(half_window) : sampled);
      }
      alternatives.emplace_back("raw search polyline", so.poses);
      for (auto & cand : alternatives) {
        if (wall_budget && elapsed(t0) >= budget_s) {
          fallback_reject += (fallback_reject.empty() ? "" : "; ") + cand.first +
            ": skipped (budget)";
          break;
        }
        auto alternative_val = validatePath(snap, cand.second);
        if (alternative_val.ok) {
          search_path = std::move(cand.second);
          raw_val = std::move(alternative_val);
          smoothing_fallback = cand.first;
          break;
        }
        fallback_reject += (fallback_reject.empty() ? "" : "; ") + cand.first + ": " +
          alternative_val.detail;
      }
    }
    // 已观测的目标也可能处于未知阴影之后。已有的前沿候选因制动视界内的未知格
    // 被拒时，可以提交更靠近目标且通过同一复核的前缀，由后续地图更新续接。
    // 按去重后的真实下标截断，同时尝试降窗和原始候选的前缀。
    bool partial_truncated = false;
    if (!raw_val.ok && (goal_was_unknown || so.outcome == PlanOutcome::kBestApproach)) {
      auto try_truncate = [&](const std::vector<Pose2D> & cand, const ValidateResult & val) {
          if (val.unknown_block_index <= 0) {return false;}
          std::vector<Pose2D> dedup = removeDuplicates(cand);
          const int cut = static_cast<int>(dedup.size()) - 1;
          const int keep = std::min(val.unknown_block_index, cut);
          if (keep < 2) {return false;}
          std::vector<Pose2D> partial(dedup.begin(), dedup.begin() + keep);
          // The partial-path consumer requires net progress toward the goal,
          // except on certified unknown-goal frontier detours escaping a local minimum.
          const auto goal_distance = [&](const Pose2D & pose) {
              return std::hypot(pose.x - snap.goal.x, pose.y - snap.goal.y);
            };
          const bool progress_ok = so.frontier_detour ?
            (std::hypot(
              partial.back().x - partial.front().x,
              partial.back().y - partial.front().y) >=
            std::max(p.goal_position_tolerance_m * 1.5, 0.6)) :
            (goal_distance(partial.back()) < goal_distance(partial.front()));
          if (!progress_ok) {return false;}
          auto partial_val = validatePath(snap, partial);
          if (partial_val.ok) {
            search_path = std::move(partial);
            raw_val = std::move(partial_val);
            smoothing_fallback = "truncated before unexplored area (partial path)";
            partial_truncated = true;
            return true;
          }
          return false;
        };
      if (!try_truncate(search_path, raw_val)) {
        const int smaller_window = smooth_hw / 2;
        std::vector<std::vector<Pose2D>> fallback_cands;
        if (smaller_window > 0) {fallback_cands.push_back(smooth_and_resample(smaller_window));}
        fallback_cands.push_back(sampled);
        fallback_cands.push_back(so.poses);
        for (const auto & cand : fallback_cands) {
          if (wall_budget && elapsed(t0) >= budget_s) {break;}
          auto cand_val = validatePath(snap, cand);
          if (try_truncate(cand, cand_val)) {break;}
        }
      }
    }
    if (!raw_val.ok) {
      res.planning_time_s = elapsed(t0);
      const std::string head = "search path failed validation: " + raw_val.detail;
      return fail(
        res, raw_val.failure,
        fallback_reject.empty() ? head : head + " [fallbacks rejected: " + fallback_reject + "]");
    }

    // ================= 阶段 D：距离场 + 弹性带优化 =================
    std::vector<Pose2D> chosen = search_path;
    // **outcome 必须继承搜索层的真实结论**：兜底路径是 `kDirectLink`，不是
    // `kSearchPath`。把它一律写成搜索路径会让「这条路径末端是直连 goal」这条
    // 事实不可观测（ADR-0048 (j)：outcome 如实写）。
    PlanOutcome outcome = partial_truncated ? PlanOutcome::kBestApproach : so.outcome;
    double clearance = raw_val.clearance_min;
    std::vector<double> curvature = raw_val.curvature;
    TimeParamResult tp = raw_val.time_param;

    const double budget_left = wall_budget ? budget_s - elapsed(t0) : 0.0;
    const double optimization_left = p.optimization_time_budget_s - warm_start_s;
    const bool can_optimize = !wall_budget ||
      (budget_left > 1e-3 && (!smoothing_candidate || optimization_left > 1e-3));
    SplineOptimizer2D::Result opt_res;
    if (p.optimization_enabled && field.valid() && can_optimize)
    {
      SplineOptimizer2D opt;
      auto opt_params = p;
      if (wall_budget) {
        opt_params.optimization_time_budget_s = std::min(optimization_left, budget_left);
      }
      opt_res = opt.optimize(search_path, field, snap.grid, opt_params, collides);
      res.optimization_ran = true;
      res.optimization_time_s = opt_res.elapsed_s;
      res.optimization_iterations = opt_res.iterations;
      res.optimization_stopped_reason = opt_res.stopped_reason;
    }

    if (res.optimization_ran && opt_res.ok && opt_res.poses.size() >= 2) {
      // 优化后必须**重新密集采样**并再走一遍完整复核 —— 优化不是安全证明（ADR-0048）。
      std::vector<Pose2D> dense =
        resampleByArcLengthGuarded(opt_res.poses, p.resample_spacing_m, collides);
      dense = smoothPathMovingAverageGuarded(
        dense, p.smoothing_passes, smooth_hw, collides, p.resample_spacing_m);
      // 同阶段 C：平滑后重采样，恢复均匀点距（否则 dt 被小 ds 放大）。
      dense = resampleByArcLengthGuarded(dense, p.resample_spacing_m, collides);
      const ValidateResult opt_val = validatePath(snap, dense);
      if (opt_val.ok) {
        chosen = dense;
        if (outcome != PlanOutcome::kBestApproach) {
          outcome = PlanOutcome::kOptimizedPath;
        }
        clearance = opt_val.clearance_min;
        curvature = opt_val.curvature;
        tp = opt_val.time_param;
      } else {
        // 优化后不合格 → **回退**到本次搜索路径（已在上方验证过），
        // 但 outcome 如实写 kSearchPath，且 detail 记录原因。
        res.detail = "optimized path rejected: " + opt_val.detail;
        if (opt_val.detail.empty()) {res.detail = "optimized path rejected";}
        res.detail += "; fell back to search path";
      }
    } else if (res.optimization_ran) {
      // 优化没产出可用路径（超时 / 无改进 / 迭代上限 / 碰撞守卫）。
      // 「优化被放弃」是**可观测事实**，不藏起来（ADR-0048 (j)）。
      res.detail = "optimization not used (" +
        (res.optimization_stopped_reason.empty() ? std::string("unknown") :
        res.optimization_stopped_reason) + "); fell back to search path";
    } else if (p.optimization_enabled && field.valid()) {
      res.detail = "optimization skipped (wall-clock budget exhausted)";
    }
    if (!smoothing_fallback.empty()) {
      res.detail = res.detail.empty() ? smoothing_fallback : smoothing_fallback + "; " + res.detail;
    }

    // ================= 阶段 E 已完成（时间参数化在 validatePath 里） =================
    // **发布前的最后一道整理**（与复核入口同一口径）：
    // 删末尾重复点 + 每点航向 = 到下一个点的方向 + 末点 = 末段切线。
    //
    // 为什么必须在这里再做一次：`validatePath` 是在**副本**上做这些整理的，
    // 而真正发布的是 `chosen`。两处口径分叉过一次（复核通过但发布出去
    // 的路径末点航向与末段切线差 0.824 rad）。
    chosen = removeDuplicates(chosen);
    KinodynamicSearch::normalizeTerminalHeading(&chosen);

    // 静止起步时，若平滑/弹性带把首段弯弧拉直导致首点切线偏离车体当前航向超过 0.45 rad，
    // 提交期 alignPathToPose 会因航向差超 commit_pose_heading_tol_rad(0.6) 误报 lateral 拒发。
    // 差速车静止时在起点补一段经足迹碰检的原地对准前缀，既保平滑/曲率又保航向自洽。
    if (p.allow_in_place_rotation && std::fabs(snap.start_speed) <= 0.1 && chosen.size() >= 2) {
      const double ds0 = std::hypot(chosen[1].x - chosen[0].x, chosen[1].y - chosen[0].y);
      const double dyaw = normalizeAngle(chosen[0].yaw - snap.start.yaw);
      if (ds0 >= 1e-3 && std::fabs(dyaw) > 0.55) {
        const int steps = std::max(1, static_cast<int>(std::ceil(std::fabs(dyaw) / 0.25)));
        std::vector<Pose2D> prefix;
        prefix.reserve(static_cast<size_t>(steps));
        bool rot_clear = true;
        for (int k = 0; k < steps; ++k) {
          const double frac = static_cast<double>(k) / static_cast<double>(steps);
          Pose2D q{chosen[0].x, chosen[0].y, normalizeAngle(snap.start.yaw + frac * dyaw)};
          if (collides(q)) {rot_clear = false; break;}
          prefix.push_back(q);
        }
        if (rot_clear) {
          std::vector<Pose2D> aligned;
          aligned.reserve(prefix.size() + chosen.size());
          aligned.insert(aligned.end(), prefix.begin(), prefix.end());
          aligned.insert(aligned.end(), chosen.begin(), chosen.end());
          const ValidateResult aligned_val = validatePath(snap, aligned);
          if (aligned_val.ok) {
            chosen = removeDuplicates(aligned);
            KinodynamicSearch::normalizeTerminalHeading(&chosen);
            clearance = aligned_val.clearance_min;
            curvature = aligned_val.curvature;
            tp = aligned_val.time_param;
          }
        }
      }
    }

    res.success = true;
    res.failure = PlanFailure::kNone;
    res.outcome = outcome;
    res.frontier_detour = false;
    if (so.frontier_detour && outcome == PlanOutcome::kBestApproach && chosen.size() >= 2) {
      const double d0 = std::hypot(chosen.front().x - snap.goal.x, chosen.front().y - snap.goal.y);
      const double d1 = std::hypot(chosen.back().x - snap.goal.x, chosen.back().y - snap.goal.y);
      res.frontier_detour = (d1 >= d0 - 1e-6);
    }
    res.poses = chosen;
    res.curvature = curvature;
    res.speed_profile = tp.profile;
    res.clearance_min_m = clearance;
    res.max_curvature = tp.max_curvature;
    res.max_linear_accel = tp.max_linear_accel;
    res.max_linear_decel = tp.max_linear_decel;
    res.max_angular_accel = tp.max_angular_accel;
    res.max_angular_velocity = tp.max_angular_velocity;
    res.final_path_points = static_cast<int>(chosen.size());
    res.map_signature = blockedSignature(snap.grid);
    res.path_length_m = pathLength(chosen);
    res.planning_time_s = elapsed(t0);
    return res;
  }

public:
  // 发布前**完整复核**（footprint → 走廊 → 曲率 → 时间参数化）。
  // 公开是为了让「拼接路径」（旧前缀 + 新后缀）走与规划器完全相同的口径，
  // 而不是在节点里另写一套更松的检查。
  struct ValidateResult
  {
    bool ok{false};
    PlanFailure failure{PlanFailure::kValidationFailed};
    std::string detail;
    // 「制动视界内有未知」失败时的首个越界点下标（-1 = 不适用）。调用方据此
    // **截断到该点之前**发布部分路径，而不是整条作废（ADR-0048 未知目标一节）。
    int unknown_block_index{-1};
    double clearance_min{std::numeric_limits<double>::infinity()};
    std::vector<double> curvature;
    TimeParamResult time_param;
  };

  // 最终复核：① footprint → ② 走廊 → ③ 曲率 → ④ 时间参数化。
  //
  // **顺序是固定的**（用户裁定）：几何失败率远高于动力学失败率，先算动力学是浪费；
  // 且顺序固定让失败原因**单一可归因**。
  static ValidateResult validatePath(
    const PlannerSnapshot & snap, const std::vector<Pose2D> & poses_in)
  {
    ValidateResult v;
    // **发布前统一航向口径**：每点 yaw = 到下一个点的方向，末点 = 末段切线。
    // 这是 ADR-0048 的用户裁定（终端航向 = 末段切线）。放在复核入口而不是搜索出口，
    // 是为了让「搜索路径」与「优化路径」走**同一条**口径 —— 否则两者对末点航向的
    // 处理会分叉（优化路径继承 Dubins 的 to.yaw，与末段切线差 0.824 rad）。
    // 先删重复点（零长度段会让「末段切线」无定义），再归一化航向。
    std::vector<Pose2D> poses = removeDuplicates(poses_in);
    KinodynamicSearch::normalizeTerminalHeading(&poses);
    const PlannerParams & p = snap.params;
    const GridView & g = snap.grid;

    if (poses.size() < 2) {
      v.failure = PlanFailure::kValidationFailed;
      v.detail = "fewer than 2 poses";
      return v;
    }

    // ---- ⓪ 接缝连续性（**最先判**：它是几何构造缺陷，不是"参数太严"）----
    // 早先没有这一闸，接缝处的航向跳变被后处理（重采样/平滑）掩盖成曲率尖峰，
    // 表现为"动力学不可行"，归因完全错位。 s19 只有 2 个尖峰点，全在接缝。
    {
      const SeamReport seam = validateSeamContinuity(poses, p.seam_heading_tol_rad);
      if (!seam.ok) {
        v.failure = PlanFailure::kValidationFailed;
        v.detail = "seam discontinuity: " + seam.detail;
        return v;
      }
    }

    // ---- ① footprint 碰撞（阻挡档含 unknown / inscribed / lethal）----
    const double start_escape_m = startMarginUnknownEscapeDist(
      g, poses.front(), p.footprint_half_length, p.footprint_half_width, p.footprint_margin);
    double clr = std::numeric_limits<double>::infinity();
    if (sweepCollidesWithStartEscape(
        g, poses, p.footprint_half_length, p.footprint_half_width,
        p.footprint_margin, p.clearance_target_m * 2.0, start_escape_m, &clr))
    {
      v.failure = PlanFailure::kValidationFailed;
      v.detail = "footprint collision";
      return v;
    }
    if (start_escape_m > 0.0 && footprintCollides(
        g, poses.back(), p.footprint_half_length, p.footprint_half_width, p.footprint_margin))
    {
      v.failure = PlanFailure::kValidationFailed;
      v.detail = "footprint collision (did not exit start unknown margin)";
      return v;
    }
    v.clearance_min = clr;

    // ---- ② 走廊净空（两个口径，别混成一个数）----
    //
    // ① **纵向间隙**（阻挡档 = lethal）：`corridor_clearance_m` 是**质量偏好**，
    //    在 `corridor_max_scan_m` 上量，与搜索内同一口径。
    // ② **可停性**（阻挡档 = lethal + unknown）：在**制动视界**内不得有未知 ——
    //    未知等于「没证明能停住」，与安全层 `swept_unknown` 同向。视界取
    //    `v_cap·τ + v_cap²/(2a) + margin`（保守执行能力），**不是** 6 m：
    //    把 6 m 内的未知也挡掉会比安全层更严，探索前沿上会让规划永远失败。
    if (p.corridor_enabled) {
      for (size_t i = 0; i + 1 < poses.size(); ++i) {
        const double dx = poses[i + 1].x - poses[i].x;
        const double dy = poses[i + 1].y - poses[i].y;
        if (std::hypot(dx, dy) < 1e-6) {continue;}   // 原地旋转段没有「前方」
        const double c = corridorClearance(
          g, poses[i], p.footprint_half_length, p.footprint_half_width,
          p.footprint_margin, p.corridor_max_scan_m, 1.0);
        if (c >= 0.0 && c < p.corridor_clearance_m) {
          v.failure = PlanFailure::kValidationFailed;
          v.detail = "corridor clearance " + fmt(c) + " < " + fmt(p.corridor_clearance_m) +
            " at pose " + std::to_string(i);
          return v;
        }
        if (p.commit_unknown_scan_m > 0.0) {
          const double cu = corridorClearance(
            g, poses[i], p.footprint_half_length, p.footprint_half_width,
            p.footprint_margin, p.commit_unknown_scan_m, 1.0, true);
          if (cu >= 0.0) {
            v.failure = PlanFailure::kValidationFailed;
            v.unknown_block_index = static_cast<int>(i);
            v.detail = "unknown within braking horizon " + fmt(cu) + " m at pose " +
              std::to_string(i);
            return v;
          }
        }
      }
    }

    // ---- ③ 曲率 + ④ 时间参数化 ----
    v.curvature = computeCurvature(poses);
    v.time_param = parameterizeTime(poses, p, snap.start_speed);
    if (!v.time_param.feasible) {
      v.failure = PlanFailure::kDynamicsInfeasible;
      v.detail = v.time_param.reason;
      return v;
    }

    v.ok = true;
    v.failure = PlanFailure::kNone;
    return v;
  }

private:
  static double pathLength(const std::vector<Pose2D> & poses)
  {
    double len = 0.0;
    for (size_t i = 1; i < poses.size(); ++i) {
      len += std::hypot(poses[i].x - poses[i - 1].x, poses[i].y - poses[i - 1].y);
    }
    return len;
  }

  // wall_clock_ok: diagnostics and realtime-only deadline calculations.
  static double elapsed(const std::chrono::steady_clock::time_point & t0)
  {
    // wall_clock_ok: diagnostics and realtime-only deadline calculations.
    return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  }

  static PathResult fail(PathResult & res, PlanFailure f, const std::string & detail)
  {
    res.success = false;
    res.failure = f;
    res.outcome = PlanOutcome::kFailure;
    if (!detail.empty()) {res.detail = detail;}
    return res;
  }
};

// 内置规划器幂等注册（ADR-0048）。
inline void registerBuiltinPlanners()
{
  PlannerRegistry::instance().registerFactory(
    kDefaultPlannerId,
    []() -> IPlanner::Ptr {return IPlanner::Ptr(new HybridAstarSe2Planner());},
    false);
}

inline IPlanner::Ptr createPlanner(const std::string & id)
{
  registerBuiltinPlanners();
  const std::string resolved = id.empty() ? std::string(kDefaultPlannerId) : id;
  return PlannerRegistry::instance().create(resolved);
}

inline IPlanner::Ptr createPlanner()
{
  return createPlanner(kDefaultPlannerId);
}

inline std::vector<std::string> registeredPlanners()
{
  registerBuiltinPlanners();
  return PlannerRegistry::instance().list();
}

}  // namespace planner
}  // namespace agc_ground

#endif  // AGC_GROUND__PLANNER_ENGINE_HPP_
