// planner_types —— 地面 SE(2) 规划器的**纯数据模型**（不 include ROS 消息包）。
// 按ADR-0018：数据结构与判定逻辑必须能脱离 ROS 单测。本文件只定义。
// 见 ADR-0018、ADR-0048、ADR-0035。

#ifndef AGC_GROUND__PLANNER_TYPES_HPP_
#define AGC_GROUND__PLANNER_TYPES_HPP_

#include <cmath>
#include <cstdint>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

namespace agc_ground
{
namespace planner
{

// ---------------------------------------------------------------------------------
// 栅格分类（规划侧唯一口径，对齐 ADR-0035）
// ---------------------------------------------------------------------------------

enum class CellBand : int8_t
{
  kUnknown = 0,    // <0 或越界：从未被观测 / 证据不足 → **禁入**
  kFree = 1,       // 0：已知可通行
  kCost = 2,       // 1..98：有代价但可通行（贴车半径的膨胀带）
  kInscribed = 3,  // 99：车心进入即擦碰（膨胀内切带）
  kLethal = 4,     // >=100：格内几何占据
};

// 栅格值 → 分档。**越界值按未知处理**（不放行），与安全层 `classifyCellRisk` 的
// 安全方向一致；区别只在 `1–98`：安全层叫它 `kCost`，本文件叫它 `kCost`（同义）。
inline CellBand classifyPlanningCell(int value)
{
  if (value < 0) {return CellBand::kUnknown;}
  if (value == 0) {return CellBand::kFree;}
  if (value >= 100) {return CellBand::kLethal;}
  if (value >= 99) {return CellBand::kInscribed;}
  return CellBand::kCost;
}

// 车心（pose.x, pose.y）是否可以落在某一档上（ADR-0035）。
//
// `99`（`kInscribed`）的语义是「车心进入即擦碰」（已按 `robot_radius` 外扩 0.60 m）；
// `1–98`（`kCost`）是有代价但可通行。
inline bool footprintBlocks(CellBand b)
{
  return b == CellBand::kUnknown || b == CellBand::kInscribed || b == CellBand::kLethal;
}

// 外扩车体矩形探针（half_length + margin, half_width + margin）的阻挡档（对齐 ADR-0066）。
//
// **为什么矩形外廓只挡 `kUnknown` / `kLethal` 而不重复挡 `kInscribed`（99）**：
// `99` 环本身已经按车体半径从真实障碍（`100`）外扩了一圈；若再用外扩矩形去碰检 `99`，
// 会叠加产生 `0.60 m + 0.50 m + 0.29 m + 0.35 m ≈ 1.7 m` 的双重膨胀，导致车在 1.1–1.5 m
// 合法窄道中一停下重规划就永久 `start_collision` 死锁。车心仍受 `footprintBlocks`（含 `99`）
// 约束，矩形外廓则直接对真实障碍（`100`）与未知（`-1`）做精确防碰。
inline bool footprintEdgeBlocks(CellBand b)
{
  return b == CellBand::kUnknown || b == CellBand::kLethal;
}

// 走廊判据的阻挡档。
//
// **为什么走廊只看 `kLethal`**：走廊是「沿运动方向、车体宽度带内的纵向间隙」，
// 它要回答的是「前方有没有**真东西**」。`99` 是膨胀环——相邻障碍的 `99` 环在
// `dense_map`（间距 2.645 m、膨胀半径 1.0 m）上几乎相接，若把它算进走廊，
// 在 `dense_map` 上走廊阈值 ≥1.5 m 即**无解**（1.5/2.0 m 均 100 s 内找不到路径），
// 而只挡 `100` 时 2.0/2.6/3.0 m 全部可达。见 ADR-0048 的「走廊双阻挡集」一节。
inline bool corridorBlocks(CellBand b)
{
  return b == CellBand::kLethal;
}

// 代价带的归一化代价（0..1）。`kCost` 的 1..98 已经按距离指数衰减，
// 这里直接用它自己的数值归一，不引入第二套映射。
inline double cellCostWeight(int value)
{
  if (value <= 0) {return 0.0;}
  if (value >= 99) {return 1.0;}
  return static_cast<double>(value) / 98.0;
}

inline const char * toString(CellBand b)
{
  switch (b) {
    case CellBand::kUnknown: return "unknown";
    case CellBand::kFree: return "free";
    case CellBand::kCost: return "cost";
    case CellBand::kInscribed: return "inscribed";
    case CellBand::kLethal: return "lethal";
  }
  return "?";
}

// 数值格式化（诊断用；`safety_policy.hpp` 有同名的私有静态函数，
// 这里独立一份 —— 包内头文件之间不共享实现细节）。
inline std::string fmt(double v)
{
  if (!std::isfinite(v)) {return "null";}
  std::ostringstream os;
  os.precision(6);
  os << v;
  return os.str();
}

// ---------------------------------------------------------------------------------
// 几何与状态
// ---------------------------------------------------------------------------------

struct Pose2D
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
};

struct MotionState
{
  Pose2D pose;
  double linear_velocity{0.0};
  double angular_velocity{0.0};
};

// 差速车的离散控制输入。
struct Control
{
  double v{0.0};      // m/s（第一版 >= 0，不倒车）
  double omega{0.0};  // rad/s
};

// 一条运动基元：从 start_state 施加 control 持续 duration，按 sampled_poses 离散。
struct Primitive
{
  MotionState start_state;
  Control control;
  double duration{0.0};
  std::vector<Pose2D> sampled_poses;  // 含起点与终点
  double length{0.0};                 // 弧长（m）
  double cost{0.0};
  double clearance_min{std::numeric_limits<double>::infinity()};
};

// 搜索节点的离散键：**必须含航向**。
//
// **为什么不能只按 (x_cell, y_cell) 合并**：同一格内不同航向的可达性完全不同
// （差速车非完整约束）。只按位置合并会错误丢弃「同位置不同航向」的可行状态，
// 表现为搜索在某些狭窄通道里假失败。（`dense_map`）：仅位置键 vs 含航向键
// 的到达率不同，后者才稳定。
struct DiscreteKey
{
  int x_cell{0};
  int y_cell{0};
  int yaw_bin{0};

  bool operator==(const DiscreteKey & o) const
  {
    return x_cell == o.x_cell && y_cell == o.y_cell && yaw_bin == o.yaw_bin;
  }
};

struct DiscreteKeyHash
{
  size_t operator()(const DiscreteKey & k) const
  {
    // 三个整数混成一个 64 位再取高位：单纯异或会在网格对齐时大量碰撞。
    const uint64_t a = static_cast<uint64_t>(static_cast<uint32_t>(k.x_cell));
    const uint64_t b = static_cast<uint64_t>(static_cast<uint32_t>(k.y_cell));
    const uint64_t c = static_cast<uint64_t>(static_cast<uint32_t>(k.yaw_bin));
    uint64_t h = a * 0x9E3779B185EBCA87ULL;
    h ^= (b + 0x9E3779B97F4A7C15ULL + (h << 6) + (h >> 2));
    h ^= (c + 0x9E3779B97F4A7C15ULL + (h << 6) + (h >> 2));
    return static_cast<size_t>(h);
  }
};

struct SearchNode
{
  MotionState state;
  DiscreteKey key;
  double g{std::numeric_limits<double>::infinity()};
  double h{0.0};
  double f{std::numeric_limits<double>::infinity()};
  double travel_m{0.0};    // 从起点到本节点的累计平移弧长（m）
  int parent{-1};          // 父节点在 node 池里的下标（-1 = 起点）
  int primitive_id{-1};    // 到达本节点所用的基元（诊断/回溯）
  // 到达本节点的**基元内部采样点**（不含起点，含终点）。
  //
  // **为什么必须存**：回溯若只取节点的终点位姿，基元内部的采样点全部丢失。
  // 对平移基元影响不大（点距 0.15 m），但对**原地旋转**是灾难性的：
  // 一次 0.666 rad 的旋转在回溯后只剩 1 个点，航向跳变全部挤到接缝，
  // 表现为"接缝不连续 0.44 rad" —— 归因完全错位（ `yard` s19 pose 18）。
  //
  // 内存代价：每个节点多存 4–8 个 Pose2D（96–192 B）。相对节点本身很小，
  // 且只保留 `max_expanded_nodes` 个节点。
  std::vector<Pose2D> edge_poses;
};

// ---------------------------------------------------------------------------------
// 失败分类（**显式、单一、可归因**；不用裸枚举进日志）
// ---------------------------------------------------------------------------------

enum class PlanFailure
{
  kNone = 0,
  // 阶段 A：输入与地图
  kParamInvalid,   // 参数组合不自洽（如转弯半径 < 1/kappa_max）
  kNoMap,
  kMapInvalid,
  kMapStale,
  kFrameMismatch,
  kNoOdom,
  kNoGoal,
  kGoalInvalid,
  kNotAuthorized,
  kStartOutOfMap,
  kStartNotFree,
  kStartCollision,
  // 起步证据缺口：等配套自车遮挡快照等到上限仍不可用（ADR-0063 决策 6）。
  // 与 `kSearchTimeout` 分开：那是「算了但没算完」，这是「没东西可算」。
  kStartEvidenceMissing,
  kGoalOutOfMap,
  kGoalNotFree,
  kGoalCollision,
  // 阶段 B：搜索
  kSearchExhausted,
  kSearchTimeout,
  kNoAnalyticConnect,
  // 阶段 C/D：优化与复核
  kOptimizationFailed,
  kOptimizedPathCollision,
  // 阶段 E：动力学
  kDynamicsInfeasible,
  kValidationFailed,
};

inline const char * toString(PlanFailure f)
{
  switch (f) {
    case PlanFailure::kNone: return "none";
    case PlanFailure::kParamInvalid: return "param_invalid";
    case PlanFailure::kNoMap: return "no_map";
    case PlanFailure::kMapInvalid: return "map_invalid";
    case PlanFailure::kMapStale: return "map_stale";
    case PlanFailure::kFrameMismatch: return "frame_mismatch";
    case PlanFailure::kNoOdom: return "no_odom";
    case PlanFailure::kNoGoal: return "no_goal";
    case PlanFailure::kGoalInvalid: return "goal_invalid";
    case PlanFailure::kNotAuthorized: return "not_authorized";
    case PlanFailure::kStartOutOfMap: return "start_out_of_map";
    case PlanFailure::kStartNotFree: return "start_not_free";
    case PlanFailure::kStartCollision: return "start_collision";
    case PlanFailure::kStartEvidenceMissing: return "start_evidence_missing";
    case PlanFailure::kGoalOutOfMap: return "goal_out_of_map";
    case PlanFailure::kGoalNotFree: return "goal_not_free";
    case PlanFailure::kGoalCollision: return "goal_collision";
    case PlanFailure::kSearchExhausted: return "search_exhausted";
    case PlanFailure::kSearchTimeout: return "search_timeout";
    case PlanFailure::kNoAnalyticConnect: return "no_analytic_connect";
    case PlanFailure::kOptimizationFailed: return "optimization_failed";
    case PlanFailure::kOptimizedPathCollision: return "optimized_path_collision";
    case PlanFailure::kDynamicsInfeasible: return "dynamics_infeasible";
    case PlanFailure::kValidationFailed: return "validation_failed";
  }
  return "unknown";
}

// ---------------------------------------------------------------------------------
// 结果
// ---------------------------------------------------------------------------------

// 本次规划是怎么结束的（诊断用；**不是**路线分支开关）。
enum class PlanOutcome
{
  kFailure = 0,
  kSearchPath = 1,     // 搜索路径直接通过复核（优化被放弃或未改善）
  kOptimizedPath = 2,  // 优化后路径通过复核
  kDirectLink = 3,     // 兜底：已知区前沿 + 直连 goal
  kBestApproach = 4,   // **最大接近**：未到达 goal，但已推进到离它最近的可通行节点
};

inline const char * toString(PlanOutcome o)
{
  switch (o) {
    case PlanOutcome::kFailure: return "failure";
    case PlanOutcome::kSearchPath: return "search_path";
    case PlanOutcome::kOptimizedPath: return "optimized_path";
    case PlanOutcome::kDirectLink: return "direct_link";
    case PlanOutcome::kBestApproach: return "best_approach";
  }
  return "unknown";
}

// 时间参数化结果（第一版**只做诊断**，不进 `/agc/ground/path` 的消息 ABI）。
struct SpeedProfilePoint
{
  double s{0.0};      // 弧长
  double v{0.0};      // 该点允许速度
  double kappa{0.0};  // 曲率
};

struct PathResult
{
  bool success{false};
  PlanFailure failure{PlanFailure::kNone};
  PlanOutcome outcome{PlanOutcome::kFailure};
  PlanOutcome search_outcome{PlanOutcome::kFailure};
  PlanFailure strict_search_failure{PlanFailure::kNone};
  // 未知目标局部极小值脱困：路径末端暂时远离欧氏目标以绕过障碍、揭开未知前沿。
  bool frontier_detour{false};

  std::vector<Pose2D> poses;             // world 系，起点→终点，末端 == goal
  std::vector<double> curvature;         // 与 poses 等长（端点用单侧差分）
  std::vector<SpeedProfilePoint> speed_profile;

  double planning_time_s{0.0};
  int expanded_nodes{0};
  // 优化阶段的可观测事实（「优化为什么没被采用」必须能归因；ADR-0048 (j)）。
  bool optimization_ran{false};
  double optimization_time_s{0.0};
  int optimization_iterations{0};
  std::string optimization_stopped_reason;
  double clearance_min_m{-1.0};   // <0 = 无阻挡格
  double max_curvature{0.0};
  // 动力学峰值（时间参数化的诊断量；回放报告必须能记录它们）。
  double max_linear_accel{0.0};
  double max_linear_decel{0.0};
  double max_angular_accel{0.0};
  double max_angular_velocity{0.0};
  double path_length_m{0.0};

  int raw_path_points{0};    // 搜索原始路径点数
  int final_path_points{0};  // 最终发布点数

  std::string map_signature;   // 规划时刻的地图签名
  std::string replan_reason;   // 本次触发的理由（首规划 / 目标变 / 地图变 / 超时 / 周期）
  // 人读描述（**不进判据**）：失败细节，或「优化为什么没被采用 / 回退到搜索路径」。
  std::string detail;
};

// ---------------------------------------------------------------------------------
// 参数（全部为可标定量；公共车体/动力学/契约参数与算法私有参数分层）
// ---------------------------------------------------------------------------------

struct CommonPlannerParams
{
  // ---- 车体（与 `ground.yaml` 的安全层 footprint 同源）----
  double footprint_half_length{0.5037};
  double footprint_half_width{0.28545};
  double footprint_margin{0.3536};

  // ---- 目标与走廊判据 ----
  double goal_position_tolerance_m{0.4};
  bool corridor_enabled{true};
  double corridor_clearance_m{2.0};
  double corridor_max_scan_m{6.0};
  double commit_unknown_scan_m{1.7};
  double seam_heading_tol_rad{0.25};

  // ---- 几何与动力学上限 ----
  double resample_spacing_m{0.25};
  double kappa_max{1.0};
  double curvature_tolerance_frac{0.0625};
  double v_cap{1.5};
  double w_cap{2.0};
  double a_lat_max{1.0};
  double a_acc_max{0.8};
  double a_brake_max{1.0};
  double w_acc_max{2.0};

  // ---- 地图签名 ----
  int signature_free_delta_cells{200};
};

enum class BudgetMode {kWallTime, kExpansions};

struct HybridAstarParams
{
  // ---- 运动基元 ----
  std::vector<double> v_set{0.3, 0.6, 1.0, 1.5};
  std::vector<double> curvature_fractions{-1.0, -0.5, 0.0, 0.5, 1.0};
  std::vector<double> omega_set{-2.0, -1.0, -0.5, 0.5, 1.0, 2.0};
  bool allow_in_place_rotation{true};
  double primitive_dt{0.333};
  double primitive_max_step_m{0.15};

  // ---- 搜索与代价 ----
  BudgetMode budget_mode{BudgetMode::kWallTime};
  int yaw_bins{16};
  double search_time_budget_s{3.0};
  int max_expanded_nodes{60000};
  double heuristic_weight{1.0};
  double w_time{1.0};
  double w_length{0.5};
  double w_turn{0.3};
  double w_clearance{0.4};
  double w_cost{0.6};
  double clearance_target_m{1.2};

  // ---- 解析连接 ----
  double analytic_min_turn_radius_m{1.0};
  double analytic_connect_min_budget_s{0.05};
  double analytic_connect_max_dist_m{4.0};

  // ---- 平滑与弹性带优化 ----
  bool optimization_enabled{true};
  int smoothing_passes{3};
  double smoothing_window_m{1.0};
  int optimization_max_iterations{200};
  double optimization_time_budget_s{0.5};
  double optimization_max_step_m{0.25};
  double lambda_smooth{1.0};
  double lambda_clearance{1.0};
  double lambda_curvature{0.5};
  double lambda_curvature_rate{2.0};
  double lambda_length{0.1};
  double lambda_heading{0.5};

  // ---- 兜底与前沿收束 ----
  bool direct_link_enabled{true};
  int frontier_min_expansions{200};
  bool best_approach_enabled{true};
  int unknown_goal_stall_expansions{200};
};

struct PlannerParams : CommonPlannerParams, HybridAstarParams
{
};

// 公共参数自洽性校验（对所有 IPlanner 生效）。
inline std::string validateCommonParams(const CommonPlannerParams & p)
{
  if (p.footprint_half_length <= 0.0 || p.footprint_half_width <= 0.0) {
    return "footprint half sizes must be positive";
  }
  if (p.footprint_margin < 0.0) {return "footprint_margin must be >= 0";}
  if (!(p.kappa_max > 0.0) || !std::isfinite(p.kappa_max)) {
    return "kappa_max must be positive and finite";
  }
  if (!(p.curvature_tolerance_frac > 0.0) || p.curvature_tolerance_frac > 0.5) {
    return "curvature_tolerance_frac must be in (0, 0.5]";
  }
  if (p.v_cap <= 0.0 || p.w_cap <= 0.0) {return "v_cap / w_cap must be positive";}
  if (p.corridor_clearance_m < 0.0) {return "corridor_clearance_m must be >= 0";}
  if (p.seam_heading_tol_rad <= 0.0 || p.seam_heading_tol_rad > M_PI) {
    return "seam_heading_tol_rad must be in (0, pi]";
  }
  return "";
}

// 完整参数自洽性校验（公共 + Hybrid A* 基元/解析连接）。
inline std::string validateParams(const PlannerParams & p)
{
  const std::string common_err = validateCommonParams(p);
  if (!common_err.empty()) {return common_err;}
  if (p.max_expanded_nodes <= 0) {return "max_expanded_nodes must be positive";}
  if (p.optimization_max_iterations < 0) {return "optimization_max_iterations must be >= 0";}
  const double min_radius = 1.0 / p.kappa_max;
  if (p.analytic_min_turn_radius_m < min_radius - 1e-9) {
    std::ostringstream os;
    os.precision(4);
    os << "analytic_min_turn_radius_m (" << p.analytic_min_turn_radius_m
       << ") < 1/kappa_max (" << min_radius
       << "); Dubins arcs would violate kappa_max";
    return os.str();
  }
  for (double v : p.v_set) {
    for (double frac : p.curvature_fractions) {
      const double w = frac * p.kappa_max * v;
      if (std::fabs(w) > p.w_cap + 1e-9) {
        std::ostringstream os;
        os.precision(3);
        os << "primitive (v=" << v << ", curvature_frac=" << frac
           << ") needs omega=" << w << " > w_cap=" << p.w_cap;
        return os.str();
      }
    }
  }
  for (double w : p.omega_set) {
    if (std::fabs(w) > p.w_cap + 1e-9) {
      std::ostringstream os;
      os.precision(3);
      os << "in-place rotation omega=" << w << " > w_cap=" << p.w_cap;
      return os.str();
    }
  }
  return "";
}

}  // namespace planner
}  // namespace agc_ground

#endif  // AGC_GROUND__PLANNER_TYPES_HPP_
