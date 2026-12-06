// path_time_parameterizer —— 弧长时间参数化与动力学复核（纯逻辑）。
// 时间参数化只做诊断、不进消息 ABI；见 ADR-0048。

#ifndef AGC_GROUND__PATH_TIME_PARAMETERIZER_HPP_
#define AGC_GROUND__PATH_TIME_PARAMETERIZER_HPP_

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

#include "agc_ground/planner_types.hpp"
#include "agc_ground/spline_optimizer_2d.hpp"

namespace agc_ground
{
namespace planner
{

// 匀加速运动学：由「弧长 s、起速 v0、终速 v」反解加速度。
//
// **这是本模块唯一需要单独验证的数学式**：`v² = v0² + 2·a·s` ⇒ `a = (v²−v0²)/(2s)`。
// 抽成独立函数是为了能被单测**直接调用** —— 藏在传播循环里的话，
// 任何"用 a_acc 自限的传播"都会把它掩盖（见 `parameterizeTime` 的注释）。
inline double uniformAccel(double v0, double v, double s)
{
  if (s <= 1e-12) {return 0.0;}
  return (v * v - v0 * v0) / (2.0 * s);
}

// 时间参数化结果。
struct TimeParamResult
{
  bool feasible{false};
  std::string reason;
  std::vector<SpeedProfilePoint> profile;
  double max_curvature{0.0};
  double max_linear_velocity{0.0};
  double max_angular_velocity{0.0};
  double max_linear_accel{0.0};   // 加速（正）
  double max_linear_decel{0.0};   // 制动（负的绝对值）
  double max_angular_accel{0.0};
  double total_time_s{0.0};
};

// 原地旋转段的判定阈值（米 / 弧度）。
// 位移 < 1e-3 m 视为「位置不变」；转角 < 1e-3 rad 视为数值噪声（不值得停车）。
constexpr double kRotationDsEps = 1e-3;
constexpr double kRotationDthetaEps = 1e-3;

// 段是否是**原地旋转**：位置不变但航向变化。
inline bool isRotationSegment(
  double ds, double dtheta, double ds_eps = kRotationDsEps,
  double dtheta_eps = kRotationDthetaEps)
{
  return ds < ds_eps && std::fabs(dtheta) >= dtheta_eps;
}

// 原地旋转 `angle` 所需的最短时间（梯形 / 三角角速度剖面）。
//
// 约束是 `|ω| <= w_cap` 与 `|dω/dt| <= w_acc_max`。加速到 `ω_c = min(w_cap, √(a·θ))`：
// 转角够大 ⇒ 梯形（`θ/ω_c + ω_c/a`），不够 ⇒ 三角（`2√(θ/a)`）。
// 时间按构造取自同一组上限，因此**旋转本身不会**造出超限的角加速度。
inline double rotationTime(double angle, const PlannerParams & p)
{
  const double ang = std::fabs(angle);
  const double a = std::max(p.w_acc_max, 1e-9);
  const double w = std::max(p.w_cap, 1e-9);
  if (ang >= w * w / a) {return ang / w + w / a;}
  return 2.0 * std::sqrt(ang / a);
}

// 旋转剖面里实际达到的角速度峰值（诊断用）。
inline double rotationPeakOmega(double angle, const PlannerParams & p)
{
  const double ang = std::fabs(angle);
  const double a = std::max(p.w_acc_max, 1e-9);
  return std::min(std::max(p.w_cap, 1e-9), std::sqrt(ang * a));
}

// 给定相邻点速度 v_other、两侧曲率 k_other/k_self 与弧长 ds，求不违背离散角加速度约束
//   |k_self * v - k_other * v_other| * (v + v_other) <= 2 * ds * w_acc_max
// 的最大可行速度 v <= v_upper。用于将 `a * kappa` 项精确纳入前向/后向速度传播。
inline double clampSpeedForAngularAccel(
  double v_other, double k_other, double k_self, double ds, double w_acc_max, double v_upper)
{
  if (!(v_upper > 0.0) || !(ds > 1e-9) || !(w_acc_max > 0.0)) {return std::max(0.0, v_upper);}
  // 留 0.1% 数值余量，避免浮点舍入在复核门处越界。
  const double W = 2.0 * ds * w_acc_max * 0.999;
  const double lhs = std::fabs(k_self * v_upper - k_other * v_other) * (v_upper + v_other);
  if (lhs <= W) {return v_upper;}

  const double abs_ks = std::fabs(k_self);
  if (abs_ks < 1e-12) {
    const double abs_ko_vo = std::fabs(k_other) * v_other;
    if (abs_ko_vo < 1e-12) {return v_upper;}
    return std::clamp(W / abs_ko_vo - v_other, 0.0, v_upper);
  }

  // 归一化使 a = |k_self| > 0；b 与 k_self 同号翻转。
  const double sign = (k_self >= 0.0) ? 1.0 : -1.0;
  const double a = abs_ks;
  const double b = sign * k_other * v_other;
  const double c0 = std::max(0.0, v_other);

  // 右支（a*v - b >= 0）：(a*v - b)*(v + c0) = W 总有实根且严格递增。
  if (a * v_upper - b >= 0.0) {
    const double disc = (a * c0 + b) * (a * c0 + b) + 4.0 * a * W;
    const double root = ((b - a * c0) + std::sqrt(std::max(0.0, disc))) / (2.0 * a);
    return std::clamp(root, 0.0, v_upper);
  }

  // 左支（b - a*v > 0）：若 v=0 满足约束则取左支较小根，否则留给反向传播收敛 v_other。
  if (b * c0 <= W) {
    const double disc = (a * c0 + b) * (a * c0 + b) - 4.0 * a * W;
    if (disc >= 0.0) {
      const double root = ((b - a * c0) - std::sqrt(disc)) / (2.0 * a);
      return std::clamp(root, 0.0, v_upper);
    }
  }
  return v_upper;
}

// 对一条位姿序列做弧长采样 + 速度传播 + 动力学复核。
//
// ## 原地旋转段不是「零弧长可以忽略」
//
// 纯旋转段的 `ds ≈ 0`，弧长参数化对它没有定义（`dt = 2ds/(v+v0) = 0`）。
// 朴素处理会把它算成「曲率 0、速度上限 v_cap」，于是**旋转被当成不存在的运动**：
// 剖面里 `v=0`、`ω=κv=0`，看不出任何角速度需求。
//
// 本函数的判据是物理的：位置不变 ⇒ 平移速度**必须为 0**（差速车不能原地平移），
// 旋转时间由 `rotationTime()` 按 `w_cap` / `w_acc_max` 给出并计入总时长，
// 旋转峰值角速度计入 `max_angular_velocity`。把两端 `v_limit` 钉到 0 之后，
// 前向 / 后向传播会自然要求「转之前刹停、转之后再加速」—— 这是**加强**约束。
//
// `start_speed` 是**当前车速**（从 odom 来）。它不是一个可选的装饰：
// 起点速度若被当成「该点上限」，剖面就会凭空假设车已经全速在跑 ——
// 于是加速上限 `a_acc_max` 在整条路径上**永远不生效**（直线路径恒速 1.5，
// 每段加速度 0，把 `a_acc_max` 设成 0.3 也照样判可行）。
// 默认 0 表示「从静止起步」，这是保守方向。
inline TimeParamResult parameterizeTime(
  const std::vector<Pose2D> & poses, const PlannerParams & p, double start_speed = 0.0)
{
  TimeParamResult res;
  // **两点路径也必须能参数化**：早先 `size() < 3` 直接失败 —— 两点直线是合法路径
  // （短直连 / 兜底末段都可能只有两点），却被误报成 `DYNAMICS_INFEASIBLE`。
  // 曲率与速度传播对 `n = 2` 都有定义，只有 `n < 2`（不成其为路径）才该失败。
  if (poses.size() < 2) {
    res.reason = "path too short for time parameterization";
    return res;
  }

  // ---- ① 曲率（与最终复核共用同一个函数，避免两套口径）----
  const std::vector<double> kappa = computeCurvature(poses);

  // ---- ② 弧长、逐段转角与**原地旋转段标记** ----
  const size_t n = poses.size();
  std::vector<double> ds(n, 0.0);   // ds[i] = 从 i-1 到 i 的弧长
  std::vector<double> dth(n, 0.0);  // dth[i] = 该段的航向变化
  std::vector<char> rot(n, 0);      // rot[i] = 该段是原地旋转
  for (size_t i = 1; i < n; ++i) {
    ds[i] = std::hypot(poses[i].x - poses[i - 1].x, poses[i].y - poses[i - 1].y);
    dth[i] = normalizeAngle(poses[i].yaw - poses[i - 1].yaw);
    rot[i] = isRotationSegment(ds[i], dth[i]) ? 1 : 0;
  }

  const double eps = 1e-6;
  std::vector<double> v_limit(n, p.v_cap);
  double max_k = 0.0;
  for (size_t i = 0; i < n; ++i) {
    const double ak = std::fabs(kappa[i]);
    max_k = std::max(max_k, ak);
    // 曲率极大时（近尖角）限速趋零 —— 这不是「走不了」，是「必须慢到接近停」。
    const double kk = std::max(ak, eps);
    const double v_lat = std::sqrt(p.a_lat_max / kk);
    const double v_rot = p.w_cap / kk;
    v_limit[i] = std::min({p.v_cap, v_lat, v_rot});
    if (!std::isfinite(v_limit[i]) || v_limit[i] < 0.0) {v_limit[i] = 0.0;}
  }
  // **旋转段两端速度必须是 0**：位置不变 ⇒ 没有平移。钉住之后，前后向传播
  // 会要求「转之前刹停」，刹不住就是真实的 `a_brake_max` 越限。
  for (size_t i = 1; i < n; ++i) {
    if (rot[i]) {
      v_limit[i - 1] = 0.0;
      v_limit[i] = 0.0;
    }
  }
  // 旋转段按**连续段**聚合：一次连续旋转只加速一次，而不是每 0.1 rad 都重新起步
  // （按段计会把 0.8 rad 的旋转算成 8 次 0.1 rad 的起停，时间虚高 3 倍）。
  // `rot_run_angle[i]` 只在**连续旋转的末段**上写值。
  std::vector<double> rot_run_angle(n, 0.0);
  {
    double acc = 0.0;
    for (size_t i = 1; i < n; ++i) {
      acc = rot[i] ? (acc + dth[i]) : 0.0;
      if (i + 1 == n || !rot[i + 1]) {rot_run_angle[i] = acc;}
    }
  }

  // ---- ④ 角加速度反解的速度上限（**弯前提前减速**的来源）----
  //
  // `domega/dt = a*kappa + v^2 * dkappa/ds`。只保留曲率变化项（保守，忽略 a 项），
  // 得 `v <= sqrt(w_acc_max / |dkappa/ds|)`。
  // `dkappa/ds` 用相邻点差分；退化段（ds≈0，如原地旋转）跳过 —— 那里 v=0。
  for (size_t i = 1; i < n; ++i) {
    if (ds[i] < 1e-9) {continue;}
    const double dkds = std::fabs(kappa[i] - kappa[i - 1]) / ds[i];
    if (dkds < 1e-9) {continue;}
    const double v_wa = std::sqrt(p.w_acc_max / dkds);
    if (std::isfinite(v_wa)) {
      v_limit[i] = std::min(v_limit[i], v_wa);
      v_limit[i - 1] = std::min(v_limit[i - 1], v_wa);
    }
  }

  // ---- ③/④ 前向（加速）与后向（制动）传播，耦合离散角加速度约束 ----
  // 含 `a * kappa` 项的精确离散约束 |k[i]*v[i] - k[i-1]*v[i-1]|*(v[i]+v[i-1]) <= 2*ds*w_acc_max，
  // 避免前向加速入弯时仅因忽略 `a * kappa` 而对几何合法路径误报 `angular accel > w_acc_max`。
  std::vector<double> v_bwd = v_limit;
  // 起点速度 = **当前车速**，不是该点上限。这是加速约束生效的前提。
  v_bwd[0] = std::min(v_limit[0], std::max(0.0, start_speed));
  for (int pass = 0; pass < 3; ++pass) {
    bool changed = false;
    for (size_t i = 0; i + 1 < n; ++i) {
      const double reachable = std::sqrt(v_bwd[i] * v_bwd[i] + 2.0 * p.a_acc_max * ds[i + 1]);
      double next_v = std::min(v_bwd[i + 1], reachable);
      if (ds[i + 1] > 1e-9) {
        next_v = clampSpeedForAngularAccel(
          v_bwd[i], kappa[i], kappa[i + 1], ds[i + 1], p.w_acc_max, next_v);
      }
      if (next_v < v_bwd[i + 1] - 1e-12) {
        v_bwd[i + 1] = next_v;
        changed = true;
      }
    }
    for (size_t i = n - 1; i > 0; --i) {
      const double reachable = std::sqrt(v_bwd[i] * v_bwd[i] + 2.0 * p.a_brake_max * ds[i]);
      double prev_v = std::min(v_bwd[i - 1], reachable);
      if (ds[i] > 1e-9) {
        prev_v = clampSpeedForAngularAccel(
          v_bwd[i], kappa[i], kappa[i - 1], ds[i], p.w_acc_max, prev_v);
      }
      if (prev_v < v_bwd[i - 1] - 1e-12) {
        v_bwd[i - 1] = prev_v;
        changed = true;
      }
    }
    if (!changed) {break;}
  }

  // ---- ⑤ 复核 ----
  double max_v = 0.0, max_w = 0.0, max_wa = 0.0, total_t = 0.0;
  // 加速与制动**分开累计**：两者的上限不同（`a_acc_max` vs `a_brake_max`），
  // 合并成一个 `max_a` 会让"下坡式"的错误配置无法被发现。
  double max_accel = 0.0, max_decel = 0.0;
  for (size_t i = 0; i < n; ++i) {
    const double v = v_bwd[i];
    const double w = kappa[i] * v;
    max_v = std::max(max_v, std::fabs(v));
    max_w = std::max(max_w, std::fabs(w));

    SpeedProfilePoint sp;
    sp.s = (i == 0) ? 0.0 : 0.0;   // 下面填累计
    sp.v = v;
    sp.kappa = kappa[i];
    res.profile.push_back(sp);

    // **原地旋转**：位置不变、航向变化 —— 时间与角速度来自旋转剖面，不来自弧长。
    // 梯形 / 三角剖面按构造用满 `w_acc_max`，如实记入角加速度峰值。
    if (i > 0 && std::fabs(rot_run_angle[i]) >= kRotationDthetaEps) {
      const double ang = std::fabs(rot_run_angle[i]);
      total_t += rotationTime(ang, p);
      max_w = std::max(max_w, rotationPeakOmega(ang, p));
      max_wa = std::max(max_wa, p.w_acc_max);
    }

    if (i > 0 && ds[i] > 1e-9) {
      // **匀加速运动学**：v² = v0² + 2·a·s  ⇒  a = (v² − v0²) / (2·s)。
      //
      // 早先写成 `(v − v0)² / (2s)`，那是把「速度差」当成了「速度平方差」——
      // 量纲对但数值系统性错误：v0=1.4、v=1.5、ds=0.25 时真实 0.58，代码算出 0.02
      // （**低估 29 倍**）；v0=0 起步时算出 0，完全看不见加速需求。
      // 后果是加速上限 `a_acc_max` 事实上从未生效。
      //
      // 保留符号：加速为正、减速为负，分别与 `a_acc_max` / `a_brake_max` 比较。
      const double a_signed = uniformAccel(v_bwd[i - 1], v, ds[i]);
      if (a_signed > 0.0) {
        max_accel = std::max(max_accel, a_signed);
      } else {
        max_decel = std::max(max_decel, -a_signed);
      }
      const double dt = (v + v_bwd[i - 1] > 1e-6) ?
        (2.0 * ds[i] / (v + v_bwd[i - 1])) : 0.0;
      total_t += dt;
      if (dt > 1e-9) {
        const double dw = std::fabs(w - kappa[i - 1] * v_bwd[i - 1]);
        max_wa = std::max(max_wa, dw / dt);
      }
    }
  }
  // 累计弧长
  double cum = 0.0;
  for (size_t i = 0; i < n; ++i) {
    if (i > 0) {cum += ds[i];}
    res.profile[i].s = cum;
  }

  res.max_curvature = max_k;
  res.max_linear_velocity = max_v;
  res.max_angular_velocity = max_w;
  res.max_linear_accel = max_accel;
  res.max_linear_decel = max_decel;
  res.max_angular_accel = max_wa;
  res.total_time_s = total_t;

  // 判据顺序：曲率 → 线速度 → 角速度 → 线加速度 → 角加速度。
  // **单一失败原因**（不返回列表）：诊断要能直接归因。
  const double tol = 1e-3;
  // **曲率的离散化容差**：`κ = Δθ/Δs` 是在重采样后的折线上估计的，
  // 而重采样会跨过基元边界（一点在 k=+1 弧上、下一点在 k=-0.5 弧上），
  // 于是估计值可能略超真实曲率。（`sparse_map`）：基元真实曲率 1.0 /m，
  // 离散估计 1.029 /m —— 超 2.9%，是**离散化残差**，不是真实转向超限。
  //
  // 容差取 `resample_spacing / (1/kappa_max)` 的 25%（= 一个重采样步内的理论
  // 转角误差量级），再下限 5%：`κ <= kappa_max * (1 + max(0.05, 0.25*ds*κ_max))`。
  // 这个容差只吸收**采样离散**，不吸收真实超限 —— 真实的急转（如 2.0 /m）仍会被抓。
  // 容差由 `PlannerParams::curvature_tolerance_frac` 显式给出（原隐式公式
  // `max(0.05, 0.25·ds·κ_max)` 退役为标定依据，见 ADR-0048 的曲率容差一节）。
  const double kappa_limit = p.kappa_max * (1.0 + p.curvature_tolerance_frac);
  if (max_k > kappa_limit + tol) {
    res.reason = "curvature " + fmt(max_k) + " > kappa_max " + fmt(p.kappa_max) +
      " (tolerance " + fmt(kappa_limit) + ")";
    return res;
  }
  if (max_v > p.v_cap + tol) {
    res.reason = "linear velocity " + fmt(max_v) + " > v_cap " + fmt(p.v_cap);
    return res;
  }
  if (max_w > p.w_cap + tol) {
    res.reason = "angular velocity " + fmt(max_w) + " > w_cap " + fmt(p.w_cap);
    return res;
  }
  if (max_accel > p.a_acc_max + tol) {
    res.reason = "linear accel " + fmt(max_accel) + " > a_acc_max " + fmt(p.a_acc_max);
    return res;
  }
  if (max_decel > p.a_brake_max + tol) {
    res.reason = "linear decel " + fmt(max_decel) + " > a_brake_max " + fmt(p.a_brake_max);
    return res;
  }
  if (max_wa > p.w_acc_max + tol) {
    res.reason = "angular accel " + fmt(max_wa) + " > w_acc_max " + fmt(p.w_acc_max);
    return res;
  }
  // 速度剖面必须处处有限且非负。
  for (const SpeedProfilePoint & sp : res.profile) {
    if (!std::isfinite(sp.v) || sp.v < 0.0) {
      res.reason = "non-finite or negative speed in profile";
      return res;
    }
  }

  res.feasible = true;
  return res;
}

}  // namespace planner
}  // namespace agc_ground

#endif  // AGC_GROUND__PATH_TIME_PARAMETERIZER_HPP_
