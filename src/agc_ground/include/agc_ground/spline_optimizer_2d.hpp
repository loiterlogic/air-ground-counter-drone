// spline_optimizer_2d —— 二维 B 样条 / 弹性带控制点优化（纯逻辑，不 include ROS）。
// 真实 footprint 检查」。所以本模块**不**承诺输出无碰撞路径；调用方必须重新复核。
// 见 ADR-0048。

#ifndef AGC_GROUND__SPLINE_OPTIMIZER_2D_HPP_
#define AGC_GROUND__SPLINE_OPTIMIZER_2D_HPP_

#include <algorithm>
#include <chrono>
#include <functional>
#include <cmath>
#include <limits>
#include <vector>

#include "agc_ground/distance_field_2d.hpp"
#include "agc_ground/motion_primitive.hpp"
#include "agc_ground/planner_types.hpp"

namespace agc_ground
{
namespace planner
{

// 按弧长重采样一条位姿序列。航向由相邻点切线决定（末点沿用最后一段）。
//
// ## 旋转段必须被保护（驱动的修正）
//
// 朴素实现只在**弧长**上等距取点。这对纯旋转段是灾难性的：
// 旋转基元的弧长 ≈ 0，所以重采样会**整个跨过它**，把一次 0.77 rad 的转向
// 挤成一个接缝跳变。（`yard` s19）：i=70→71→72 段长仅 0.115 m，
// 航向却每次跳 0.3849 rad —— 那正是一次被抽稀的旋转基元。
//
// 这正是「原地旋转不能被平滑器悄悄抹掉」的同一条纪律，重采样器犯的是同一个错。
//
// ## 做法
//
// 把序列切成「旋转段」（`ds < rot_eps`）与「平移段」：
// * 旋转段：**原样保留**全部点（它们表达航向变化，不能抽稀）；
// * 平移段：按弧长重采样；
// * 拼接处：保留旋转段的首末点，避免重复。
inline std::vector<Pose2D> resampleByArcLength(
  const std::vector<Pose2D> & in, double spacing_m)
{
  if (in.size() < 2) {return in;}
  const double step = std::max(spacing_m, 1e-3);
  // 判定「旋转点」的位移阈值：远小于格宽，只用来区分"位置不变"与"有位移"。
  constexpr double kRotEps = 1e-3;

  std::vector<Pose2D> out;
  out.reserve(in.size());

  // 分段：连续的有位移点构成一个平移段；位移≈0 的点是旋转点。
  size_t i = 0;
  while (i + 1 < in.size()) {
    const double ds = std::hypot(in[i + 1].x - in[i].x, in[i + 1].y - in[i].y);
    if (ds < kRotEps) {
      // 旋转点：**原样保留**（含航向），不参与弧长重采样。
      if (out.empty() || std::hypot(
          out.back().x - in[i].x, out.back().y - in[i].y) > 1e-9 ||
        std::fabs(out.back().yaw - in[i].yaw) > 1e-9)
      {
        out.push_back(in[i]);
      }
      ++i;
      continue;
    }
    // 平移段：从 i 开始收集连续有位移的点
    size_t j = i;
    std::vector<double> cum;
    cum.push_back(0.0);
    while (j + 1 < in.size()) {
      const double seg = std::hypot(in[j + 1].x - in[j].x, in[j + 1].y - in[j].y);
      if (seg < kRotEps) {break;}
      cum.push_back(cum.back() + seg);
      ++j;
    }
    const double total = cum.back();
    if (total > 1e-9) {
      const int n = std::max(1, static_cast<int>(std::ceil(total / step)));
      size_t seg_idx = 0;
      const size_t first = out.empty() ? i : i;   // 平移段总是从 in[i] 起
      for (int k = 0; k <= n; ++k) {
        const double s = total * static_cast<double>(k) / static_cast<double>(n);
        while (seg_idx + 2 < cum.size() && cum[seg_idx + 1] < s) {++seg_idx;}
        const double span = cum[seg_idx + 1] - cum[seg_idx];
        const double t = (span > 1e-12) ? (s - cum[seg_idx]) / span : 0.0;
        Pose2D q;
        q.x = in[first + seg_idx].x + t * (in[first + seg_idx + 1].x - in[first + seg_idx].x);
        q.y = in[first + seg_idx].y + t * (in[first + seg_idx + 1].y - in[first + seg_idx].y);
        // 与上一个输出点重合则跳过（避免重复点）
        if (!out.empty() && std::hypot(out.back().x - q.x, out.back().y - q.y) < 1e-9) {
          continue;
        }
        out.push_back(q);
      }
    } else {
      if (out.empty() || std::hypot(
          out.back().x - in[i].x, out.back().y - in[i].y) > 1e-9)
      {
        out.push_back(in[i]);
      }
    }
    i = j + 1;
  }
  // 末点
  if (out.empty() || std::hypot(
      out.back().x - in.back().x, out.back().y - in.back().y) > 1e-9 ||
    std::fabs(out.back().yaw - in.back().yaw) > 1e-9)
  {
    out.push_back(in.back());
  }

  // 航向 = 切线（**但旋转点保留原航向**，不覆盖）
  for (size_t k = 0; k + 1 < out.size(); ++k) {
    const double ds = std::hypot(out[k + 1].x - out[k].x, out[k + 1].y - out[k].y);
    if (ds < kRotEps) {continue;}   // 旋转点：航向是它的语义，不改成切线
    out[k].yaw = std::atan2(out[k + 1].y - out[k].y, out[k + 1].x - out[k].x);
  }
  if (out.size() >= 2) {
    const size_t last = out.size() - 1;
    const double ds = std::hypot(
      out[last].x - out[last - 1].x, out[last].y - out[last - 1].y);
    if (ds >= kRotEps) {
      out[last].yaw = std::atan2(
        out[last].y - out[last - 1].y, out[last].x - out[last - 1].x);
    }
  }
  return out;
}

// **带碰撞守卫的重采样**：重采样是在原折线上**插值取点**，弦切内角——
// 绕障拐角的内侧会被弦削掉。守卫口径与最终复核完全一致（同一 `collides`），
// 撞了就**加密一倍**重来（更短弦 ⇒ 更贴近原折线），仍不行则原样返回输入。
//
// 为什么必须存在这一步（驱动的修正）：`sparse_map` 车位 (-34,-6) → 目标 (-2.5,0)，
// 搜索路径 250 点、平滑带守卫通过，但平滑后的**再重采样**把拐角内侧切进障碍，
// 最终复核报 `footprint collision`，整条路径作废 —— 而原因不在搜索、不在平滑。
// 不引入新判据：只是不用一个会造出碰撞的采样替代已验证的折线。
inline std::vector<Pose2D> resampleByArcLengthGuarded(
  const std::vector<Pose2D> & in, double spacing_m,
  const std::function<bool(const Pose2D &)> & collides,
  int max_halvings = 3)
{
  if (in.size() < 3 || !collides) {return resampleByArcLength(in, spacing_m);}
  auto any_collides = [&collides](const std::vector<Pose2D> & v) {
      for (const Pose2D & q : v) {
        if (collides(q)) {return true;}
      }
      return false;
    };
  std::vector<Pose2D> out = resampleByArcLength(in, spacing_m);
  if (out.size() >= 2 && !any_collides(out)) {return out;}
  double s = std::max(spacing_m, 1e-3);
  for (int k = 0; k < max_halvings; ++k) {
    s *= 0.5;
    std::vector<Pose2D> finer = resampleByArcLength(in, s);
    if (finer.size() >= 2 && !any_collides(finer)) {return finer;}
  }
  return in;   // 全部不行：保留调用方已复核过的折线（不引入碰撞）
}

// 删除重复点（位置重合）。**必须做**：优化器把控制点拉到同一位置、
// 或重采样在端点上重复取点，都会产生零长度段；零长度段会让
// 「末点航向 = 末段切线」的归一化失效（段方向无定义，`atan2(0,0)=0`），
// 表现为末点航向 0.824 与段方向 0 不符。
inline std::vector<Pose2D> removeDuplicates(
  const std::vector<Pose2D> & in, double eps = 1e-6)
{
  std::vector<Pose2D> out;
  out.reserve(in.size());
  for (size_t i = 0; i < in.size(); ++i) {
    const Pose2D & p = in[i];
    if (!out.empty()) {
      const double d = std::hypot(p.x - out.back().x, p.y - out.back().y);
      if (d < eps) {
        // 位置相同。分两种情形，**不能一刀切**：
        //
        // * **末尾**的重复点 = 数值冗余（优化器把末控制点拉到同一位置、
        // 或重采样在端点重复取点）。必须删 —— 零长度段会让「末段切线」
        // 无定义（`atan2(0,0)=0`），让末点航向 0.824 与段方向 0 不符。
        // * **中间**的重复点 = 原地旋转。必须保留 —— 那是语义，不是冗余。
        const bool is_last = (i + 1 == in.size());
        if (is_last) {
          // 用末点的航向覆盖，位置保持（末点必须是 goal）。
          out.back().yaw = p.yaw;
          continue;
        }
        if (std::fabs(normalizeAngle(p.yaw - out.back().yaw)) < 1e-9) {continue;}
      }
    }
    out.push_back(p);
  }
  return out;
}

// 删除冗余共线点（夹角小于 `angle_tol` 视为共线）。
inline std::vector<Pose2D> removeCollinear(
  const std::vector<Pose2D> & in, double angle_tol)
{
  if (in.size() < 3) {return in;}
  std::vector<Pose2D> out;
  out.reserve(in.size());
  out.push_back(in.front());
  for (size_t i = 1; i + 1 < in.size(); ++i) {
    const double a1 = std::atan2(in[i].y - out.back().y, in[i].x - out.back().x);
    const double a2 = std::atan2(in[i + 1].y - in[i].y, in[i + 1].x - in[i].x);
    if (std::fabs(normalizeAngle(a2 - a1)) > angle_tol) {
      out.push_back(in[i]);
    }
  }
  out.push_back(in.back());
  return out;
}

// 旋转点标记：相邻段位移≈0 的点属于**原地旋转段**，平滑时**必须原样保留**。
//
// ADR-0048 (d2) 已裁定「旋转段不参与平滑」；早先的实现只是不做特殊处理，
// 于是移动平均把「同位置不同航向」的一串点平均成同一个位置的一个点 ——
// 一次 0.8 rad 的转向被抹掉，航向变化全挤到接缝，表现为「接缝不连续」。
inline std::vector<char> rotationPinnedMask(const std::vector<Pose2D> & in)
{
  std::vector<char> pinned(in.size(), 0);
  constexpr double kRotEps = 1e-3;
  for (size_t i = 1; i < in.size(); ++i) {
    const double ds = std::hypot(in[i].x - in[i - 1].x, in[i].y - in[i - 1].y);
    if (ds < kRotEps) {
      pinned[i - 1] = 1;
      pinned[i] = 1;
    }
  }
  return pinned;
}

// 保端点的移动平均平滑（弹性带的「松弛」）。
//
// ## 为什么必须有这一步（驱动的修正）
//
// Hybrid A* 回溯出来的路径是**分段圆弧的拼接**，曲率在基元边界处**跳变**。
// 时间参数化的角加速度复核（`w_acc = Δω/Δt`）会把它算成几十 rad/s² —— 一个
// 「直道接 R=1 m 圆弧」的路径算出 `w_acc = 16.9 rad/s²`，远超 `w_acc_max = 2.0`。
//
// 这不是判据太严，而是**路径本身不可执行**：真实差速车的转向不能瞬变。
// 若不做平滑，搜索路径永远过不了动力学复核，等于「优化失败就没有可用路径」——
// 与 ADR-0048「优化失败回退到搜索原始路径」直接矛盾。
//
// 所以平滑是**路径构造的一部分**，不是优化的可选项。
//
// ## 为什么用移动平均而不是高斯
//
// 移动平均的支撑是有限窗口、实现无参数歧义（窗口宽度即物理长度），且**保端点**
// 是显式的（首尾不参与平均）。高斯核的截断会引入额外的 σ 参数，没有物理依据。
//
// ## 为什么首尾必须不动
//
// 首点 = 当前车位（否则路径第一点与车不符，消费侧前视会跳）；
// 末点 = goal（否则 `goal_consistent_with_path` 判不一致 → 零速）。
//
// ## 旋转点钉住（ADR-0048 (d2)）
//
// 旋转段的点位置相同、航向不同；对其位置做平均会把整段旋转塌缩成一个点。
// 因此：① 钉住的点**不移动**；② 其它点求平均时**跳过**钉住的点（否则附近的
// 平移点会被拉向旋转位置，在旋转前后造出一个回头弯）。
inline std::vector<Pose2D> smoothPathMovingAverage(
  const std::vector<Pose2D> & in, int passes, int half_window)
{
  if (in.size() < 3 || passes <= 0) {return in;}
  // 说明见下方 `smoothPathMovingAverageGuarded`：本函数**不检查碰撞**，
  // 直接调用它会让平滑把路径推进障碍（ sparse_map：raw/resampled 都无碰撞，
  // smoothed 在 index 106 撞上）。生产路径必须用带守卫的版本。
  const int hw = std::max(1, half_window);
  // 说明：`half_window` 的单位是**点**。调用方按 `smoothing_window_m / resample_spacing_m`
  // 换算，使平滑尺度与点密度解耦（改重采样间距不会静默改变平滑强度）。
  const std::vector<char> pinned = rotationPinnedMask(in);
  std::vector<Pose2D> cur = in;
  std::vector<Pose2D> next = in;
  for (int pass = 0; pass < passes; ++pass) {
    for (size_t i = 0; i < cur.size(); ++i) {
      // 端点与旋转点固定：不参与平均，也不被平均移动。
      if (i == 0 || i + 1 == cur.size() || pinned[i]) {
        next[i] = cur[i];
        continue;
      }
      double sx = 0.0, sy = 0.0;
      int n = 0;
      const int lo = std::max(0, static_cast<int>(i) - hw);
      const int hi = std::min(static_cast<int>(cur.size()) - 1, static_cast<int>(i) + hw);
      for (int k = lo; k <= hi; ++k) {
        // 跳过钉住的旋转点：把同位置的多个点计入平均等于给它们加权。
        if (pinned[static_cast<size_t>(k)]) {continue;}
        sx += cur[static_cast<size_t>(k)].x;
        sy += cur[static_cast<size_t>(k)].y;
        ++n;
      }
      if (n == 0) {next[i] = cur[i]; continue;}
      next[i].x = sx / static_cast<double>(n);
      next[i].y = sy / static_cast<double>(n);
      next[i].yaw = cur[i].yaw;
    }
    cur.swap(next);
  }
  // 航向 = 平滑后位置的切线（旋转点保留原航向）
  for (size_t i = 0; i + 1 < cur.size(); ++i) {
    if (pinned[i] && pinned[i + 1]) {continue;}
    cur[i].yaw = std::atan2(cur[i + 1].y - cur[i].y, cur[i + 1].x - cur[i].x);
  }
  if (cur.size() >= 2 && !pinned.back()) {
    cur.back().yaw = cur[cur.size() - 2].yaw;
  }
  return cur;
}

// 带碰撞守卫的平滑：**从原始路径重跑 k 遍，取最后一个无碰撞的 k**。
//
// ## 为什么必须有守卫（驱动的修正）
//
// 移动平均会削掉转弯的内角。在窄通道里，被削掉的那一点正好是障碍 ——
// 路径从「绕过去」变成「抄近路穿过障碍」。
//
// （`sparse_map`，车位 `(-34,-6)` → 目标 `(-2.5,0)`）：
//
// ```text
// raw        280 点  first_collision=-1 （搜索路径本身无碰撞）
// resampled  148 点  first_collision=-1
// smoothed   148 点  first_collision=106  at (-10.565,-5.676)   ← 平滑引入的
// ```
//
// ## 为什么「从原始重跑 k 遍」而不是「逐遍累积」
//
// 两者**不等价**（移动平均不满足半群性质：`S(S(x)) != S²(x)` 在边界处不同）。
// （同一条路径）：
//
// ```text
// 从原始重跑:  k=0 maxκ=1.027 | k=1 1.301 | k=2 0.701(无碰撞) | k=3 0.523(碰撞)
// 逐遍累积:    k=1 maxκ=1.301(无碰撞) | k=2 0.701(碰撞)  ← 停在这里
// ```
//
// 累积版本在 k=2 就撞了，于是回退到 k=1 的 1.301（超 kappa_max）；
// 而**从原始重跑**的 k=2 是 0.701 且无碰撞 —— 那才是想要的。
//
// 所以：对 `k = 0..passes` 各算一遍，保留**最后一个无碰撞**的。
// 这既保证不引入碰撞，又尽量拿到最好的平滑度。
//
// `collides` 由调用方提供（规划器传 footprint 检查；单测可传 nullptr 表示不检查）。
// 前向声明：`computeCurvature` 定义在本文件后半部分，但守卫需要它评估曲率。
inline std::vector<double> computeCurvature(const std::vector<Pose2D> & poses);

inline std::vector<Pose2D> smoothPathMovingAverageGuarded(
  const std::vector<Pose2D> & in, int passes, int half_window,
  const std::function<bool(const Pose2D &)> & collides,
  double resample_spacing)
{
  if (in.size() < 3 || passes <= 0) {return in;}
  if (!collides) {return smoothPathMovingAverage(in, passes, half_window);}

  auto worst_kappa = [&](const std::vector<Pose2D> & path) {
      const std::vector<Pose2D> rs = resampleByArcLength(path, resample_spacing);
      const std::vector<double> k = computeCurvature(rs);
      double m = 0.0;
      for (double v : k) {m = std::max(m, std::fabs(v));}
      return m;
    };

  // `best` 是**已知可行**的路径；调用方保证传入的 `in` 通过碰撞检查。
  std::vector<Pose2D> best = in;
  double best_kappa = worst_kappa(in);
  for (int k = 1; k <= passes; ++k) {
    // **从原始 `in` 重跑 k 遍**（移动平均不满足半群性质，逐遍累积不等价）。
    const std::vector<Pose2D> candidate = smoothPathMovingAverage(in, k, half_window);
    bool bad = false;
    for (const Pose2D & q : candidate) {
      if (collides(q)) {bad = true; break;}
    }
    if (bad) {continue;}          // 这一档撞了：跳过
    const double mk = worst_kappa(candidate);
    if (mk < best_kappa) {         // 只接受**曲率更优**的
      best = candidate;
      best_kappa = mk;
    }
  }
  return best;
}

// 曲率：**相邻两段的方向变化 / 弧长**（`κ = Δθ / Δs`）。
//
// ## 为什么不用三点圆拟合（驱动的修正）
//
// 三点圆拟合在**基元接缝**处会放大：当曲率从 `+1.0` 跳到 `-1.0` 时，
// 拟合跨过接缝看到的是两段转角之和，报出 2 倍甚至 3 倍的值。
//
// （`sparse_map`，车位 `(-34,-6)` → 目标 `(-2.5,0)`）：
//
// ```text
// 单条基元的曲率（按构造）  : 最大 1.0 /m     ← 合规
// 路径的三点拟合曲率        : 2.928 /m       ← 报"超限"
// ```
//
// 而那个跳变**物理上并不超限**：相邻 0.1 m 内从 `+1.0` 到 `-1.0` 需要
// `dω = 0.6 rad/s`，在 `dt = 0.333 s` 内是 `1.8 rad/s²` —— 在 `w_acc_max = 2.0` 之内。
// 也就是说三点拟合报的「超限」是**度量假象**，真正的物理约束（角加速度）是满足的。
//
// ## 为什么 `Δθ/Δs` 才是对的
//
// 差速车的转向率是 `ω = κ·v`。`κ = Δθ/Δs` 直接就是「每走一米转多少弧度」，
// 与 `ω` 一一对应，没有放大。它也是时间参数化真正需要的量。
//
// **三点圆拟合仍保留**（`computeCurvatureSmooth`），但只用于**优化器的平滑代价**，
// 不进硬判据 —— 那里它衡量的是"弯得顺不顺"，放大反而是有用的信号。
inline std::vector<double> computeCurvature(const std::vector<Pose2D> & poses)
{
  std::vector<double> k(poses.size(), 0.0);
  if (poses.size() < 2) {return k;}
  // κ_i = Δθ_i / Δs_i，其中 Δθ 是「进入 i 的方向」到「离开 i 的方向」之差。
  // 端点用单侧。
  for (size_t i = 0; i < poses.size(); ++i) {
    // 前一段方向（i-1 → i）与后一段方向（i → i+1）
    double th_in = 0.0, th_out = 0.0;
    bool have_in = false, have_out = false;
    double ds_in = 0.0, ds_out = 0.0;
    if (i > 0) {
      ds_in = std::hypot(poses[i].x - poses[i - 1].x, poses[i].y - poses[i - 1].y);
      if (ds_in > 1e-6) {
        th_in = std::atan2(poses[i].y - poses[i - 1].y, poses[i].x - poses[i - 1].x);
        have_in = true;
      }
    }
    if (i + 1 < poses.size()) {
      ds_out = std::hypot(poses[i + 1].x - poses[i].x, poses[i + 1].y - poses[i].y);
      if (ds_out > 1e-6) {
        th_out = std::atan2(poses[i + 1].y - poses[i].y, poses[i + 1].x - poses[i].x);
        have_out = true;
      }
    }
    if (have_in && have_out) {
      const double dth = normalizeAngle(th_out - th_in);
      // 曲率定义在**半段**上：Δθ 跨 ds_in/2 + ds_out/2
      const double ds = 0.5 * (ds_in + ds_out);
      k[i] = (ds > 1e-9) ? (dth / ds) : 0.0;
    } else if (have_out) {
      // 首点：单侧 —— 用「进入方向 = 路径起点航向」与「离开方向」之差
      const double dth = normalizeAngle(th_out - poses[i].yaw);
      k[i] = (ds_out > 1e-9) ? (dth / ds_out) : 0.0;
    } else if (have_in) {
      // **末点**：没有「离开方向」，只能用「进入方向」与「点自己的航向」之差。
      // 但末点航向是由末段切线归一化来的（等于 th_in），于是 dth ≡ 0 —— 那没信息。
      // 正确做法：末点**沿用倒数第二点的曲率**（曲线在端点外是外推，不该凭空造一个
      // 尖峰）。不这样做时末点报 -1.304，而它前一点只有 -0.4 量级 ——
      // 那是 `ds_next = 0` 造成的差分假象，不是真实转向。
      k[i] = (i > 0) ? k[i - 1] : 0.0;
    }
  }
  return k;
}

// 三点圆拟合曲率（**仅供优化器的平滑代价**，不进硬判据）。
inline std::vector<double> computeCurvatureSmooth(const std::vector<Pose2D> & poses)
{
  std::vector<double> k(poses.size(), 0.0);
  if (poses.size() < 3) {return k;}
  for (size_t i = 1; i + 1 < poses.size(); ++i) {
    const double x0 = poses[i - 1].x, y0 = poses[i - 1].y;
    const double x1 = poses[i].x, y1 = poses[i].y;
    const double x2 = poses[i + 1].x, y2 = poses[i + 1].y;
    const double a = std::hypot(x1 - x0, y1 - y0);
    const double b = std::hypot(x2 - x1, y2 - y1);
    const double c = std::hypot(x2 - x0, y2 - y0);
    const double denom = a * b * c;
    if (denom < 1e-12) {k[i] = 0.0; continue;}
    // 有向面积的两倍
    const double cross = (x1 - x0) * (y2 - y0) - (y1 - y0) * (x2 - x0);
    k[i] = 2.0 * cross / denom;
  }
  // 端点单侧
  k.front() = k[1];
  k.back() = k[k.size() - 2];
  return k;
}

// 优化器：把一条折线当作**弹性带**，只移动内部点。
//
// **为什么是弹性带而不是真 B 样条**：ADR-0048 允许「二维三次 B 样条**或等价弹性带**」。
// 弹性带的控制点直接就是路径点，梯度可解析、无需解节点向量、无需处理重节点，
// 且「固定首尾」天然成立。真 B 样条的优势（C² 连续）在这里由「曲率代价项 + 重采样」
// 补足 —— 最终交给时间参数化的是密集采样后的折线，其曲率已被显式约束。
//
// ## 三条硬纪律（ADR-0048）
//
// 1. **碰撞不是代价项的一部分**：距离场只给代价（贴障 ~ 短fall），不构成硬约束。
//    因此每轮候选位移都要过**footprint 碰撞守卫**（`collides`），撞了就拒绝该步；
//    优化过程**从不**把碰撞构型当作接受的中间状态。
// 2. **每轮候选位移有上限**（`optimization_max_step_m`）：单步大步会把点甩到障碍
//    另一侧，线搜索规模又大；信任域式的小步 + 单调下降更可控。
// 3. **退出必须可观测**：超时 / 无改进 / 迭代上限 / 收敛各有独立 `stopped_reason`，
//    调用方据此在诊断里写清「优化为什么没被采用」。
//
// 数值梯度按**局部代价**增量求值：改变第 i 个点只影响 i-2..i+2 的局部项，
// 因此单轮梯度是 O(N) 次 O(1) 求值，而不是 O(N) 次 O(N) 全量求值。
class SplineOptimizer2D
{
public:
  struct Result
  {
    bool ok{false};
    std::vector<Pose2D> poses;
    // 优化**实际起点**（重采样 + 去共线之后）。与 `poses` 同长，
    // 便于单测断言「每轮位移上限」，也便于诊断「优化从哪条折线出发」。
    std::vector<Pose2D> initial_poses;
    double initial_cost{std::numeric_limits<double>::infinity()};
    double final_cost{std::numeric_limits<double>::infinity()};
    int iterations{0};
    bool timed_out{false};
    double elapsed_s{0.0};
    // input_too_short / no_gradient / converged / no_improvement / max_iterations /
    // time_budget / collision_guard
    std::string stopped_reason;
  };

  Result optimize(
    const std::vector<Pose2D> & input, const DistanceField2D & df,
    const GridView & g, const PlannerParams & p,
    const std::function<bool(const Pose2D &)> & collides = nullptr) const
  {
    Result res;
    (void)g;
    // wall_clock_ok: elapsed diagnostics and the realtime-only deadline.
    const auto t0 = std::chrono::steady_clock::now();
    const auto timed_out = [&]() {
        // wall_clock_ok: optimization deadline only in realtime.
        return p.budget_mode == BudgetMode::kWallTime && std::chrono::duration<double>(
          std::chrono::steady_clock::now() - t0).count() > p.optimization_time_budget_s;
      };
    if (input.size() < 3 || !df.valid()) {
      res.poses = input;
      res.stopped_reason = "input_too_short";
      return res;
    }

    // ① 按弧长重采样 ② 删共线点（降低变量数，避免平滑项被密集点主导）
    std::vector<Pose2D> pts = resampleByArcLength(input, p.resample_spacing_m);
    pts = removeCollinear(pts, 0.05);
    if (pts.size() < 3) {
      res.poses = input;
      res.stopped_reason = "input_too_short";
      return res;
    }

    // 固定首尾：首点 = 当前车位，末点 = goal。中间点才是变量。
    const Pose2D first = pts.front();
    const Pose2D last = pts.back();
    std::vector<double> qx, qy;
    qx.reserve(pts.size());
    qy.reserve(pts.size());
    for (const Pose2D & q : pts) {
      qx.push_back(q.x);
      qy.push_back(q.y);
    }
    const size_t n = qx.size();

    auto collision_free = [&](void) {
        if (!collides) {return true;}
        for (size_t i = 1; i + 1 < n; ++i) {
          Pose2D q;
          q.x = qx[i];
          q.y = qy[i];
          q.yaw = std::atan2(qy[i + 1] - qy[i - 1], qx[i + 1] - qx[i - 1]);
          if (collides(q)) {return false;}
        }
        return true;
      };

    res.initial_poses = pts;
    double cost = localCostTotal(qx, qy, df, p);
    res.initial_cost = cost;
    double lr = 0.05;   // 初始步长（米量级）
    const double max_step = std::max(1e-3, p.optimization_max_step_m);
    int it = 0;
    std::string stop = "max_iterations";
    for (; it < p.optimization_max_iterations; ++it) {
      if (timed_out()) {
        res.timed_out = true;
        stop = "time_budget";
        break;
      }

      // 数值梯度（中心差分），只重算**受影响局部项**（i-2..i+2）。
      // 单轮成本 O(N) 次 O(1) 求值；全量求值版本是 O(N) 次 O(N)。
      const double eps = 1e-4;
      double max_grad = 0.0;
      std::vector<double> gx(n, 0.0), gy(n, 0.0);
      for (size_t i = 1; i + 1 < n; ++i) {
        const double save_x = qx[i], save_y = qy[i];
        qx[i] = save_x + eps;
        const double cp = localCostAffected(i, qx, qy, df, p);
        qx[i] = save_x - eps;
        const double cm = localCostAffected(i, qx, qy, df, p);
        qx[i] = save_x;
        gx[i] = (cp - cm) / (2.0 * eps);

        qy[i] = save_y + eps;
        const double cp2 = localCostAffected(i, qx, qy, df, p);
        qy[i] = save_y - eps;
        const double cm2 = localCostAffected(i, qx, qy, df, p);
        qy[i] = save_y;
        gy[i] = (cp2 - cm2) / (2.0 * eps);

        max_grad = std::max(max_grad, std::hypot(gx[i], gy[i]));
      }
      if (max_grad < 1e-6) {stop = "no_gradient"; break;}

      // 信任域：把「每轮候选位移」夹到 `optimization_max_step_m` 之内。
      double max_disp = 0.0;
      for (size_t i = 1; i + 1 < n; ++i) {
        max_disp = std::max(max_disp, lr * std::hypot(gx[i], gy[i]));
      }
      const double shrink = (max_disp > max_step) ? (max_step / max_disp) : 1.0;

      // Armijo 回溯线搜索：代价单调下降 **且** 通过 footprint 碰撞守卫。
      bool improved = false;
      bool rejected_by_collision = false;
      for (int trial = 0; trial < 8; ++trial) {
        for (size_t i = 1; i + 1 < n; ++i) {
          qx[i] -= shrink * lr * gx[i];
          qy[i] -= shrink * lr * gy[i];
        }
        // 首尾强制不变（数值上不会动，但显式写出来避免将来改梯度时出错）
        qx.front() = first.x; qy.front() = first.y;
        qx.back() = last.x; qy.back() = last.y;

        if (!collision_free()) {
          rejected_by_collision = true;
          // 回退并缩小步长（**不接受**碰撞构型，哪怕代价更低）
          for (size_t i = 1; i + 1 < n; ++i) {
            qx[i] += shrink * lr * gx[i];
            qy[i] += shrink * lr * gy[i];
          }
          lr *= 0.5;
          continue;
        }

        const double nc = localCostTotal(qx, qy, df, p);
        if (nc < cost - 1e-12) {
          cost = nc;
          improved = true;
          break;
        }
        // 回退并缩小步长
        for (size_t i = 1; i + 1 < n; ++i) {
          qx[i] += shrink * lr * gx[i];
          qy[i] += shrink * lr * gy[i];
        }
        lr *= 0.5;
        if (timed_out()) {
          res.timed_out = true;
          stop = "time_budget";
          break;
        }
      }
      if (!improved) {
        stop = rejected_by_collision ? "collision_guard" : "no_improvement";
        break;
      }
      lr = std::min(lr * 1.2, 0.2);   // 成功则略微放大步长
    }
    if (it >= p.optimization_max_iterations) {stop = "max_iterations";}

    // wall_clock_ok: optimizer diagnostics only.
    res.elapsed_s = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - t0).count();
    res.poses.clear();
    res.poses.reserve(qx.size());
    for (size_t i = 0; i < qx.size(); ++i) {
      Pose2D q;
      q.x = qx[i];
      q.y = qy[i];
      res.poses.push_back(q);
    }
    // 航向 = 切线
    for (size_t i = 0; i + 1 < res.poses.size(); ++i) {
      res.poses[i].yaw = std::atan2(
        res.poses[i + 1].y - res.poses[i].y,
        res.poses[i + 1].x - res.poses[i].x);
    }
    if (res.poses.size() >= 2) {
      res.poses.back().yaw = res.poses[res.poses.size() - 2].yaw;
    }
    res.final_cost = localCostTotal(qx, qy, df, p);
    // **没有实际下降就不叫优化成功**：否则「零次迭代 / 代价不变」会被当成
    // `kOptimizedPath` 发布 —— 那会把「优化被放弃」这条可观测事实藏起来。
    const bool improved = res.final_cost < res.initial_cost - 1e-12;
    const bool final_free = collision_free();
    res.ok = improved && final_free;
    if (!res.ok) {
      if (!final_free) {
        stop = "collision_guard";
      } else if (stop != "time_budget") {
        stop = "no_improvement";
      }
    }
    res.iterations = it;
    res.stopped_reason = stop;
    return res;
  }

  // 全量代价（诊断 / 单测可直接调用；与局部项之和必须一致）。
  static double evaluateCost(
    const std::vector<Pose2D> & poses, const DistanceField2D & df,
    const PlannerParams & p)
  {
    std::vector<double> qx, qy;
    qx.reserve(poses.size());
    qy.reserve(poses.size());
    for (const Pose2D & q : poses) {
      qx.push_back(q.x);
      qy.push_back(q.y);
    }
    return localCostTotal(qx, qy, df, p);
  }

private:
  // 三点圆拟合曲率（有符号）。与 `computeCurvatureSmooth` 同式，但按索引取点。
  static double tripleCurvature(
    double x0, double y0, double x1, double y1, double x2, double y2)
  {
    const double a = std::hypot(x1 - x0, y1 - y0);
    const double b = std::hypot(x2 - x1, y2 - y1);
    const double c = std::hypot(x2 - x0, y2 - y0);
    const double denom = a * b * c;
    if (denom < 1e-12) {return 0.0;}
    const double cross = (x1 - x0) * (y2 - y0) - (y1 - y0) * (x2 - x0);
    return 2.0 * cross / denom;
  }

  // **第 j 个点承载的局部代价**（已乘权重）。总代价 = 全部 j 之和。
  //
  // 为什么按点切分：改变 q_i 只会改变 i-2..i+2 这几个局部项，于是数值梯度可用
  // O(1) 的增量求值 —— 这正是「数值梯度成本随路径点数增长」那条问题的解法。
  // 各项的归属索引：
  //   length(j)       = 段 j-1→j                （j >= 1）
  //   smooth(j)       = 点 j 的二阶差分         （1 <= j <= n-2）
  //   clearance(j)    = 点 j 的离障短缺         （1 <= j <= n-2）
  //   curvature(j)    = 点 j 的三点圆曲率超限   （1 <= j <= n-2）
  //   curv_rate(j)    = (κ_j − κ_{j−1})²        （2 <= j <= n-2）
  //   heading(n-1)    = 末两段方向差²
  static double localCostAt(
    size_t j, const std::vector<double> & qx, const std::vector<double> & qy,
    const DistanceField2D & df, const PlannerParams & p)
  {
    const size_t n = qx.size();
    if (n < 3 || j >= n) {return 0.0;}
    double c = 0.0;

    if (j >= 1) {
      c += p.lambda_length * std::hypot(qx[j] - qx[j - 1], qy[j] - qy[j - 1]);
    }
    if (j >= 1 && j + 1 < n) {
      const double dx = qx[j + 1] - 2.0 * qx[j] + qx[j - 1];
      const double dy = qy[j + 1] - 2.0 * qy[j] + qy[j - 1];
      c += p.lambda_smooth * (dx * dx + dy * dy);

      const double d = df.smoothDistanceAt(qx[j], qy[j]);
      if (std::isfinite(d)) {
        const double short_fall = std::max(0.0, p.clearance_target_m - d);
        c += p.lambda_clearance * short_fall * short_fall;
      }

      const double kappa = std::fabs(tripleCurvature(
          qx[j - 1], qy[j - 1], qx[j], qy[j], qx[j + 1], qy[j + 1]));
      const double over = std::max(0.0, kappa - p.kappa_max);
      c += p.lambda_curvature * over * over;

      if (j >= 2 && j + 1 < n) {
        const double k_prev = tripleCurvature(
          qx[j - 2], qy[j - 2], qx[j - 1], qy[j - 1], qx[j], qy[j]);
        const double k_cur = tripleCurvature(
          qx[j - 1], qy[j - 1], qx[j], qy[j], qx[j + 1], qy[j + 1]);
        const double dk = k_cur - k_prev;
        c += p.lambda_curvature_rate * dk * dk;
      }
    }
    if (j + 1 == n) {
      const double a1 = std::atan2(qy[n - 2] - qy[n - 3], qx[n - 2] - qx[n - 3]);
      const double a2 = std::atan2(qy[n - 1] - qy[n - 2], qx[n - 1] - qx[n - 2]);
      const double e = normalizeAngle(a2 - a1);
      c += p.lambda_heading * e * e;
    }
    return c;
  }

  // 与点 i 相关的局部项之和（i-2..i+2）。用于增量数值梯度。
  static double localCostAffected(
    size_t i, const std::vector<double> & qx, const std::vector<double> & qy,
    const DistanceField2D & df, const PlannerParams & p)
  {
    const size_t n = qx.size();
    const size_t lo = (i > 2) ? (i - 2) : 1;
    const size_t hi = std::min(n - 1, i + 2);
    double c = 0.0;
    for (size_t j = lo; j <= hi; ++j) {c += localCostAt(j, qx, qy, df, p);}
    return c;
  }

  static double localCostTotal(
    const std::vector<double> & qx, const std::vector<double> & qy,
    const DistanceField2D & df, const PlannerParams & p)
  {
    const size_t n = qx.size();
    if (n < 3) {return std::numeric_limits<double>::infinity();}
    double c = 0.0;
    for (size_t j = 1; j < n; ++j) {c += localCostAt(j, qx, qy, df, p);}
    return c;
  }
};

}  // namespace planner
}  // namespace agc_ground

#endif  // AGC_GROUND__SPLINE_OPTIMIZER_2D_HPP_
