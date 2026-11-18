// agc_perception 置信度模型：可信度（声明值）与精度（协方差）解耦。
// 见 ADR-0009。

#pragma once

#include <algorithm>
#include <cmath>

namespace agc
{

/// 旧口径：2D 径向（Rayleigh）覆盖 P(|err| <= tol) = 1 - exp(-tol²/(2σ²))。
///
/// **不再用于生成 `TargetTrack.confidence`**（见文件头「为什么改」）。
/// 保留用途：给定通道 σ 与任务容差，评估"该通道的精度是否够用"——属**诊断量**，
/// 不是航迹可信度。任何调用点必须在注释里写明它算的是精度覆盖、不是可信度。
inline double coverageProbability(double sigma_xy_m, double tol_m)
{
  const double s2 = sigma_xy_m * sigma_xy_m;
  if (s2 <= 1e-12) {return 1.0;}
  const double c = 1.0 - std::exp(-(tol_m * tol_m) / (2.0 * s2));
  return std::min(1.0, std::max(0.0, c));
}

/// 旧名保留（避免下游 include 断裂）；语义同 `coverageProbability`，**不是** confidence。
inline double coverageConfidence(double sigma_xy_m, double tol_m)
{
  return coverageProbability(sigma_xy_m, tol_m);
}

/// 航迹可信度：由**通道配置显式声明**，不从 σ 派生。
/// 缺省 1.0 = "本通道的航迹按定义为真"（真值通道 / 理想基线）。
inline double declaredConfidence(double configured)
{
  return std::min(1.0, std::max(0.0, configured));
}

}  // namespace agc
