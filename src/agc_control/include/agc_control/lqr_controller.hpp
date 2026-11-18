// agc_control/lqr_controller.hpp —— LQR 控制器插件（pluginlib）。
// 被控对象取位置环等效双积分器：ẍ = u（u 为加速度指令）。
// 见 ADR-0004、ADR-0009。

#pragma once

#include <limits>
#include <string>

#include <Eigen/Core>

#include "agc_control/controller.hpp"

namespace agc_control
{

class LqrController : public Controller
{
public:
  void configure(ParamReader & params) override;
  void reset() override {}
  Eigen::Vector3d computeAcceleration(const State & state, const Reference & ref) override;
  std::string name() const override {return "lqr";}

  /// 供单测 / 诊断：求得的 3×6 反馈增益（按 [e_p, e_v] 顺序）
  const Eigen::Matrix<double, 3, 6> & gain() const {return K_;}

  // ---- ：数值健全只读诊断（**非** ABI / 非命令者）----
  /// DARE 迭代是否达残差阈值（未收敛 → configure 已抛错）
  bool converged() const {return converged_;}
  /// 末次迭代残差 max|P_next − P|（未收敛时 ≥ tol_）
  double residual() const {return residual_;}
  /// 实际迭代次数
  int iterations() const {return iters_;}
  /// 离散化步长 dt（s）
  double dt() const {return dt_;}
  /// 适用频率 1/dt（Hz）
  double appliedFrequencyHz() const {return dt_ > 0.0 ? 1.0 / dt_ : 0.0;}

private:
  void validateParameters();
  void solveDiscreteLqr();

  double q_pos_{4.0};
  double q_vel_{4.0};
  double r_{1.0};
  double dt_{0.02};
  double acc_max_{4.0};   // 加速度指令限幅（m/s²），<=0 表示不限幅
  // 默认迭代预算 2000（tol=1e-10 需约 559 次迭代收敛；旧默认 200 **未收敛**且被静默使用）。
  int max_iter_{2000};
  double tol_{1e-10};

  // DARE 收敛诊断（默认未收敛 → 未求解前不冒充可用）
  bool converged_{false};
  double residual_{std::numeric_limits<double>::infinity()};
  int iters_{0};

  Eigen::Matrix<double, 3, 6> K_{Eigen::Matrix<double, 3, 6>::Zero()};
};

}  // namespace agc_control
