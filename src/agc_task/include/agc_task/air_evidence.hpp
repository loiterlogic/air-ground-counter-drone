// air_evidence.hpp —— 空中跟踪误差 / hold / 观测延迟取证（**独立单元**）。
// 从 `run_logger.cpp` 拆出（原文件 1,664 行，本单元约 250 行）。
// 见 ADR-0016。

#ifndef AGC_TASK_AIR_EVIDENCE_HPP_
#define AGC_TASK_AIR_EVIDENCE_HPP_

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/string.hpp>
#include <trajectory_msgs/msg/multi_dof_joint_trajectory.hpp>

namespace agc_task
{

/// 空中跟踪误差 / hold 边沿 / 观测延迟的**唯一**取证实现。
///
/// * `onOdom` / `onRef` 累积并做仿真时间戳最近邻配对（容差 `pair_max_dt_s`）；
/// * `onStatus` 取 `tracking_status` JSON 的 `frozen` 字段做**边沿**计数；
/// * `json` 产出 `summary.json` 的 `tracking_error_metrics` 块。
///
/// 全部是**派生诊断**，不参与任何终态 / 安全判定。
class AirEvidence
{
public:
  struct Config
  {
    std::string odom_topic;
    std::string ref_topic;
    std::string status_topic;
    bool enabled{true};
    double pair_max_dt_s{0.02};
    // ADR-0022 primary DV：固定观测窗（与 visibility_metrics 同一窗口起点/时长）。
    double obs_window_s{60.0};
  };

  AirEvidence() = default;
  explicit AirEvidence(const Config & cfg) : cfg_(cfg) {}

  const Config & config() const {return cfg_;}

  void onOdom(const nav_msgs::msg::Odometry & m)
  {
    const double t = rclcpp::Time(m.header.stamp).seconds();
    odom_[t] = {m.pose.pose.position.x, m.pose.pose.position.y};
    ++odom_msgs_;
    pairSamples();
    prune(t);
  }

  void onRef(const trajectory_msgs::msg::MultiDOFJointTrajectory & m)
  {
    if (m.points.empty() || m.points.front().transforms.empty()) {return;}
    const auto & tr = m.points.front().transforms.front().translation;
    const double t = rclcpp::Time(m.header.stamp).seconds();
    ref_[t] = {tr.x, tr.y};
    ++ref_msgs_;
  }

  /// `/agc/air/tracking_status`（std_msgs/String，JSON）：取 `frozen` 字段做**边沿**计数。
  void onStatus(const std_msgs::msg::String & m)
  {
    static const std::string key = "\"frozen\"";
    const auto kp = m.data.find(key);
    if (kp == std::string::npos) {return;}
    const auto colon = m.data.find(':', kp + key.size());
    if (colon == std::string::npos) {return;}
    auto vp = colon + 1;
    while (vp < m.data.size() && m.data[vp] == ' ') {++vp;}
    const bool frozen = (m.data.compare(vp, 4, "true") == 0);
    ++status_msgs_;
    if (frozen && !frozen_prev_) {++hold_events_;}
    frozen_prev_ = frozen;
    if (frozen) {++frozen_msgs_;}
  }

  /// `summary.json` 的 `tracking_error_metrics` 块（字段集合与顺序**保持原样**）。
  std::string json() const
  {
    std::ostringstream o;
    const bool has_err = !err_.empty();
    const bool has_lat = !latency_.empty();
    o << "{";
    o << "\"definition_version\": \"n4_tracking_error_v1\", ";
    o << "\"note\": \"派生诊断，非契约硬约束 #hc-1 口径；err_eff = ‖/agc/air/tracking_ref − /agc/air/odom‖"
         "（水平 XY，仿真时间戳最近邻配对，容差 " << cfg_.pair_max_dt_s << " s）。"
         "hold_events 是 frozen 的**边沿**计数（非逐拍 WARN 行数）。\", ";
    // ---- hold ----
    o << "\"hold\": {\"applicable\": " << (status_msgs_ > 0 ? "true" : "false")
      << ", \"events\": " << hold_events_
      << ", \"frozen_msgs\": " << frozen_msgs_
      << ", \"status_msgs\": " << status_msgs_
      << ", \"note\": \"counting false→true edges of tracking_status.frozen\"}, ";
    // ---- 跟踪误差 ----
    o << "\"tracking_error_xy_m\": {"
      << "\"applicable\": " << (has_err ? "true" : "false")
      << ", \"paired_samples\": " << err_.size()
      << ", \"ref_msgs\": " << ref_msgs_
      << ", \"odom_msgs\": " << odom_msgs_;
    if (has_err) {
      o << ", \"p50\": " << quantile(err_, 0.50)
        << ", \"p95\": " << quantile(err_, 0.95)
        << ", \"p99\": " << quantile(err_, 0.99)
        << ", \"mean\": " << mean(err_)
        << ", \"max\": " << *std::max_element(err_.begin(), err_.end());
    } else {
      o << ", \"p50\": null, \"p95\": null, \"p99\": null, \"mean\": null, \"max\": null";
    }
    o << "}, ";
    // ---- 观测延迟（latency 可测）----
    o << "\"target_obs_latency_s\": {"
      << "\"applicable\": " << (has_lat ? "true" : "false")
      << ", \"samples\": " << latency_.size();
    if (has_lat) {
      o << ", \"p50\": " << quantile(latency_, 0.50)
        << ", \"p95\": " << quantile(latency_, 0.95)
        << ", \"max\": " << *std::max_element(
             latency_.begin(), latency_.end());
    } else {
      o << ", \"p50\": null, \"p95\": null, \"max\": null";
    }
    o << ", \"note\": \"now − track.header.stamp（源采样时刻）——即链路交付延迟的实测值\"}";
    o << "}";
    return o.str();
  }

  /// 观测延迟样本（由 `RunLogger::onTargets` 交付：它才是目标话题的唯一订阅者）。
  void addLatency(double lat) {latency_.push_back(lat);}

  /// 固定观测窗起点（= 首个 active 拍）；<0 表示尚未开始。
  void setWindowStart(double t) {window_start_s_ = t;}

  /// 观测窗时长（构造后补齐；与 `visibility_metrics` 同值）。
  void setObsWindow(double s) {cfg_.obs_window_s = s;}

  /// ADR-0022 primary DV 的独立字段（**不改** `tracking_error_metrics` 语义）。
  std::string dvJson() const
  {
    std::ostringstream o;
    const bool ok = !win_err_.empty();
    double se = 0.0;
    for (double x : win_err_) {se += x * x;}
    o << "{";
    o << "\"definition_version\": \"air_tracking_dv_v1\", ";
    o << "\"primary_of\": \"ADR-0022 P1\", ";
    o << "\"metric\": \"air_ref_tracking_error_xy_m\", ";
    o << "\"window_s\": " << cfg_.obs_window_s << ", ";
    o << "\"window_start_s\": " << (window_start_s_ >= 0.0 ? std::to_string(window_start_s_) : std::string("null")) << ", ";
    o << "\"applicable\": " << (ok ? "true" : "false") << ", ";
    o << "\"samples\": " << win_err_.size() << ", ";
    o << "\"ref_source\": \"" << ref_source_ << "\", ";
    if (ok) {
      o << "\"rmse\": " << std::sqrt(se / static_cast<double>(win_err_.size())) << ", "
        << "\"p95\": " << quantile(win_err_, 0.95) << ", "
        << "\"p50\": " << quantile(win_err_, 0.50) << ", "
        << "\"mean\": " << mean(win_err_) << ", "
        << "\"max\": " << *std::max_element(win_err_.begin(), win_err_.end());
    } else {
      o << "\"rmse\": null, \"p95\": null, \"p50\": null, \"mean\": null, \"max\": null";
    }
    o << ", \"note\": \"‖/agc/air/tracking_ref − /agc/air/odom‖ 水平 XY，仿真时间戳最近邻配对；"
         "只计固定观测窗内样本。**参考若由真值派生，本量只反映协同条件下的跟随误差，"
         "不得据此声称感知改善**。\"";
    o << "}";
    return o.str();
  }

  void setRefSource(std::string s) {ref_source_ = std::move(s);}

  /// 分位（线性插值，与 scripts/tracking/track_err_probe.py 的 aggregate 同口径）。
  static double quantile(std::vector<double> v, double q)
  {
    if (v.empty()) {return std::numeric_limits<double>::quiet_NaN();}
    std::sort(v.begin(), v.end());
    const double pos = q * static_cast<double>(v.size() - 1);
    const size_t lo = static_cast<size_t>(std::floor(pos));
    const size_t hi = std::min(lo + 1, v.size() - 1);
    const double frac = pos - static_cast<double>(lo);
    return v[lo] * (1.0 - frac) + v[hi] * frac;
  }

private:
  static double mean(const std::vector<double> & v)
  {
    if (v.empty()) {return std::numeric_limits<double>::quiet_NaN();}
    double sum = 0.0;
    for (double x : v) {sum += x;}
    return sum / static_cast<double>(v.size());
  }

  /// 把 odom 与参考按 stamp 最近邻配对，累积 err_eff。
  void pairSamples()
  {
    if (ref_.empty() || odom_.empty()) {return;}
    for (auto it = odom_.begin(); it != odom_.end(); ) {
      // 找 stamp 最近的参考
      auto lo = ref_.lower_bound(it->first);
      auto best = ref_.end();
      double best_dt = std::numeric_limits<double>::infinity();
      if (lo != ref_.end()) {best = lo; best_dt = std::abs(lo->first - it->first);}
      if (lo != ref_.begin()) {
        auto prev = std::prev(lo);
        const double d = std::abs(prev->first - it->first);
        if (d < best_dt) {best = prev; best_dt = d;}
      }
      if (best == ref_.end() || best_dt > cfg_.pair_max_dt_s) {
        ++it; continue;   // 等后续参考消息（不清缓冲）
      }
      const double dx = best->second.first - it->second.first;
      const double dy = best->second.second - it->second.second;
      const double e = std::sqrt(dx * dx + dy * dy);
      err_.push_back(e);
      // ADR-0022 primary DV：只累计**固定观测窗内**的配对样本（窗口起点 = 首个 active 拍）。
      if (window_start_s_ >= 0.0) {
        const double dt = it->first - window_start_s_;
        if (dt >= 0.0 && dt <= cfg_.obs_window_s) {win_err_.push_back(e);}
      }
      it = odom_.erase(it);
    }
  }

  /// 缓冲上界：避免长时间无参考时无限增长（超出即丢最旧，不静默涨内存）。
  void prune(double t)
  {
    constexpr size_t kMaxBuf = 4000;
    while (odom_.size() > kMaxBuf) {odom_.erase(odom_.begin());}
    while (ref_.size() > kMaxBuf) {ref_.erase(ref_.begin());}
    if (t - last_prune_s_ < 1.0) {return;}
    last_prune_s_ = t;
    const double horizon = t - 60.0;
    while (!odom_.empty() && odom_.begin()->first < horizon) {
      odom_.erase(odom_.begin());
    }
    while (!ref_.empty() && ref_.begin()->first < horizon) {
      ref_.erase(ref_.begin());
    }
  }

  Config cfg_;
  std::map<double, std::pair<double, double>> odom_;   // stamp → (x, y)
  std::map<double, std::pair<double, double>> ref_;    // stamp → (x, y)
  std::vector<double> err_;
  std::vector<double> win_err_;   // 固定观测窗内样本（primary DV）
  std::vector<double> latency_;   // 交付时刻 − track.header.stamp
  double window_start_s_{-1.0};
  std::string ref_source_{"unspecified"};
  std::uint64_t odom_msgs_{0}, ref_msgs_{0}, status_msgs_{0};
  std::uint64_t hold_events_{0}, frozen_msgs_{0};
  bool frozen_prev_{false};
  double last_prune_s_{0.0};
};

}  // namespace agc_task

#endif  // AGC_TASK_AIR_EVIDENCE_HPP_
