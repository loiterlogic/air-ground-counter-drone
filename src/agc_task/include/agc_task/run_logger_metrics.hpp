// run_logger_metrics —— run_logger 的纯校验、归桶、接触上升沿与横向误差几何核（零 ROS 依赖）。
// 见 ADR-0010、ADR-0016、实验产物规范。

#ifndef AGC_TASK__RUN_LOGGER_METRICS_HPP_
#define AGC_TASK__RUN_LOGGER_METRICS_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <string>
#include <string_view>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace agc_task
{

// Silence measured at the subscriber, clipped to the active task window.
class ObstacleArrivalWindow
{
public:
  void start(double t)
  {
    *this = {};
    last_s_ = t;
  }

  void observe(double t, double max_age_s)
  {
    if (!last_s_ || t < *last_s_) {return;}
    const double gap = t - *last_s_;
    longest_s_ = std::max(longest_s_, gap);
    if (messages_ != 0 && gap > max_age_s) {++gaps_over_;}
    ++messages_;
    last_s_ = t;
  }

  std::optional<double> longestSilence(double end_s) const
  {
    if (!last_s_) {return std::nullopt;}
    return std::max(longest_s_, end_s - *last_s_);
  }

  uint64_t messages() const {return messages_;}
  uint64_t gapsOver() const {return gaps_over_;}

private:
  std::optional<double> last_s_;
  double longest_s_{0.0};
  uint64_t messages_{0}, gaps_over_{0};
};

// 将安全层诊断原因归入稳定统计桶（汇总至 summary.json）。
inline std::string safetyReasonBucket(
  const std::string & reason,
  uint8_t idle_state_code = 0,
  uint8_t acquired_state_code = 2)
{
  const std::string idle_state = "task state=" + std::to_string(idle_state_code);
  const std::string acquired_state = "task state=" + std::to_string(acquired_state_code);
  if (reason == idle_state) {return "task idle";}
  if (reason == acquired_state) {return "task target acquired";}
  if (reason.rfind("corridor d=", 0) == 0) {
    return reason.find("< emergency") != std::string::npos ?
           "corridor below emergency distance" : "corridor below collision distance";
  }
  for (const std::string_view prefix : {
      "unknown ratio", "swept hit", "swept unknown", "slow corridor", "rotate slow",
      "rotate clear", "recover pending", "map age", "body age", "command age", "permit age"})
  {
    if (reason.compare(0, prefix.size(), prefix) == 0) {return std::string(prefix);}
  }
  return reason;
}

// campaign 名合法性前闸（实验产物规范）：`^[a-z][a-z0-9]*(-[a-z0-9]+)*$`、长 2–32、
// 禁阶段/轮次前缀与泛词，避免在建目录后才发现非法证据路径。
inline bool campaignNameOk(const std::string & name, std::string * why)
{
  auto reject = [why](const std::string & msg) {
      if (why != nullptr) {*why = msg;}
      return false;
    };
  if (name.size() < 2 || name.size() > 32) {
    return reject("长度不在 2–32");
  }
  if (!(name[0] >= 'a' && name[0] <= 'z')) {
    return reject("首字符必须是 a-z");
  }
  for (size_t i = 1; i < name.size(); ++i) {
    const char c = name[i];
    const bool ok = (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '-';
    if (!ok) {
      return reject("只允许 a-z / 0-9 / '-'");
    }
    if (c == '-' && name[i - 1] == '-') {
      return reject("不得出现连续连字符");
    }
  }
  if (name.back() == '-') {
    return reject("不得以连字符结尾");
  }
  static constexpr char kPrefixes[] = {'n', 'w', 'p', 's', 'm', 'f', 'g', 'h'};
  const size_t dash = name.find('-');
  const std::string head = (dash == std::string::npos) ? name : name.substr(0, dash);
  if (head.size() >= 2 && head.size() <= 3) {
    bool all_digit_tail = true;
    for (size_t i = 1; i < head.size(); ++i) {
      if (!(head[i] >= '0' && head[i] <= '9')) {all_digit_tail = false; break;}
    }
    if (all_digit_tail) {
      for (const char pf : kPrefixes) {
        if (head[0] == pf) {
          return reject("使用阶段/轮次前缀（禁 w6 / m0 / n3 / s07 等）");
        }
      }
    }
  }
  if (head == "round") {
    return reject("使用阶段/轮次前缀 round-");
  }
  static constexpr std::string_view kBanned[] = {
    "campaign", "test", "tmp", "new", "final", "misc"};
  for (const std::string_view b : kBanned) {
    if (name == b) {
      return reject(std::string("使用泛词 ") + std::string(b));
    }
  }
  return true;
}

inline double yawFromQuaternion(double qx, double qy, double qz, double qw)
{
  return std::atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz));
}

struct LateralErrorSample
{
  bool valid{false};
  double signed_ey{0.0};
  double dist_sq{0.0};
};

// 将车位姿投影到最近路径线段，输出车体系横向误差（左正）；超出 max_dist_sq 视作换路瞬态忽略。
inline LateralErrorSample projectLateralError(
  double x, double y, double yaw,
  const std::vector<std::pair<double, double>> & path_pts,
  double max_dist_sq = 25.0)
{
  LateralErrorSample out;
  double best_d2 = std::numeric_limits<double>::infinity();
  double best_ey = 0.0;
  bool found = false;
  const double sy = std::sin(yaw);
  const double cy = std::cos(yaw);
  for (size_t i = 0; i + 1 < path_pts.size(); ++i) {
    const double x0 = path_pts[i].first;
    const double y0 = path_pts[i].second;
    const double dx = path_pts[i + 1].first - x0;
    const double dy = path_pts[i + 1].second - y0;
    const double seg2 = dx * dx + dy * dy;
    if (seg2 <= 1e-18) {continue;}
    double t = ((x - x0) * dx + (y - y0) * dy) / seg2;
    t = t < 0.0 ? 0.0 : (t > 1.0 ? 1.0 : t);
    const double px = x0 + t * dx;
    const double py = y0 + t * dy;
    const double d2 = (px - x) * (px - x) + (py - y) * (py - y);
    if (d2 >= best_d2) {continue;}
    best_d2 = d2;
    best_ey = -sy * (px - x) + cy * (py - y);
    found = true;
  }
  if (!found || best_d2 > max_dist_sq) {return out;}
  out.valid = true;
  out.signed_ey = best_ey;
  out.dist_sq = best_d2;
  return out;
}

// 最近秩法分位数格式化；空样本输出 JSON null。
inline std::string formatNearestRankPercentile(const std::vector<double> & samples, double q)
{
  if (samples.empty()) {return "null";}
  std::vector<double> v = samples;
  std::sort(v.begin(), v.end());
  const size_t n = v.size();
  size_t idx = static_cast<size_t>(std::ceil(q * static_cast<double>(n)));
  idx = idx == 0 ? 0 : idx - 1;
  if (idx >= n) {idx = n - 1;}
  return std::to_string(v[idx]);
}

struct RawContactPair
{
  std::string collision1;
  std::string collision2;
  double min_finite_depth{std::numeric_limits<double>::infinity()};
  bool have_pos{false};
  double pos_x{0.0}, pos_y{0.0}, pos_z{0.0};
};

// 一次真实碰撞事件（GZ contact 真值；独立于代理口径）。
struct ContactEventRecord
{
  double t_sim_s{0.0};
  std::string other;
  bool have_depth{false};
  double depth{0.0};
  bool have_pos{false};
  double pos_x{0.0}, pos_y{0.0}, pos_z{0.0};
};

// 逐帧判定车↔非车接触对（排除 ground_plane），按上升沿去重产出新碰撞事件并更新上一帧集合。
inline std::vector<ContactEventRecord> detectRisingContactEvents(
  const std::vector<RawContactPair> & frame_contacts,
  double t_sim_s,
  std::unordered_set<std::string> & prev_pairs)
{
  std::unordered_set<std::string> frame_pairs;
  std::unordered_map<std::string, double> frame_depth;
  std::unordered_map<std::string, std::array<double, 3>> frame_pos;
  for (const auto & c : frame_contacts) {
    const bool car1 = c.collision1.find("agc_car") != std::string::npos;
    const bool car2 = c.collision2.find("agc_car") != std::string::npos;
    std::string other;
    if (car1 && !car2 && !c.collision2.empty()) {
      other = c.collision2;
    } else if (car2 && !car1 && !c.collision1.empty()) {
      other = c.collision1;
    } else {
      continue;
    }
    if (other.find("ground_plane") != std::string::npos) {continue;}
    frame_pairs.insert(other);
    if (std::isfinite(c.min_finite_depth)) {
      auto it = frame_depth.find(other);
      if (it == frame_depth.end() || c.min_finite_depth < it->second) {
        frame_depth[other] = c.min_finite_depth;
      }
    }
    if (c.have_pos && frame_pos.find(other) == frame_pos.end() &&
      std::isfinite(c.pos_x) && std::isfinite(c.pos_y) && std::isfinite(c.pos_z))
    {
      frame_pos[other] = {c.pos_x, c.pos_y, c.pos_z};
    }
  }

  std::vector<ContactEventRecord> rising;
  for (const auto & key : frame_pairs) {
    if (prev_pairs.count(key) != 0) {continue;}
    ContactEventRecord ev;
    ev.t_sim_s = t_sim_s;
    ev.other = key;
    const auto it = frame_depth.find(key);
    if (it != frame_depth.end() && std::isfinite(it->second)) {
      ev.have_depth = true;
      ev.depth = it->second;
    }
    const auto pit = frame_pos.find(key);
    if (pit != frame_pos.end()) {
      ev.have_pos = true;
      ev.pos_x = pit->second[0];
      ev.pos_y = pit->second[1];
      ev.pos_z = pit->second[2];
    }
    rising.push_back(std::move(ev));
  }
  prev_pairs = std::move(frame_pairs);
  return rising;
}

}  // namespace agc_task

#endif  // AGC_TASK__RUN_LOGGER_METRICS_HPP_
