// 卡死判据（共享口径；ADR-0054）：纯逻辑、不依赖 ROS。
// 两实验臂用**同一窗口/门槛与同一分类字面**；基线条只做诊断，不开放恢复动作。
#ifndef AGC_GROUND__PROGRESS_MONITOR_HPP_
#define AGC_GROUND__PROGRESS_MONITOR_HPP_

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace agc_ground
{
namespace progress
{
constexpr double kPi = 3.14159265358979323846;

inline double wrapPi(double a)
{
  while (a > kPi) {a -= 2.0 * kPi;}
  while (a < -kPi) {a += 2.0 * kPi;}
  return a;
}

// 分类字面与 `agc_rl/recovery.py` 一一对应；是诊断证据，不得随意改名。
constexpr const char * kIdle = "idle";
constexpr const char * kNoProgress = "no_progress";
constexpr const char * kTrackingMismatch = "tracking_mismatch";
constexpr const char * kSafetyStop = "safety_stop";

struct Params
{
  double window_s{4.0};
  double progress_translation_m{0.10};
  double progress_rotation_rad{0.15};
  double cmd_v_eps{0.05};
  double cmd_w_eps{0.10};
  double yaw_flip_rad{0.05};
};

struct Sample
{
  double now_s{0.0};
  double x{0.0}, y{0.0}, yaw{0.0};
  double cmd_v{0.0}, cmd_w{0.0};
  bool safety_non_driving{false};
};

struct Decision
{
  std::string state{"NORMAL"};                 // NORMAL | SUSPECTED
  std::string classification{kIdle};
  double stalled_s{0.0};                        // 本事件已持续多久（仿真秒）
  double progress_m{0.0};                       // 窗口内净平移
  double progress_rad{0.0};                     // 窗口内累计转角
  std::int32_t events{0};                       // 进入 SUSPECTED 的次数
};

// 观测口径（B1）：窗口用**仿真时间**，暂停不前进；进展=净平移或方向一致的转角。
class Monitor
{
public:
  explicit Monitor(const Params & p = Params())
  : p_(p) {reset();}

  const Params & params() const {return p_;}

  void reset()
  {
    d_ = Decision{};
    have_win_ = false;
    win_s_ = 0.0;
    win_x_ = win_y_ = win_yaw_ = 0.0;
    prev_x_ = prev_y_ = prev_yaw_ = 0.0;
    acc_rot_ = 0.0;
    last_step_ = 0.0;
    flip_times_.clear();
    suspected_since_s_ = 0.0;
    have_last_ = false;
    last_now_s_ = 0.0;
  }

  // 一拍判定。时间不前进（暂停/回拨）时不推进任何阶段。
  const Decision & step(const Sample & s)
  {
    if (!have_last_) {
      have_last_ = true;
      last_now_s_ = s.now_s;
    } else if (s.now_s < last_now_s_) {
      reset();                                    // 时钟回拨：旧窗口不能再用
      have_last_ = true;
      last_now_s_ = s.now_s;
      return d_;
    } else if (s.now_s == last_now_s_) {
      return d_;                                  // 暂停：窗口不动
    }
    last_now_s_ = s.now_s;

    const bool want = std::fabs(s.cmd_v) >= p_.cmd_v_eps ||
      std::fabs(s.cmd_w) >= p_.cmd_w_eps;
    if (!have_win_) {
      anchorWindow(s);
    }
    double dyaw = wrapPi(s.yaw - prev_yaw_);
    acc_rot_ += std::fabs(dyaw);
    if (std::fabs(dyaw) >= p_.yaw_flip_rad) {
      if (last_step_ != 0.0 && ((dyaw >= 0.0) != (last_step_ >= 0.0))) {
        flip_times_.push_back(s.now_s);
      }
      last_step_ = dyaw;
    }
    prev_x_ = s.x;
    prev_y_ = s.y;
    prev_yaw_ = s.yaw;

    const double cutoff = s.now_s - p_.window_s;
    while (!flip_times_.empty() && flip_times_.front() < cutoff) {
      flip_times_.erase(flip_times_.begin());
    }
    const double net_m = std::hypot(s.x - win_x_, s.y - win_y_);
    const double net_rot = wrapPi(s.yaw - win_yaw_);
    const double elapsed = s.now_s - win_s_;
    const bool progressed = net_m >= p_.progress_translation_m ||
      (elapsed >= 0.5 * p_.window_s && acc_rot_ >= p_.progress_rotation_rad &&
      std::fabs(net_rot) >= 0.5 * p_.progress_rotation_rad &&
      std::fabs(net_rot) >= 0.5 * acc_rot_);
    const double flip_span = flip_times_.empty() ? 0.0 : s.now_s - flip_times_.front();
    const bool mismatch = flip_times_.size() >= 4 && flip_span >= 0.5 * p_.window_s &&
      net_m < p_.progress_translation_m;

    d_.progress_m = net_m;
    d_.progress_rad = acc_rot_;

    if (!want || progressed) {
      // 策略/基线自己要求零速，或确有进展：不是卡死；窗口重新锚定。
      d_.state = "NORMAL";
      d_.classification = kIdle;
      d_.stalled_s = 0.0;
      anchorWindow(s);
      return d_;
    }
    if (d_.state == "SUSPECTED") {
      d_.stalled_s = s.now_s - suspected_since_s_;
      return d_;
    }
    if (mismatch || (elapsed >= p_.window_s)) {
      d_.state = "SUSPECTED";
      d_.classification = mismatch ? kTrackingMismatch :
        (s.safety_non_driving ? kSafetyStop : kNoProgress);
      d_.stalled_s = 0.0;
      suspected_since_s_ = s.now_s;
      ++d_.events;
      anchorWindow(s);
    } else {
      d_.state = "NORMAL";
      d_.classification = kIdle;
      d_.stalled_s = 0.0;
    }
    return d_;
  }

  const Decision & decision() const {return d_;}

private:
  void anchorWindow(const Sample & s)
  {
    have_win_ = true;
    win_s_ = s.now_s;
    win_x_ = s.x;
    win_y_ = s.y;
    win_yaw_ = s.yaw;
    prev_x_ = s.x;
    prev_y_ = s.y;
    prev_yaw_ = s.yaw;
    acc_rot_ = 0.0;
    last_step_ = 0.0;
    d_.progress_m = 0.0;
    d_.progress_rad = 0.0;
  }

  Params p_;
  Decision d_;
  bool have_win_{false};
  double win_s_{0.0}, win_x_{0.0}, win_y_{0.0}, win_yaw_{0.0};
  double prev_x_{0.0}, prev_y_{0.0}, prev_yaw_{0.0};
  double acc_rot_{0.0}, last_step_{0.0};
  std::vector<double> flip_times_;
  double suspected_since_s_{0.0};
  bool have_last_{false};
  double last_now_s_{0.0};
};

// 从安全层诊断 JSON 里取 `"state":"XXX"`（只做字面抽取，不引入 JSON 依赖）。
inline std::string safetyStateOf(const std::string & json)
{
  const std::string key = "\"state\":\"";
  const auto b = json.find(key);
  if (b == std::string::npos) {return {};}
  const auto e = json.find('"', b + key.size());
  if (e == std::string::npos) {return {};}
  return json.substr(b + key.size(), e - b - key.size());
}

// 安全层里「本拍不驱动车体」的档位（与 `safety_policy.hpp` 的 toString 同字面）。
inline bool isNonDrivingSafetyState(const std::string & s)
{
  return s == "STARTUP" || s == "NO_COMMAND" || s == "NO_PERMIT" ||
         s == "BODY_INVALID" || s == "MAP_MISSING" || s == "MAP_STALE" ||
         s == "MAP_INVALID" || s == "CLOCK_ANOMALY" || s == "PARAM_INVALID" ||
         s == "BUDGET_EXCEEDED" || s == "STOP_EMERGENCY" || s == "STOP_COLLISION";
}

}  // namespace progress
}  // namespace agc_ground

#endif  // AGC_GROUND__PROGRESS_MONITOR_HPP_