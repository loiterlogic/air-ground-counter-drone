// goal_pilot —— 地面领航点短期预测与有期限保持策略（无 ROS 依赖，可单测）。
// 见 ADR-0013：目标失效时不反射固定点、不刷新源时间戳；窗口内保持最后有效领航点，超窗显式失效。

#ifndef AGC_TASK__GOAL_PILOT_HPP_
#define AGC_TASK__GOAL_PILOT_HPP_

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>

namespace agc_task
{

struct GoalPilotConfig
{
  double goal_x{4.0};
  double goal_y{3.0};
  bool goal_follow_target{false};
  double goal_hold_valid_s{1.0};
  double goal_predict_horizon_s{1.5};
  double goal_predict_max_speed_mps{2.0};
  double goal_pilot_step_m{1.0};
};

struct GoalTargetObservation
{
  double now_s{0.0};
  bool target_fresh{false};
  double target_age_s{std::numeric_limits<double>::quiet_NaN()};
  std::string target_id;
  double target_x{0.0};
  double target_y{0.0};
  double target_vx{0.0};
  double target_vy{0.0};
  double target_stamp_s{0.0};
};

enum class GoalReason : uint8_t
{
  TargetLost, FixedGoal, TargetFresh, HoldLastValid, Expired
};

struct GoalDecision
{
  bool valid{false};
  double x{0.0};
  double y{0.0};
  double stamp_s{0.0};
  double src_stamp_s{-1.0};
  double age_s{std::numeric_limits<double>::quiet_NaN()};
  int rev{0};
  GoalReason reason{GoalReason::TargetLost};
  std::string target_id;
};

class GoalPilot
{
public:
  explicit GoalPilot(const GoalPilotConfig & cfg = GoalPilotConfig{})
  : cfg_(cfg)
  {}

  void set_config(const GoalPilotConfig & cfg) {cfg_ = cfg;}
  const GoalPilotConfig & config() const {return cfg_;}

  void reset_episode()
  {
    have_last_valid_target_ = false;
    last_valid_target_x_ = 0.0;
    last_valid_target_y_ = 0.0;
    last_valid_target_stamp_s_ = 0.0;
    last_valid_target_rx_s_ = 0.0;
    last_valid_target_id_.clear();
    have_pilot_ = false;
    pilot_x_ = 0.0;
    pilot_y_ = 0.0;
    goal_rev_ = 0;
  }

  bool have_pilot() const {return have_pilot_;}
  int rev() const {return goal_rev_;}
  double pilot_x() const {return pilot_x_;}
  double pilot_y() const {return pilot_y_;}

  // 高频刷新领航点：位移超过 goal_pilot_step_m 才递增 rev，避免每拍作废规划路径。
  void update_pilot(const GoalTargetObservation & obs)
  {
    if (!cfg_.goal_follow_target || !obs.target_fresh) {return;}

    const double age = std::max(0.0, obs.now_s - obs.target_stamp_s);
    const double horizon = std::min(cfg_.goal_predict_horizon_s, age + cfg_.goal_predict_horizon_s);
    const double speed = std::hypot(obs.target_vx, obs.target_vy);
    double px = obs.target_x;
    double py = obs.target_y;
    if (std::isfinite(speed) && speed <= cfg_.goal_predict_max_speed_mps) {
      px += obs.target_vx * horizon;
      py += obs.target_vy * horizon;
    }

    const bool moved = !have_pilot_ ||
      std::hypot(px - pilot_x_, py - pilot_y_) >= cfg_.goal_pilot_step_m;
    if (moved) {
      pilot_x_ = px;
      pilot_y_ = py;
      have_pilot_ = true;
      ++goal_rev_;
    }
  }

  GoalDecision evaluate(const GoalTargetObservation & obs)
  {
    GoalDecision out;
    out.rev = goal_rev_;

    if (!cfg_.goal_follow_target) {
      out.valid = true;
      out.x = cfg_.goal_x;
      out.y = cfg_.goal_y;
      out.stamp_s = obs.now_s;
      out.src_stamp_s = obs.now_s;
      out.reason = GoalReason::FixedGoal;
      return out;
    }

    if (obs.target_fresh) {
      if (!have_pilot_) {
        update_pilot(obs);
        out.rev = goal_rev_;
      }
      out.valid = true;
      out.x = have_pilot_ ? pilot_x_ : obs.target_x;
      out.y = have_pilot_ ? pilot_y_ : obs.target_y;
      out.stamp_s = obs.target_stamp_s;
      out.src_stamp_s = obs.target_stamp_s;
      out.age_s = obs.target_age_s;
      out.target_id = obs.target_id;
      out.reason = GoalReason::TargetFresh;

      have_last_valid_target_ = true;
      last_valid_target_x_ = obs.target_x;
      last_valid_target_y_ = obs.target_y;
      last_valid_target_stamp_s_ = obs.target_stamp_s;
      last_valid_target_rx_s_ = obs.now_s;
      last_valid_target_id_ = obs.target_id;
      return out;
    }

    if (have_last_valid_target_ &&
      (obs.now_s - last_valid_target_rx_s_) <= cfg_.goal_hold_valid_s)
    {
      out.valid = true;
      out.x = have_pilot_ ? pilot_x_ : last_valid_target_x_;
      out.y = have_pilot_ ? pilot_y_ : last_valid_target_y_;
      out.stamp_s = last_valid_target_stamp_s_;
      out.src_stamp_s = last_valid_target_stamp_s_;
      out.age_s = obs.now_s - last_valid_target_stamp_s_;
      out.target_id = last_valid_target_id_;
      out.reason = GoalReason::HoldLastValid;
      return out;
    }

    out.valid = false;
    out.reason = have_last_valid_target_ ? GoalReason::Expired : GoalReason::TargetLost;
    out.target_id = last_valid_target_id_;
    if (have_last_valid_target_) {
      out.src_stamp_s = last_valid_target_stamp_s_;
      out.age_s = obs.now_s - last_valid_target_stamp_s_;
    }
    return out;
  }

private:
  GoalPilotConfig cfg_{};
  bool have_last_valid_target_{false};
  double last_valid_target_x_{0.0};
  double last_valid_target_y_{0.0};
  double last_valid_target_stamp_s_{0.0};
  double last_valid_target_rx_s_{0.0};
  std::string last_valid_target_id_;
  bool have_pilot_{false};
  double pilot_x_{0.0};
  double pilot_y_{0.0};
  int goal_rev_{0};
};

}  // namespace agc_task

#endif  // AGC_TASK__GOAL_PILOT_HPP_
