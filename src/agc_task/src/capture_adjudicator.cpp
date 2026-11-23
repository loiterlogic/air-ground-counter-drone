// capture_adjudicator —— 捕获网 / 行为级链路中断的终态裁决。
// 见 ADR-0011。

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <agc_msgs/msg/agc_task_state.hpp>
#include <agc_msgs/msg/target_track_array.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/string.hpp>

#include "agc_task/capture_solver.hpp"

using AgcTaskState = agc_msgs::msg::AgcTaskState;
using agc_task::CaptureAdjudicator;
using agc_task::CaptureDecision;
using agc_task::CaptureStatus;
using agc_task::CaptureSolverAdjudicator;
using agc_task::CaptureParams;
using agc_task::Pose2;

class CaptureAdjudicatorNode : public rclcpp::Node
{
public:
  CaptureAdjudicatorNode()
  : Node("capture_adjudicator")
  {
    CaptureParams p;
    p.v0 = declare_parameter<double>("net_v0_mps", p.v0);
    const double angle_deg = declare_parameter<double>("net_angle_deg", 75.0);
    p.angle_rad = angle_deg * M_PI / 180.0;
    p.g = declare_parameter<double>("net_g", p.g);
    p.diameter = declare_parameter<double>("net_diameter_m", p.diameter);
    p.drag = declare_parameter<double>("net_drag", p.drag);
    p.launcher_h = declare_parameter<double>("launcher_height_m", p.launcher_h);
    p.t_exp_s = declare_parameter<double>("net_t_exp_s", p.t_exp_s);
    p.cooldown_s = declare_parameter<double>("capture_cooldown_s", p.cooldown_s);
    p.flight_timeout_s = declare_parameter<double>("net_flight_timeout_s", p.flight_timeout_s);
    // ADR-0011：瞄准余量（m）——预演弹道最近距离须 ≤ 网半径 − 本值才允许释放。
    p.aim_margin = declare_parameter<double>("net_aim_margin_m", p.aim_margin);
    // ADR-0011（B2）：目标运动估计参数（单一注入；节点不得覆写）
    p.target_filter.fit_window_s =
      declare_parameter<double>("target_fit_window_s", p.target_filter.fit_window_s);
    p.target_filter.min_fit_s =
      declare_parameter<double>("target_fit_min_s", p.target_filter.min_fit_s);
    p.target_filter.min_samples = static_cast<size_t>(
      declare_parameter<int>("target_fit_min_samples", static_cast<int>(p.target_filter.min_samples)));
    p.target_filter.static_speed_eps =
      declare_parameter<double>("target_static_speed_eps_mps", p.target_filter.static_speed_eps);
    p.target_filter.gate_m = declare_parameter<double>("target_gate_m", p.target_filter.gate_m);
    p.target_filter.pos_alpha = declare_parameter<double>("target_pos_alpha", p.target_filter.pos_alpha);
    p.target_filter.max_lead_m = declare_parameter<double>("target_max_lead_m", p.target_filter.max_lead_m);
    model_id_ = declare_parameter<std::string>("model_id", "net_ballistic_frame_v2");
    p.applicable_min = declare_parameter<double>("applicable_min_alt_m", 0.0);
    // ADR-0011：**上限不再由参数给出，改由弹道参数派生**。
    // 旧式 `applicable_max_alt_m` 是手写的第二配置文件：它与 gateStatus 的 `disc<0`（可达性）
    // 是**同一个条件** `h > (v0·sinθ)²/(2g)`，两处分别维护 → 改了 net_v0_mps / net_angle_deg
    // 而忘了改本值，就会出现「明明打得到却被判 out_of_applicable_range」的静默不一致
    // （也是本次抬高度时"显式阻碍启动"的根源）。派生后改网参数，上限自动跟随。
    const double vy0_param = p.v0 * std::sin(p.angle_rad);
    p.applicable_max = (vy0_param * vy0_param) / (2.0 * p.g);
    applicableMin_ = p.applicable_min;
    applicableMax_ = p.applicable_max;
    link_loss_model_id_ = declare_parameter<std::string>("link_loss_model_id", "behavioral_range_gate");
    link_loss_min_ = declare_parameter<double>("link_loss_envelope_min_alt_m", 0.0);
    link_loss_max_ = declare_parameter<double>("link_loss_envelope_max_alt_m", 2.0);
    link_loss_max_range_ = declare_parameter<double>("link_loss_envelope_max_range_m", 1.0);

    car_max_age_s_ = declare_parameter<double>("car_max_age_s", 0.5);
    target_max_age_s_ = declare_parameter<double>("target_max_age_s", 0.5);
    confidence_min_ = declare_parameter<double>("confidence_min", 0.5);
    required_target_id_ = declare_parameter<std::string>("required_target_id", "");

    rate_hz_ = declare_parameter<double>("rate_hz", 20.0);
    // ：释放授权（任务决策，非自动）——缺省 false（保持跟踪类场景结局不变）。
    capture_authorized_ = declare_parameter<bool>("capture_authorized", false);
    const auto odom_topic = declare_parameter<std::string>("ground_odom_topic", "/agc/ground/odom");
    const auto target_topic = declare_parameter<std::string>("target_topic", "/agc/targets");
    const auto hit_topic = declare_parameter<std::string>("hit_topic", "/agc/task/capture_hit");
    const auto env_topic = declare_parameter<std::string>("envelope_topic", "/agc/task/envelope_in");
    const auto evidence_topic =
      declare_parameter<std::string>("capture_evidence_topic", "/agc/task/capture_evidence");
    const auto link_loss_env_topic =
      declare_parameter<std::string>("link_loss_envelope_topic", "/agc/task/envelope_link_loss");
    const auto task_state_topic =
      declare_parameter<std::string>("task_state_topic", "/agc/task/state");
    // ADR-0016：episode 身份**配置文件** = `task_manager` 发布的 `/agc/task/episode`（而非物理复位 epoch）。
    // 启动期 `scenario_reset` 的 initial gated reset 与 start 的 reset 存在竞态；若本节点沿用
    // `/agc/scenario/reset_epoch`，事件 ep 会比 task_manager 锁存的 episode 身份大 1 → 全部被拒收。
    const auto episode_topic =
      declare_parameter<std::string>("episode_topic", "/agc/task/episode");
    const auto event_topic =
      declare_parameter<std::string>("capture_event_topic", "/agc/task/capture_event");
    const auto capture_event_out_topic =
      declare_parameter<std::string>("capture_solver_topic", "/agc/task/capture_solver");

    adjudicator_ = std::make_unique<CaptureSolverAdjudicator>(p);
    hit_pub_ = create_publisher<std_msgs::msg::String>(
      hit_topic, rclcpp::QoS(1).transient_local());
    event_pub_ = create_publisher<std_msgs::msg::String>(
      event_topic, rclcpp::QoS(1).transient_local());
    env_pub_ = create_publisher<std_msgs::msg::Bool>(env_topic, 10);
    evidence_pub_ = create_publisher<std_msgs::msg::String>(evidence_topic, 10);
    link_loss_env_pub_ = create_publisher<std_msgs::msg::Bool>(link_loss_env_topic, 10);
    capture_evt_pub_ = create_publisher<std_msgs::msg::String>(capture_event_out_topic, 10);

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      odom_topic, 10, [this](nav_msgs::msg::Odometry::SharedPtr m) {
        car_.x = m->pose.pose.position.x; car_.y = m->pose.pose.position.y;
        car_.z = m->pose.pose.position.z; car_.valid = true;
        car_rx_ = now();
      });
    target_sub_ = create_subscription<agc_msgs::msg::TargetTrackArray>(
      target_topic, 10, [this](agc_msgs::msg::TargetTrackArray::SharedPtr m) {
        // 空数组 = **本拍无新观测**（门控 / 丢包），不是目标消失（ADR-0009）。
        // 与 standoff_follower / trajectory_tracker / task_manager 同款修正：
        // 保持上一有效航迹，由年龄（target_max_age_s）判定失效——解算自身另有新鲜度门。
        if (m->tracks.empty()) {
          ++diag_empty_;
          return;
        }
        const auto & t = m->tracks.front();
        const auto & pos = t.pose.pose.position;
        // ADR-0011：速度不再在回调里用逐帧差分（噪声被 1/dt 放大）；改由 TargetMotionFilter
        // 在控制拍上做时间窗回归，并按静止阈值置零。
        target_.x = pos.x; target_.y = pos.y; target_.z = pos.z;
        target_.valid = true;
        target_conf_ = t.confidence;
        target_id_ = t.target_id;
        target_rx_ = now();
        // T3：观测年龄 / 航迹选择一致性诊断（只读，不改选择规则）。
        target_stamp_s_ = rclcpp::Time(t.header.stamp).seconds();
        target_stamp_valid_ = true;
        n_tracks_ = m->tracks.size();
        size_t max_i = 0;
        for (size_t i = 1; i < m->tracks.size(); ++i) {
          if (m->tracks[i].confidence > m->tracks[max_i].confidence) {max_i = i;}
        }
        front_is_max_conf_ = (max_i == 0);
        max_conf_target_id_ = m->tracks[max_i].target_id;
      });
    task_state_sub_ = create_subscription<AgcTaskState>(
      task_state_topic, 10,
      [this](AgcTaskState::SharedPtr m) {task_state_ = m->state;});
    episode_sub_ = create_subscription<std_msgs::msg::Int32>(
      episode_topic, rclcpp::QoS(1).transient_local(),
      [this](std_msgs::msg::Int32::SharedPtr m) {onEpisodeId(m->data);});

    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / std::max(rate_hz_, 1e-3)),
      [this]() {tick();});
    RCLCPP_INFO(get_logger(),
      "capture_adjudicator（最小动态捕获）就绪：model_id=%s v0=%.2f θ=%.1f° d=%.2f drag=%.2f "
      "适用高度=[%.3f, %.3f] m t_exp=%.2f s cooldown=%.2f s flight_timeout=%.2f s；"
      "独立链路中断包络模型=%s 高度=[%.3f, %.3f] m 水平≤%.3f m",
      model_id_.c_str(), p.v0, angle_deg, p.diameter, p.drag,
      p.applicable_min, p.applicable_max, p.t_exp_s, p.cooldown_s, p.flight_timeout_s,
      link_loss_model_id_.c_str(), link_loss_min_, link_loss_max_, link_loss_max_range_);
  }

private:
  void tick()
  {
    const auto t = now();
    const double t_s = t.seconds();
    const bool car_fresh = car_.valid && (t - car_rx_).seconds() <= car_max_age_s_;
    const bool target_fresh =
      target_.valid && (t - target_rx_).seconds() <= target_max_age_s_ &&
      target_conf_ >= confidence_min_;

    // ADR-0011：新鲜度 / 置信度编码为位姿有效性，**不**提前 return —— 在飞捕获网每拍都要推进。
    Pose2 car = car_;
    car.valid = car_fresh;
    Pose2 target = target_;
    target.valid = target_fresh;

    const bool window_open = (task_state_ == AgcTaskState::GROUND_APPROACH);
    const bool identity_ok =
      required_target_id_.empty() || (target_id_ == required_target_id_);
    const bool allow_capture =
      car_fresh && target_fresh && window_open && identity_ok && capture_authorized_ &&
      have_epoch_;

    const CaptureDecision d = adjudicator_->step(car, target, t_s, allow_capture);

    // 输入失效时不发布 envelope（保持既有 CCO 口径）；在飞推进 / 终局仍由下方 switch 处理。
    if (car_fresh && target_fresh) {
      std_msgs::msg::Bool eb;
      eb.data = d.engaged;
      env_pub_->publish(eb);

      const double hj = target.z - car.z;
      const double jdist = std::hypot(target.x - car.x, target.y - car.y);
      std_msgs::msg::Bool jb;
      jb.data = (hj >= link_loss_min_ && hj <= link_loss_max_ && jdist <= link_loss_max_range_);
      link_loss_env_pub_->publish(jb);
    }

    switch (d.status) {
      case CaptureStatus::kCaptureReleased:
        publishCaptureEvent("CAPTURE_FIRED", d);
        publishEvidence(evidenceString("CAPTURE_FIRED", d.shot_id, d));
        RCLCPP_INFO(get_logger(),
          "CAPTURE_FIRED shot=%s t=%.3f h=%.3f dist=%.3f pred=(%.2f,%.2f,%.2f) "
          "vel=(%.2f,%.2f,%.2f) est=(%.2f,%.2f,%.2f) t_est=%.3f target_id=%s conf=%.3f age=%.3f "
          "ntracks=%zu front_is_maxconf=%d maxconf_target_id=%s model_id=%s epoch=%d",
          d.shot_id.c_str(), d.t_release, d.h, d.dist, d.predicted.x, d.predicted.y, d.predicted.z,
          d.target_vel.x, d.target_vel.y, d.target_vel.z,
          d.est.x, d.est.y, d.est.z, d.t_est,
          target_id_.c_str(), static_cast<double>(target_conf_), targetAgeS(t),
          n_tracks_, front_is_max_conf_ ? 1 : 0, max_conf_target_id_.c_str(),
          model_id_.c_str(), current_epoch_);
        break;
      case CaptureStatus::kHit:
        publishCaptureEvent("CAPTURE_HIT", d);
        if (allow_capture && !fired_) {
          fired_ = true;
          std_msgs::msg::String hit;
          hit.data = "CAPTURE_NET";    // 契约 #terminal-semantics：值恰为 CAPTURE_NET
          hit_pub_->publish(hit);
          publishEvent(t, d.shot_id);
        }
        publishEvidence(evidenceString("CAPTURE_HIT", "CAPTURE_NET", d));
        RCLCPP_WARN(get_logger(),
          "CAPTURE（捕获网动态命中）：shot=%s model_id=%s h=%.3f dist=%.3f flight=%.3f s "
          "miss_dist=%.3f m epoch=%d",
          d.shot_id.c_str(), model_id_.c_str(), d.h, d.dist, d.flight_s, d.miss_dist, current_epoch_);
        break;
      case CaptureStatus::kMiss:
        publishCaptureEvent("CAPTURE_MISS", d);
        publishEvidence(evidenceString("CAPTURE_MISS", d.shot_id, d));
        RCLCPP_WARN(get_logger(),
          "CAPTURE_MISS shot=%s model_id=%s h=%.3f dist=%.3f flight=%.3f s miss_dist=%.3f m epoch=%d",
          d.shot_id.c_str(), model_id_.c_str(), d.h, d.dist, d.flight_s, d.miss_dist, current_epoch_);
        break;
      case CaptureStatus::kAborted:
        // ADR-0011：显式中止（episode_reset / clock_regression）——不发布 capture_hit、不写 CAPTURE_NET。
        publishCaptureEvent("CAPTURE_ABORTED", d);
        publishEvidence(evidenceString("CAPTURE_ABORTED", d.shot_id, d));
        RCLCPP_WARN(get_logger(),
          "CAPTURE_ABORTED shot=%s reason=%s t=%.3f flight=%.3f s miss_dist=%.3f m model_id=%s epoch=%d",
          d.shot_id.c_str(), d.reason.c_str(), d.t_event, d.flight_s, d.miss_dist,
          model_id_.c_str(), current_epoch_);
        break;
      default:
        break;
    }

    // 门标注只在两路输入均有效的拍产生（与既有 CCO 口径一致）。
    if (car_fresh && target_fresh) {
      const std::string label = skipLabel(d.status);
      if (!label.empty() && label != last_skip_label_) {
        last_skip_label_ = label;
        publishEvidence(evidenceString("CAPTURE_SKIP", label, d));
      } else if (label.empty()) {
        last_skip_label_.clear();
      }
    }
  }

  // episode 身份变化 = 新 episode → 复位解算（清冷却 / 在飞）与一次性命中标志。
  // ADR-0011：复位前若仍有在飞捕获网，先发一条 CAPTURE_ABORTED reason=episode_reset（唯一结局）。
  void onEpisodeId(int e)
  {
    if (!have_epoch_ || e != current_epoch_) {
      if (adjudicator_->inFlight()) {
        const auto t = now();
        const CaptureDecision ab = adjudicator_->abortInFlight("episode_reset", t.seconds());
        publishCaptureEvent("CAPTURE_ABORTED", ab);
        publishEvidence(evidenceString("CAPTURE_ABORTED", ab.shot_id, ab));
      }
      current_epoch_ = e;
      have_epoch_ = true;
      fired_ = false;
      last_skip_label_.clear();
      adjudicator_->reset(e);
    }
  }

  // 配套事件串 `CAPTURE_NET ep=<epoch> t=<ros_sec> target=<id> shot=<shot_id>`（可解析；非命令者）。
  // 末位追加 `shot=` 不破坏 task_manager 的 parseEp（stoi 止于非数字）与 firstToken。
  void publishEvent(const rclcpp::Time & t, const std::string & shot_id)
  {
    std::string text = "CAPTURE_NET ep=" + std::to_string(current_epoch_) +
                       " t=" + fmt(t.seconds()) + " target=" + target_id_ +
                       " shot=" + shot_id;
    std_msgs::msg::String m;
    m.data = text;
    event_pub_->publish(m);
  }

  void publishCaptureEvent(const std::string & kind, const CaptureDecision & d)
  {
    std::string text = kind + " shot=" + d.shot_id +
                       " t_release=" + fmt(d.t_release) +
                       " flight_s=" + fmt(d.flight_s) +
                       " miss_dist_m=" + fmt(d.miss_dist) +
                       " h=" + fmt(d.h) + " dist=" + fmt(d.dist);
    // ADR-0011：中止事件附加 reason / 仿真时刻（追加 token，不破坏既有解析）。
    if (!d.reason.empty()) {
      text += " reason=" + d.reason + " t=" + fmt(d.t_event);
    }
    std_msgs::msg::String m;
    m.data = text;
    capture_evt_pub_->publish(m);
  }

  std::string evidenceString(
    const char * kind, const std::string & value, const CaptureDecision & d) const
  {
    std::string text = kind + std::string(" ") + value +
                       " model_id=" + model_id_ +
                       " applicable_min_alt_m=" + fmt(applicableMin_) +
                       " applicable_max_alt_m=" + fmt(applicableMax_) +
                       " h=" + fmt(d.h) + " dist=" + fmt(d.dist) +
                       " shot=" + d.shot_id +
                       " flight_s=" + fmt(d.flight_s) +
                       " miss_dist_m=" + fmt(d.miss_dist);
    if (!d.reason.empty()) {
      text += " reason=" + d.reason;
    }
    return text;
  }

  void publishEvidence(const std::string & text)
  {
    std_msgs::msg::String m;
    m.data = text;
    evidence_pub_->publish(m);
  }

  std::string skipLabel(CaptureStatus s) const
  {
    switch (s) {
      case CaptureStatus::kOutOfApplicableRange: return "out_of_applicable_range";
      case CaptureStatus::kUnreachable: return "unreachable";
      default: return "";
    }
  }

  // T3：目标观测年龄 now − header.stamp（s；不可得时 -1）。
  double targetAgeS(const rclcpp::Time & t) const
  {
    return target_stamp_valid_ ? (t.seconds() - target_stamp_s_) : -1.0;
  }

  static std::string fmt(double v)
  {
    char buf[32];
    std::snprintf(buf, sizeof(buf), "%.4f", v);
    return std::string(buf);
  }

  double rate_hz_{20.0};
  bool fired_{false};
  bool capture_authorized_{false};
  std::string last_skip_label_;
  std::string model_id_{"net_ballistic_frame_v2"};
  std::string link_loss_model_id_{"behavioral_range_gate"};
  double applicableMin_{0.0}, applicableMax_{2.009};
  double link_loss_min_{0.0}, link_loss_max_{2.0}, link_loss_max_range_{1.0};
  double car_max_age_s_{0.5}, target_max_age_s_{0.5}, confidence_min_{0.5};
  // 诊断：空数组拍数（"本拍无新观测"，不是"目标丢失"）——不静默吞掉
  unsigned long long diag_empty_{0};
  std::string required_target_id_{};
  uint8_t task_state_{0};
  int current_epoch_{-1};
  bool have_epoch_{false};
  float target_conf_{0.0f};
  std::string target_id_{};
  // T3：航迹选择一致性 / 观测年龄（只读诊断，不参与发射判定）。
  double target_stamp_s_{0.0};
  bool target_stamp_valid_{false};
  size_t n_tracks_{0};
  bool front_is_max_conf_{true};
  std::string max_conf_target_id_{};
  Pose2 car_, target_;
  rclcpp::Time car_rx_{0, 0, RCL_ROS_TIME}, target_rx_{0, 0, RCL_ROS_TIME};
  std::unique_ptr<CaptureAdjudicator> adjudicator_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr hit_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr event_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr env_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr evidence_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr link_loss_env_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr capture_evt_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<agc_msgs::msg::TargetTrackArray>::SharedPtr target_sub_;
  rclcpp::Subscription<AgcTaskState>::SharedPtr task_state_sub_;
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr episode_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CaptureAdjudicatorNode>());
  rclcpp::shutdown();
  return 0;
}
