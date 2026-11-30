// target_takeoff_guard.cpp —— 目标机"是否真的起飞"的启动期守卫。
// ⚠ 当前 `gt_adapter` 是 `/agc/targets` 唯一发布者且无几何门控，上述"看不见"机制。

#include <chrono>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"

#include "agc_control/qos_profiles.hpp"
#include "agc_control/sim_clock_guard.hpp"

namespace
{
using namespace std::chrono_literals;

class TargetTakeoffGuard : public rclcpp::Node
{
public:
  TargetTakeoffGuard()
  : Node("target_takeoff_guard")
  {
    qos_monitor_.setLogger(get_logger());
    gt_topic_ = declare_parameter<std::string>("target_gt_topic", "/agc/gt/target_uav");
    out_topic_ = declare_parameter<std::string>("result_topic", "/agc/task/target_takeoff");
    min_alt_ = declare_parameter<double>("min_takeoff_alt_m", 5.0);
    timeout_s_ = declare_parameter<double>("startup_timeout_s", 45.0);
    poll_hz_ = declare_parameter<double>("rate_hz", 10.0);

    // latched：让晚到的消费者也能读到结论。
    pub_ = create_publisher<std_msgs::msg::Bool>(
      out_topic_, agc_control::stateLatchedQoS(), qos_monitor_.pubOptions(out_topic_));

    // **类型必须与发布方一致**：`/agc/gt/<entity>` 由 `gt_bypass` 以
    // `geometry_msgs/PoseStamped` 发布（见 `src/agc_perception/src/gt_bypass.cpp`）。
    // ：本节点此前按 `nav_msgs/Odometry` 订阅 → 同一话题上出现**两种类型**，
    // DDS 类型不匹配 → 回调**永不触发** → `have_gt_` 恒 false → 守卫只会误报"目标机未起飞"
    // （ `ros2 topic info` 显示 Type 为 `[PoseStamped, Odometry]` 两个）。
    sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      gt_topic_, agc_control::controlCmdQoS(),
      [this](geometry_msgs::msg::PoseStamped::SharedPtr m) {
        have_gt_ = true;
        last_z_ = m->pose.position.z;
        if (last_z_ >= min_alt_) {
          ok_ = true;
        }
      },
      qos_monitor_.subOptions(gt_topic_));

    RCLCPP_INFO(
      get_logger(),
      "目标机起飞守卫就绪：gt=%s 阈值 z≥%.2f m 超时 %.1fs（仅观察，不控制）",
      gt_topic_.c_str(), min_alt_, timeout_s_);

    started_ = now();
    have_started_ = started_.nanoseconds() > 0;
    timer_ = create_timer(
      std::chrono::duration<double>(1.0 / std::max(poll_hz_, 1e-3)),
      [this]() {tick();});

    clock_guard_.attach(get_clock(), get_logger());
    clock_guard_.trackTimer(timer_);
    clock_guard_.onJump([this](const agc_control::ClockJumpEvent & ev) {
      if (!ev.needsReset()) {return;}
      have_started_ = false;
    });
  }

  /// 守卫是否通过（`main` 据此决定退出码）。通过 = 观测到 gt_z ≥ 阈值。
  bool passed() const {return ok_;}

private:
  void tick()
  {
    if (ok_) {
      publish(true);
      RCLCPP_INFO(
        get_logger(), "目标机已起飞：gt_z=%.2f m ≥ 阈值 %.2f m（守卫通过）", last_z_, min_alt_);
      rclcpp::shutdown();
      return;
    }
    const auto t = now();
    if (!have_started_) {
      if (t.nanoseconds() <= 0) {return;}
      started_ = t;
      have_started_ = true;
      return;
    }
    const double elapsed = (t - started_).seconds();
    if (elapsed < 0.0) {
      started_ = t;
      return;
    }
    if (elapsed < timeout_s_) {return;}
    // 超时：大声报，并让进程以非零码退出（launch 侧可见）。
    publish(false);
    RCLCPP_ERROR(
      get_logger(),
      "目标机**未起飞**：%.1fs 内 gt_z 始终 < %.2f m（最后 gt_z=%.2f m，have_gt=%d）。"
      "常见原因：`target_driver` 未收到 odom（QoS durability 不匹配）/ 未 ARM / uXRCE 会话未建立。"
      "继续跑下去只会得到 AIR_SEARCH 超时，故在此显式失败。",
      timeout_s_, min_alt_, last_z_, have_gt_ ? 1 : 0);
    rclcpp::shutdown();
  }

  void publish(bool ok)
  {
    std_msgs::msg::Bool m;
    m.data = ok;
    pub_->publish(m);
  }

  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr pub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Time started_{0, 0, RCL_ROS_TIME};
  bool have_started_{false};
  std::string gt_topic_, out_topic_;
  double min_alt_{5.0}, timeout_s_{45.0}, poll_hz_{10.0};
  bool have_gt_{false}, ok_{false};
  double last_z_{0.0};
  agc_control::QosEventMonitor qos_monitor_;
  agc_control::SimClockGuard clock_guard_;
};

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<TargetTakeoffGuard>();
  rclcpp::spin(node);
  // 未达成 → 非零退出码，让 launch / 上层显式看到失败（不静默继续）。
  // 达成则 `shutdown` 前已置位 `ok_`；此处经成员读取（节点在 spin 结束后仍存活）。
  return node->passed() ? 0 : 1;
}
