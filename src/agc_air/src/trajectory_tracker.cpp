// trajectory_tracker —— 轨迹跟踪、安全修正及候选参考生成。
// 见 ADR-0004。

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <memory>
#include <random>
#include <string>

#include <unistd.h>

#include <builtin_interfaces/msg/time.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <pluginlib/class_loader.hpp>
#include <rclcpp/qos.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <agc_msgs/msg/target_track_array.hpp>
#include <agc_msgs/msg/air_control_permit.hpp>
#include <agc_msgs/msg/air_trajectory_command.hpp>

#include "agc_air/agc_lifecycle_node.hpp"
#include "agc_air/px4_conversions.hpp"
#include "agc_air/reference_msg.hpp"
#include "agc_air/safety_shield.hpp"

#include "agc_control/controller.hpp"
#include "agc_control/param_reader.hpp"
#include "agc_control/trajectory_generator.hpp"

using agc_air::AgcLifecycleNode;
using agc_air::SafetyShield;

namespace agc_air
{

class TrajectoryTracker : public AgcLifecycleNode
{
  using Permit = agc_msgs::msg::AirControlPermit;
  using Command = agc_msgs::msg::AirTrajectoryCommand;

public:
  explicit TrajectoryTracker(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : AgcLifecycleNode("trajectory_tracker", rclcpp::NodeOptions(options).use_clock_thread(false)),
    self_uid_(makeSelfUid()),
    traj_loader_("agc_control", "agc_control::TrajectoryGenerator"),
    ctrl_loader_("agc_control", "agc_control::Controller")
  {
  }

protected:
  /// ：进程实例唯一标识（getpid + 随机）——用于区分**同名重复节点**（竞争者检出）。
  static std::string makeSelfUid()
  {
    char buf[64];
    std::snprintf(buf, sizeof(buf), "tt-%ld-%08x",
      static_cast<long>(::getpid()), std::random_device{}());
    return std::string(buf);
  }

  CallbackReturn on_configure_impl() override
  {
    world_frame_ = declare_param_idempotent<std::string>("world_frame", "agc_world");
    traj_plugin_ = declare_param_idempotent<std::string>(
      "trajectory_plugin", "agc_control/HoverTrajectory");
    ctrl_plugin_ = declare_param_idempotent<std::string>("controller_plugin",
      "agc_control/LqrController");
    traj_ns_ = declare_param_idempotent<std::string>("trajectory_param_ns", "traj");
    ctrl_ns_ = declare_param_idempotent<std::string>("controller_param_ns", "ctrl");
    rate_hz_ = declare_param_idempotent<double>("setpoint_rate_hz", 50.0);
    ref_topic_ = declare_param_idempotent<std::string>("ref_topic", "/agc/air/ref");
    tracking_ref_topic_ =
      declare_param_idempotent<std::string>("tracking_ref_topic", "/agc/air/tracking_ref");
    hold_before_tracking_ = declare_param_idempotent<bool>("hold_before_tracking", false);
    target_topic_ = declare_param_idempotent<std::string>("target_topic", "/agc/targets");
    conflict_topic_ = declare_param_idempotent<std::string>("conflict_topic",
      "/agc/air/control_conflict");
    rl_offset_topic_ = declare_param_idempotent<std::string>("rl_offset_topic",
      "/agc/air/rl_offset");
    track_status_topic_ = declare_param_idempotent<std::string>(
      "tracking_status_topic", "/agc/air/tracking_status");
    own_name_ = declare_param_idempotent<std::string>("controller_name", "trajectory_tracker");
    tracking_ref_timeout_s_ = declare_param_idempotent<double>("tracking_ref_timeout_s", 0.5);
    // 目标门同时校验**源时间窗**与 **confidence**：两者都新鲜才放行。
    target_max_age_s_ = declare_param_idempotent<double>("target_max_age_s", 0.5);
    confidence_min_ = declare_param_idempotent<double>("confidence_min", 0.5);
    // RL 局部偏移的**寿命 / 生效窗口**与**能力限幅**（幅值上限）。
    rl_offset_timeout_s_ = declare_param_idempotent<double>("rl_offset_timeout_s", 0.5);
    rl_offset_max_m_ = declare_param_idempotent<double>("rl_offset_max_m", 2.0);
    conflict_persist_s_ = declare_param_idempotent<double>("conflict_persist_s", 1.0);
    // 控制许可 —— 竞争者 claim 消失清冲突阈值（s）；许可 claim/ack 话题（配套诊断，**非** ABI、**非**命令者）。
    conflict_clear_s_ = declare_param_idempotent<double>("conflict_clear_s", 2.0);
    control_permit_topic_ = declare_param_idempotent<std::string>(
      "control_permit_topic", "/agc/air/control_permit");
    max_yaw_rate_ = declare_param_idempotent<double>("max_yaw_rate", 2.0);
    // （P1 甲方案）：观测偏航模式——P1 自变量 α 的落地（配置文件 air.yaml，缺省行为不变）。
    // "velocity"（缺省）= 机头随速度方向（= 既有行为 / 非协同观测臂）；
    // "target" = 机头（固连前视相机）**对准目标**（= 空地协同观测臂）。
    observe_yaw_mode_ =
      declare_param_idempotent<std::string>("observe_yaw_mode", "velocity");
    // （P1 甲）：**指向信息来源**（仅 `observe_yaw_mode=target` 时创建订阅与使用）。
    // 如实标注：本段用**真值方位**（`/agc/gt/target_uav`）作**指向**信息 → 该臂 = **显式 oracle
    // 指向臂**（ADR-0022 允许「显式 oracle 臂」并须标注）；**测量**仍走真实感知通道
    // （噪声 / 丢包 / FOV 照常生效，不因指向而放宽）。
    // 为何不用 `/agc/targets`（融合航迹）：对准会依赖「相机已看见目标」→ **冷启动自锁**
    // （目标不在初始视场时两臂可见性同为 0，对不准 ⇒ 看不见 ⇒ 更对不准）。
    yaw_aim_gt_topic_ =
      declare_param_idempotent<std::string>("yaw_aim_gt_topic", "/agc/gt/target_uav");
    // （ADR-0009）：`observe_yaw_mode=track` —— **感知航迹指向**（非 oracle）。
    // 输入缝 = 既有 `/agc/targets`（`target_pos_` / `target_stamp_` / `target_confidence_`），
    // **不**创建 `/agc/gt/*` 指向订阅；与 `target` 分支的差别只在这里。
    // 无 fresh 航迹时执行**确定性偏航搜索**（三角波扫掠）以打破"先看见才能对准"的自锁；
    // 搜索**只改偏航**，不改平移参考 / 相位或高度基准（不受影响）。
    yaw_search_rate_dps_ =
      declare_param_idempotent<double>("yaw_search_rate_dps", 25.0);
    yaw_search_amplitude_deg_ =
      declare_param_idempotent<double>("yaw_search_amplitude_deg", 120.0);
    if (observe_yaw_mode_ == "target") {
      yaw_aim_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
        yaw_aim_gt_topic_, agc_control::controlCmdQoS(),
        [this](geometry_msgs::msg::PoseStamped::SharedPtr m) {
          yaw_aim_pos_ = agc_air::Vector3(
            m->pose.position.x, m->pose.position.y, m->pose.position.z);
          yaw_aim_stamp_ = sourceStamp(m->header.stamp);
          have_yaw_aim_ = true;
        },
        makeSubOptions(yaw_aim_gt_topic_));
      RCLCPP_WARN(get_logger(),
        "observe_yaw_mode=target：已启用 **oracle 指向**（真值方位 %s）——本臂须如实标注为 oracle 臂"
        "（ADR-0022）；测量仍走真实感知通道", yaw_aim_gt_topic_.c_str());
    }
    reset_phase_service_ = declare_param_idempotent<std::string>(
      "reset_phase_service", "/agc/air/reset_phase");

    const auto odom_topic = declare_param_idempotent<std::string>("odom_topic", "/agc/air/odom");
    odom_timeout_s_ = declare_param_idempotent<double>("odom_timeout_s", 0.5);
    agc_control::SubEventHooks odom_hooks;
    odom_hooks.on_upstream_lost = [this]() {have_odom_ = false;};
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      odom_topic, agc_control::sensorStreamQoS(),
      [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) {
        odom_ = *msg;
        odom_stamp_ = now();
        have_odom_ = true;
      }, qosMonitor().subOptions(odom_topic, rclcpp::SubscriptionOptions{}, std::move(odom_hooks)));

    shield_.configure_parameters(get_node_parameters_interface(), "safety");
    RCLCPP_INFO(get_logger(),
      "安全层：enforce=%d（0=只判定不执行）障碍余量=%.2f 目标余量=%.2f "
      "target_min_dist=%.1f 静态障碍 %zu 个",
      static_cast<int>(shield_.enabled()), shield_.obstacleMargin(), shield_.targetMargin(),
      shield_.targetMinDist(), shield_.obstacles().size());
    if (!shield_.enabled()) {
      RCLCPP_WARN(get_logger(),
        "执行开关关闭（safety.enabled=false）：只判定不执行——圆盘集 / 不可行 / 归因照常发布，"
        "参考不被改写。仅供算法评估，不可部署。");
    }

    // 加载插件（同一实现供 air / ground 共用；不复制）
    trajectory_ = traj_loader_.createSharedInstance(traj_plugin_);
    controller_ = ctrl_loader_.createSharedInstance(ctrl_plugin_);
    agc_control::NodeParamReader traj_params(get_node_parameters_interface(), traj_ns_);
    agc_control::NodeParamReader ctrl_params(get_node_parameters_interface(), ctrl_ns_);
    trajectory_->configure(traj_params);
    controller_->configure(ctrl_params);

    ref_pub_ = create_publisher<trajectory_msgs::msg::MultiDOFJointTrajectory>(
      ref_topic_, agc_control::controlCmdQoS(), makePubOptions(ref_topic_));
    conflict_pub_ = create_publisher<std_msgs::msg::Bool>(
      conflict_topic_, agc_control::stateLatchedQoS(), makePubOptions(conflict_topic_));
    // 配套诊断（参考来源 / 冻结 / 安全层介入 / offset 应用），**非**命令者 / 非 ABI。
    track_status_pub_ = create_publisher<std_msgs::msg::String>(
      track_status_topic_, agc_control::eventReliableQoS(), makePubOptions(track_status_topic_));
    permit_pub_ = create_publisher<Permit>(
      control_permit_topic_, agc_control::stateLatchedQoS(), makePubOptions(control_permit_topic_));
    permit_sub_ = create_subscription<Permit>(
      control_permit_topic_, agc_control::stateLatchedQoS(),
      [this](Permit::ConstSharedPtr m) {onPermit(*m);},
      makeSubOptions(control_permit_topic_));
    const auto command_topic = declare_param_idempotent<std::string>(
      "tracking_command_topic", "/agc/air/tracking_command");
    command_pub_ = create_publisher<Command>(
      command_topic, agc_control::controlCmdQoS(), makePubOptions(command_topic));

    // 相位复位触发：episode 起始把轨迹相位归零；供起始时序调用）
    reset_phase_srv_ = create_service<std_srvs::srv::Trigger>(
      reset_phase_service_,
      [this](
        const std::shared_ptr<std_srvs::srv::Trigger::Request>,
        std::shared_ptr<std_srvs::srv::Trigger::Response> res) {onResetPhase(res);});

    tracking_ref_sub_ =
      create_subscription<trajectory_msgs::msg::MultiDOFJointTrajectory>(
      tracking_ref_topic_, agc_control::controlCmdQoS(),
      [this](trajectory_msgs::msg::MultiDOFJointTrajectory::SharedPtr m) {
        tracking_ref_ = agc_air::fromMsg(*m);
        // 以**消息自身 header.stamp** 计参考年龄（不再以接收 now 覆盖 → 旧包重放不会"变新鲜"）。
        tracking_ref_stamp_ = sourceStamp(m->header.stamp);
        have_tracking_ref_ = true;
      },
      makeSubOptions(tracking_ref_topic_));

    target_sub_ = create_subscription<agc_msgs::msg::TargetTrackArray>(
      target_topic_, agc_control::controlCmdQoS(),
      [this](agc_msgs::msg::TargetTrackArray::SharedPtr m) {
        // 空数组 = **本拍无新观测**（感知侧门控 / 丢包），**不是**目标消失（ADR-0009）。
        // 修正，与 `standoff_follower` 同款：旧实现 `have_target_=false` 把
        // "没新数据"当成"目标丢了"，`drop_prob=0.1` 下每 ~10 拍就误判一次 → `targetFresh`
        // 假阴性 → `acquired_` 分支进入 hold。保持上一有效航迹，由年龄（`target_max_age_s=0.5`）
        // 判定失效——那才是契约 的过期语义。
        if (m->tracks.empty()) {
          ++diag_empty_;
          return;
        }
        const auto & tr = m->tracks.front();
        const auto & pos = tr.pose.pose.position;
        target_pos_ = agc_air::Vector3(pos.x, pos.y, pos.z);
        target_confidence_ = tr.confidence;                 // 目标门并检 confidence（ADR-0016）
        target_stamp_ = sourceStamp(tr.header.stamp);      // 以源时间计目标年龄（ADR-0016）
        have_target_ = true;
      },
      makeSubOptions(target_topic_));

    rl_offset_sub_ = create_subscription<geometry_msgs::msg::Vector3Stamped>(
      rl_offset_topic_, agc_control::controlCmdQoS(),
      [this](geometry_msgs::msg::Vector3Stamped::SharedPtr m) {
        rl_offset_ = agc_air::Vector3(m->vector.x, m->vector.y, m->vector.z);
        // 记录偏移**源时间**（寿命 / 生效窗口判据）。
        rl_offset_stamp_ = sourceStamp(m->header.stamp);
        have_rl_offset_ = true;
      },
      makeSubOptions(rl_offset_topic_));

    RCLCPP_INFO(get_logger(), "trajectory_tracker 就绪：轨迹 %s + 控制器 %s",
      traj_plugin_.c_str(), ctrl_plugin_.c_str());
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_activate_impl() override
  {
    ref_pub_->on_activate();
    conflict_pub_->on_activate();
    command_pub_->on_activate();
    track_status_pub_->on_activate();
    permit_pub_->on_activate();

    have_control_ = false;
    last_yaw_ = 0.0;
    // 新 episode 起点重置"已获模式"与冻结状态。
    acquired_ = false;
    frozen_ = false;
    last_good_ref_ = agc_control::Reference();
    resetAuthorityState();
    publishConflict(false);   // 发布初值，便于观测（冲突置位时再翻转）

    timer_ = create_timer(
      std::chrono::duration<double>(1.0 / rate_hz_), [this]() {tick();});
    trackSimTimer(timer_);
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_deactivate_impl() override
  {
    if (timer_) {timer_->cancel();}
    timer_.reset();
    if (ref_pub_) {ref_pub_->on_deactivate();}
    if (conflict_pub_) {conflict_pub_->on_deactivate();}
    if (command_pub_) {command_pub_->on_deactivate();}
    if (track_status_pub_) {track_status_pub_->on_deactivate();}
    if (permit_pub_) {permit_pub_->on_deactivate();}
    // 停发即重置授权 / 冲突 / 竞争者与 claim（重启不残留旧权威，见 ADR-0010）。
    resetAuthorityState();
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_cleanup_impl() override
  {
    timer_.reset();
    tracking_ref_sub_.reset();
    target_sub_.reset();
    odom_sub_.reset();
    have_odom_ = false;
    rl_offset_sub_.reset();
    ref_pub_.reset();
    conflict_pub_.reset();
    command_pub_.reset();
    track_status_pub_.reset();
    permit_pub_.reset();
    permit_sub_.reset();
    reset_phase_srv_.reset();
    trajectory_.reset();
    controller_.reset();
    resetAuthorityState();   // 完整清理并重置授权 / 冲突 / 竞争者与 claim（ADR-0010）
    authorized_epoch_ = 0;
    tracking_enabled_ = false;
    return CallbackReturn::SUCCESS;
  }

  void on_clock_jump(const agc_control::ClockJumpEvent & ev) override
  {
    if (!ev.backward) {return;}
    have_odom_ = false;
    have_tracking_ref_ = false;
    have_target_ = false;
    have_rl_offset_ = false;
    have_yaw_aim_ = false;
    tracking_ref_stamp_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
    target_stamp_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
    rl_offset_stamp_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
    yaw_aim_stamp_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
    t0_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
    conflict_ = false;
    competing_ = false;
    competitor_uid_.clear();
    competing_first_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
    competing_last_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
    frozen_ = false;
    if (controller_) {controller_->reset();}
  }

private:
  bool odomValid()
  {
    const double age = (now() - odom_stamp_).seconds();
    return have_odom_ && age >= 0.0 && age < odom_timeout_s_;
  }

  static geometry_msgs::msg::Vector3 vectorMsg(const Vector3 & value)
  {
    geometry_msgs::msg::Vector3 msg;
    msg.x = value.x();
    msg.y = value.y();
    msg.z = value.z();
    return msg;
  }

  /// /agc/air/odom 的 twist 为**机体系 FLU**（nav_msgs 约定）→ 还原世界 ENU 速度
  static agc_air::Vector3 worldVelFromOdom(const nav_msgs::msg::Odometry & o)
  {
    const agc_air::Quaternion q(o.pose.pose.orientation.w, o.pose.pose.orientation.x,
      o.pose.pose.orientation.y, o.pose.pose.orientation.z);
    return agc_air::bodyFluToEnu(q, agc_air::Vector3(
      o.twist.twist.linear.x, o.twist.twist.linear.y, o.twist.twist.linear.z));
  }

  /// ：以**消息自身 header.stamp**（源时间）为准；未设源时间（全 0）则退回接收 now
  /// （兼容未置 stamp 的发布者，且不把接收时刻当作源时刻）。
  rclcpp::Time sourceStamp(const builtin_interfaces::msg::Time & stamp) const
  {
    if (stamp.sec == 0 && stamp.nanosec == 0) {return now();}
    return rclcpp::Time(stamp, RCL_ROS_TIME);
  }

  /// ：参考新鲜度以**源时间**计（旧 ref 重放 → 源 stamp 为过去 → 过期即拒）。
  bool trackingRefFresh(const rclcpp::Time & tick_time) const
  {
    if (!have_tracking_ref_) {return false;}
    const double age = (tick_time - tracking_ref_stamp_).seconds();
    return age >= 0.0 && age < tracking_ref_timeout_s_;
  }

  /// （ADR-0009）：`track` 模式的指向新鲜门。
  /// 复用本拍感知航迹新鲜度，并排除非有限坐标。
  bool track_aim_fresh(bool target_fresh) const
  {
    return target_fresh && std::isfinite(target_pos_.x()) && std::isfinite(target_pos_.y());
  }

  /// ：目标新鲜度 = **源时间窗内** **且** `confidence >= confidence_min`（对齐契约）。
  bool targetFresh(const rclcpp::Time & tick_time) const
  {
    if (!have_target_) {return false;}
    const double age = (tick_time - target_stamp_).seconds();
    return age >= 0.0 && age < target_max_age_s_ && target_confidence_ >= confidence_min_;
  }

  /// （P1 甲）：**指向源**（真值方位）新鲜度——仅 `observe_yaw_mode=target` 时使用；
  /// 复用 `target_max_age_s_` 作年龄界（与契约 目标窗口同量级），超龄即**不指向**（不凭陈旧方位转机头）。
  bool yawAimFresh(const rclcpp::Time & tick_time) const
  {
    if (!have_yaw_aim_) {return false;}
    const double age = (tick_time - yaw_aim_stamp_).seconds();
    return age >= 0.0 && age < target_max_age_s_;
  }

  /// ：RL offset 的**寿命 / 生效窗口**（源时间 + 超时归零）。
  bool rlOffsetFresh(const rclcpp::Time & tick_time) const
  {
    if (!have_rl_offset_) {return false;}
    const double age = (tick_time - rl_offset_stamp_).seconds();
    return age >= 0.0 && age < rl_offset_timeout_s_;
  }

  void tick()
  {
    if (!odomValid()) {return;}

    const auto & odom = odom_;
    agc_control::State state;
    state.pos = agc_air::Vector3(odom.pose.pose.position.x, odom.pose.pose.position.y,
        odom.pose.pose.position.z);   // 世界 ENU（px4_adapter 已含 EKF 原点平移）
    state.vel = worldVelFromOdom(odom);   // 机体系 FLU → 世界 ENU（ADR-0007）

    is_authorized_ = tracking_enabled_;

    // ② 冲突裁决：显式竞争者 claim 持续 > conflict_persist_s_ → conflict_；消失 ≥ conflict_clear_s → 清。
    updateConflict();

    // ③ 控制许可 = 授权 **且** 无冲突。**先于任何 setpoint 决策**（check 静态核验顺序）。
    const bool permit = is_authorized_ && !conflict_;

    // ④ 发布者计数：**仅作告警**（含静默 publisher / DDS 发现延迟；**不**单独决定权威）。
    writers_warn_ = count_publishers("/fmu/in/trajectory_setpoint");

    // ⑤ 冲突 / 许可状态可观测（control_conflict）——冲突置位（若有）**先于**任何 setpoint 发布。
    publishConflict(conflict_);

    // ⑥ 仅在被授权且无冲突时接管（在有效接管点重置相位， 语义：接管即 t=0）。
    if (permit && !have_control_) {
      trajectory_->reset(state);
      controller_->reset();
      t0_ = now();   // 新一集起点（接管 = 新许可生效点，ADR-0010）。
      // 高度基准（ADR-0007，唯一世界高度语义 = 世界 ENU z）：状态已是世界 ENU（px4_adapter 含 EKF
      // 原点平移），此处 z_offset 是**层高基准**选择（轨迹 h=2.5 m 相对接管时刻机体高度）——
      // **非**世界原点代偿；对外 base_ref 与该 effective **同一基准**（发布带同一 z_offset_）。
      z_offset_ = state.pos.z() - trajectory_->sample(0.0).pos.z();
      have_control_ = true;
      // 新一集起点——重置"已获模式" / 冻结 / 最后有效参考。
      frozen_ = false;
      acquired_ = false;
      last_good_ref_ = agc_control::Reference();
      last_yaw_ = agc_air::yawFromQuaternion(
        agc_air::Quaternion(odom.pose.pose.orientation.w, odom.pose.pose.orientation.x,
        odom.pose.pose.orientation.y, odom.pose.pose.orientation.z));
      // （ADR-0009）：搜索相位基准 = 接管瞬间机头（**不是**真值方位）。
      // 同接管点重置日志锁，保证新一集的"搜索生效 / 指向生效"各记一次。
      search_center_yaw_ = last_yaw_;
      track_aim_logged_ = false;
      track_search_logged_ = false;
      RCLCPP_INFO(get_logger(), "接管控制权（唯一授权）：期望轨迹 %s", trajectory_->name().c_str());
    }

    if (have_control_ && t0_.nanoseconds() == 0) {
      t0_ = now();
    }
    const double t = have_control_ ? std::max(0.0, (now() - t0_).seconds()) : 0.0;
    const agc_control::Reference base_ref = trajectory_->sample(t);

    // ⑦ 始终发布基础参考（对外话题，——**非** setpoint（不构成命令者）。
    // （ADR-0007）：对外 `base_ref` 与生效 `effective` 须**同一世界高度基准**——发布前对**副本**
    // 加 `z_offset_`（层高基准），使公开 base_ref 的 z 与 effective 一致（**不**静默不同）；
    // **不**改动下游使用的 `base_ref`（下游 / effective 仍按世界 ENU 轨迹原高 + 同一 z_offset）。
    if (ref_pub_ && ref_pub_->is_activated()) {
      agc_control::Reference base_ref_out = base_ref;
      base_ref_out.pos.z() += z_offset_;
      ref_pub_->publish(agc_air::toMsg(base_ref_out, world_frame_, now()));
    }

    const auto freshness_time = now();
    // ⑧ 无许可 → relinquish（**已定义安全状态**）：置位后**本拍不发** OCM / setpoint（复用 hold
    // 内部状态：冲突期已置 frozen_=true）→ PX4 自身 failsafe 保持/降落。
    if (!permit) {
      if (have_control_) {
        have_control_ = false;
        RCLCPP_WARN(get_logger(),
          "控制许可撤销（authorized=%d conflict=%d）→ relinquish（本拍停发 setpoint，ADR-0010）",
          static_cast<int>(is_authorized_), static_cast<int>(conflict_));
      }
      publishClaim(permit);
      publishTrackStatus(freshness_time, permit, "no_permit", false, false, false, false,
        false, false, "", "",
        0, 0, 0, 0.0, false);
      return;   // **本拍不发 OCM / setpoint**（不继续争夺）
    }

    // ⑨ 许可路径：参考 / 目标新鲜度（以**源 header.stamp**计，目标门并检 confidence）。
    const bool ref_fresh = trackingRefFresh(freshness_time);
    const bool tgt_fresh = targetFresh(freshness_time);

    // ADR-0016：首次采用有效参考即建立跟踪，失效时保持最后有效参考。
    agc_control::Reference effective;
    const char * source = "base";
    if (ref_fresh && tgt_fresh) {
      acquired_ = true;
      frozen_ = false;
      last_good_ref_ = tracking_ref_;
      effective = tracking_ref_;
      source = "tracking";
    } else if (acquired_ || hold_before_tracking_) {
      if (!frozen_) {
        frozen_ = true;
        if (acquired_) {
          RCLCPP_WARN(get_logger(),
            "已获目标后参考 / 目标失效（ref_fresh=%d tgt_fresh=%d）→ 显式 hold（不回落预设轨迹）",
            static_cast<int>(ref_fresh), static_cast<int>(tgt_fresh));
        } else {
          last_good_ref_.pos = state.pos;
          last_good_ref_.pos.z() -= z_offset_;
        }
      }
      effective = last_good_ref_;
      effective.vel = agc_air::Vector3::Zero();
      effective.acc = agc_air::Vector3::Zero();
      source = "hold";
    } else {
      frozen_ = false;
      effective = base_ref;
      source = "base";
    }

    // RL 局部偏移：**仅正常跟踪模式**生效（hold / 基础模式不叠加）；寿命 / 生效窗口 + 能力限幅。
    bool offset_applied = false;
    bool offset_clamped = false;
    if (std::string(source) == "tracking" && rlOffsetFresh(freshness_time)) {
      agc_air::Vector3 off = rl_offset_;
      const double n = off.norm();
      if (rl_offset_max_m_ > 0.0 && n > rl_offset_max_m_) {
        off *= rl_offset_max_m_ / n;
        offset_clamped = true;
      }
      effective.pos += off;
      offset_applied = true;
    }

    // 高度基准对齐（见接管处说明）
    effective.pos.z() += z_offset_;

    // 联合安全屏障（+）：联合约束复检（障碍 + 目标间距**同时**）+ 扫掠复检
    // + **显式不可行路径**（无可行参考 → hold / 逃逸）； 记录安全层是否介入。
    // ADR-0010「垂直门控」：传入**垂直速度**——门控用 `z − v_z⁺·τ` 判定，下降穿越顶面
    // 之前圆盘即复活（不需要状态机 / 滞回）。
    const agc_air::SafetyResult shield_res =
      shield_.apply(effective, state.pos, state.vel, target_pos_, tgt_fresh);
    effective = shield_res.ref;
    const bool shield_active = shield_res.modified;
    const bool shield_infeasible = shield_res.infeasible;

    // LQR → 世界系加速度指令
    const agc_air::Vector3 acc = controller_->computeAcceleration(state, effective);

    // 偏航：默认**随速度方向**（限速率，零速时保持）；`observe_yaw_mode == "target"` 时
    // **对准目标** —— P1（甲方案）自变量 α 的落地：空地协同观测 = 令机体**固连前视相机**
    // 持续对准目标（反之机头随速度 → 目标常被甩出 ±50° 视场 → 观测间歇）。
    // 目标须过**指向源新鲜门** `yawAimFresh`（真值方位，年龄 ≤ `target_max_age_s_`）；
    // 不过门则**退回随速度**（不凭陈旧方位转机头）。
    double yaw = last_yaw_;
    double desired_yaw = std::numeric_limits<double>::quiet_NaN();
    const bool aim_fresh = yawAimFresh(freshness_time);
    // （ADR-0009）：`track` 模式的指向源是**感知航迹**（`/agc/targets`），不是真值。
    // 与 `target` 分支互斥：本分支**不读** `yaw_aim_pos_`（那是 GT），只用 `target_pos_`。
    if (observe_yaw_mode_ == "track" && track_aim_fresh(tgt_fresh)) {
      const double dx = target_pos_.x() - state.pos.x();
      const double dy = target_pos_.y() - state.pos.y();
      // 非有限值保护：NaN/Inf 航迹不得进入 atan2（否则偏航被污染）。
      if (std::isfinite(dx) && std::isfinite(dy) && std::hypot(dx, dy) > 1e-3) {
        desired_yaw = std::atan2(dy, dx);
        if (!track_aim_logged_) {
          track_aim_logged_ = true;
          RCLCPP_INFO(get_logger(),
            "track 臂**指向生效**：desired_yaw=%.1f°（感知航迹到位、age+confidence 门通过；"
            "未使用 /agc/gt）", desired_yaw * 180.0 / M_PI);
        }
      }
    } else if (observe_yaw_mode_ == "track") {
      // 无 fresh 航迹 → **确定性搜索**（ADR-0009）。
      // 形态：以 `yaw_search_rate_dps_` **匀速**扫过 ±`yaw_search_amplitude_deg_` 的扇区，
      // 到边界折返（三角波）。相对正弦的好处：角速度恒定、覆盖均匀、可预测——
      // 同一接管相位必然得到同一朝向（可复现），且**不用真值播种**。
      // 只输出**偏航**，平移由 `effective` 照常给出 → 平移参考 / 高度基准完全不变。
      const double elapsed_s = have_control_ ? std::max(0.0, (now() - t0_).seconds()) : 0.0;
      const double amp = yaw_search_amplitude_deg_ * M_PI / 180.0;
      const double rate = std::max(yaw_search_rate_dps_, 1e-3) * M_PI / 180.0;
      const double span = 2.0 * amp;
      // 三角波：把一个完整的"扫出去 + 扫回来"周期归一化后折叠到 [0, span]。
      const double full_period = (span > 1e-6) ? (span / rate) * 2.0 : 1.0;
      double u = std::fmod(elapsed_s, full_period) * rate;      // 已扫过的角距
      if (u > span) {u = 2.0 * span - u;}               // 折返
      const double offset = -amp + u;                   // [-amp, +amp]
      // 基准朝向取接管时的机头（`search_center_yaw_`），绕它摆动。
      desired_yaw = search_center_yaw_ + offset;
      if (!track_search_logged_) {
        track_search_logged_ = true;
        RCLCPP_INFO(get_logger(),
          "track 臂**冷启动搜索**：无 fresh 航迹 → 匀速扫掠 amp=±%.0f° rate=%.0f°/s"
          "（只改偏航，不改平移参考；不使用真值播种）",
          yaw_search_amplitude_deg_, yaw_search_rate_dps_);
      }
    }
    if (observe_yaw_mode_ == "target" && aim_fresh) {
      const double dx = yaw_aim_pos_.x() - state.pos.x();
      const double dy = yaw_aim_pos_.y() - state.pos.y();
      if (std::hypot(dx, dy) > 1e-3) {
        desired_yaw = std::atan2(dy, dx);
        if (!aim_used_logged_) {
          aim_used_logged_ = true;
          RCLCPP_WARN(get_logger(),
            "target 臂**指向生效**：desired_yaw=%.1f°（指向源到位，age 门通过）",
            desired_yaw * 180.0 / M_PI);
        }
      }
    } else if (observe_yaw_mode_ == "target" && !aim_skipped_logged_) {
      // 诊断（一次性）：指向分支**未生效**——区分「指向源未到 / 超龄」与「已到但几何退化」
      aim_skipped_logged_ = true;
      RCLCPP_WARN(get_logger(),
        "target 臂**指向未生效**：have_yaw_aim=%d aim_fresh=%d（源未到或超龄 → 退回随速度；"
        "本臂可见性将与 velocity 臂无差异）", static_cast<int>(have_yaw_aim_),
        static_cast<int>(aim_fresh));
    }
    if (!std::isfinite(desired_yaw)) {
      const double vh = std::hypot(effective.vel.x(), effective.vel.y());
      if (vh > 0.05) {desired_yaw = std::atan2(effective.vel.y(), effective.vel.x());}
    }
    if (std::isfinite(desired_yaw)) {
      const double max_step = max_yaw_rate_ / rate_hz_;
      double dyaw = desired_yaw - last_yaw_;
      while (dyaw > M_PI) {dyaw -= 2.0 * M_PI;}
      while (dyaw < -M_PI) {dyaw += 2.0 * M_PI;}
      yaw = last_yaw_ + std::clamp(dyaw, -max_step, max_step);
    }
    last_yaw_ = yaw;

    Command command;
    command.header.stamp = freshness_time;
    command.header.frame_id = world_frame_;
    command.schema_version = Command::VERSION;
    command.epoch_id = authorized_epoch_;
    command.instance_id = self_uid_;
    command.position.x = effective.pos.x();
    command.position.y = effective.pos.y();
    command.position.z = effective.pos.z();
    command.velocity = vectorMsg(effective.vel);
    command.acceleration = vectorMsg(acc);
    command.yaw = yaw;
    command_pub_->publish(command);

    // /：配套诊断（std_msgs/String，非 ABI、非命令者）——许可 / 冲突 / 参考来源 /
    // 安全层介入 / offset / 实际写入者与频率（claim 另发 control_permit）。
    publishClaim(permit);
    publishTrackStatus(freshness_time, permit, source, ref_fresh, tgt_fresh,
      offset_applied, offset_clamped,
      shield_active, shield_infeasible, shield_res.reason, shield_res.action,
      shield_res.rings_obstacles, shield_res.rings_gated_off, shield_res.rings_target,
      shield_res.gate_height_m, shield_res.enforced);
  }

  /// ：冲突裁决——判据为**显式竞争者 claim**（不同 uid 且 by==own_name），**非**发布者计数：
  /// 竞争者 claim 持续 > conflict_persist_s_ → conflict_=true（复用 hold：置 frozen_）；
  /// 竞争者 claim 停止刷新 ≥ conflict_clear_s_ → 视为消失 → 清 conflict_（若仍被授权则恢复）。
  void updateConflict()
  {
    const auto t = now();
    if (competing_ && (t - competing_last_).seconds() > conflict_clear_s_) {
      competing_ = false;   // 竞争者不再刷新 claim → 视为消失（**不**误报合法静默 publisher：其从不 claim）
      competitor_uid_.clear();
    }
    if (competing_) {
      if (!conflict_ && (t - competing_first_).seconds() > conflict_persist_s_) {
        conflict_ = true;
        frozen_ = true;   // 复用 hold 内部状态 = 已定义安全状态（ADR-0016）
        RCLCPP_WARN(get_logger(),
          "竞争者 claim（uid=%s）持续 > %.2fs → control_conflict（relinquish，ADR-0010）",
          competitor_uid_.c_str(), conflict_persist_s_);
      }
    } else if (conflict_ && (t - competing_last_).seconds() > conflict_clear_s_) {
      conflict_ = false;
      frozen_ = false;
      RCLCPP_WARN(get_logger(), "竞争者消失 ≥ %.2fs → 清 control_conflict（ADR-0010）", conflict_clear_s_);
    }
  }

  void onPermit(const Permit & msg)
  {
    if (msg.schema_version != Permit::VERSION || msg.controller != own_name_ ||
      msg.header.frame_id != world_frame_) {return;}
    if (msg.mode == Permit::TRACK || msg.mode == Permit::HOLD) {
      if (msg.epoch_id < authorized_epoch_) {return;}
      if (msg.epoch_id != authorized_epoch_) {
        resetAuthorityState();
        if (tracking_enabled_) {
          have_tracking_ref_ = false;
          have_target_ = false;
          have_rl_offset_ = false;
          have_yaw_aim_ = false;
        }
      }
      authorized_epoch_ = msg.epoch_id;
      tracking_enabled_ = msg.mode == Permit::TRACK;
      output_rate_hz_ = msg.setpoint_rate_hz;
      return;
    }
    if (msg.mode != Permit::CLAIM || msg.epoch_id != authorized_epoch_ ||
      msg.instance_id.empty() || msg.instance_id == self_uid_)
    {
      return;
    }
    const auto t = now();
    const double age = (t - sourceStamp(msg.header.stamp)).seconds();
    if (age < 0.0 || age > conflict_clear_s_) {return;}
    if (!competing_) {competing_first_ = t;}
    competing_ = true;
    competing_last_ = t;
    competitor_uid_ = msg.instance_id;
  }

  void publishClaim(bool permit)
  {
    if (!permit_pub_ || !permit_pub_->is_activated() || !tracking_enabled_) {return;}
    const auto t = now();
    const bool changed = !last_claim_valid_ || permit != last_claim_permitted_ ||
      conflict_ != last_claim_conflict_;
    const double age = (t - last_claim_time_).seconds();
    if (!changed && age >= 0.0 && age < 1.0) {return;}
    Permit msg;
    msg.header.stamp = t;
    msg.header.frame_id = world_frame_;
    msg.schema_version = Permit::VERSION;
    msg.epoch_id = authorized_epoch_;
    msg.mode = Permit::CLAIM;
    msg.controller = own_name_;
    msg.instance_id = self_uid_;
    msg.allowed = permit;
    msg.conflict = conflict_;
    msg.writers = writers_warn_;
    msg.setpoint_rate_hz = output_rate_hz_;
    permit_pub_->publish(msg);
    last_claim_valid_ = true;
    last_claim_permitted_ = permit;
    last_claim_conflict_ = conflict_;
    last_claim_time_ = t;
  }

  /// ：重置授权 / 冲突 / 竞争者与 claim 状态（on_activate / deactivate / cleanup / shutdown / error）。
  void resetAuthorityState()
  {
    is_authorized_ = false;
    conflict_ = false;
    competing_ = false;
    competitor_uid_.clear();
    frozen_ = false;   // 复用 hold 内部状态（ADR-0016）
    have_control_ = false;
    last_claim_valid_ = false;
    last_conflict_pub_valid_ = false;
  }

  /// ：`control_conflict`（std_msgs/Bool，transient_local + reliable）——对消费方可观测。
  /// **仅状态变化时发布**（避免 50 Hz 刷屏；transient_local 锁存最近值供晚订阅者回放）。
  void publishConflict(bool value)
  {
    if (last_conflict_pub_valid_ && value == last_conflict_pub_) {return;}
    if (!conflict_pub_ || !conflict_pub_->is_activated()) {return;}
    std_msgs::msg::Bool msg;
    msg.data = value;
    conflict_pub_->publish(msg);
    last_conflict_pub_ = value;
    last_conflict_pub_valid_ = true;
  }

  /// /：跟踪诊断（std_msgs/String JSON）——`source` 区分参考来源（base / tracking / hold）、
  /// **安全层必要修正**（`shield_active`）vs **offset 叠加**（`offset_applied` / `offset_clamped`）；
  /// 追加**显式不可行**诊断（`shield_infeasible` / `shield_reason` / `shield_action`）。
  /// 追加**控制许可 / 冲突 / 写者记账**（`permit` / `conflict` / `writers` / `sp_hz` / `uid` /
  /// `competitor_uid`）——既有字段**保持不变**（兼容 / 检查）。
  /// 追加**高度基准**诊断（`z_offset` / `height_datum`）：显式标注对外 base_ref 与 effective 的
  /// 同一世界高度基准（唯一世界高度语义 = 世界 ENU z），使差异**可辨**（见 ADR-0007）。
  /// ADR-0010「垂直门控」：追加 `shield_rings_obstacles` / `shield_rings_gated_off` /
  /// `shield_rings_target` / `shield_gate_height_m`——**归因可观测**：任何一次介入都能分辨
  /// 「障碍盘」还是「目标间距盘」，以及本拍有多少障碍圆盘被垂直门控移除。
  void publishTrackStatus(
    const rclcpp::Time & freshness_time, bool permit, const char * source,
    bool ref_fresh, bool tgt_fresh,
    bool offset_applied, bool offset_clamped, bool shield_active,
    bool shield_infeasible, const std::string & shield_reason,
    const std::string & shield_action, std::int32_t rings_obstacles, std::int32_t rings_gated_off,
    std::int32_t rings_target, double gate_height_m, bool shield_enforced)
  {
    if (!track_status_pub_ || !track_status_pub_->is_activated()) {return;}
    std_msgs::msg::String msg;
    // -1 denotes an input whose source stamp is unavailable.
    const auto ref_stamp_ns = have_tracking_ref_ ? tracking_ref_stamp_.nanoseconds() : -1;
    const auto target_stamp_ns = have_target_ ? target_stamp_.nanoseconds() : -1;
    char buf[1280];
    std::snprintf(buf, sizeof(buf),
      "{\"acquired\": %s, \"frozen\": %s, \"source\": \"%s\", \"ref_fresh\": %s, "
      "\"target_fresh\": %s, \"offset_applied\": %s, \"offset_clamped\": %s, "
      "\"shield_active\": %s, \"shield_infeasible\": %s, \"shield_reason\": \"%s\", "
      "\"shield_action\": \"%s\", \"permit\": %s, \"conflict\": %s, \"writers\": %zu, "
      "\"sp_hz\": %.1f, \"uid\": \"%s\", \"competitor_uid\": \"%s\", "
      "\"z_offset\": %.4f, \"height_datum\": \"%s\", \"empty_pubs\": %llu, "
      "\"shield_rings_obstacles\": %d, \"shield_rings_gated_off\": %d, "
      "\"shield_rings_target\": %d, \"shield_gate_height_m\": %.3f, "
      "\"shield_enforced\": %s, \"freshness_time_ns\": %lld, "
      "\"ref_stamp_ns\": %lld, \"target_stamp_ns\": %lld}",
      acquired_ ? "true" : "false", frozen_ ? "true" : "false", source,
      ref_fresh ? "true" : "false", tgt_fresh ? "true" : "false",
      offset_applied ? "true" : "false", offset_clamped ? "true" : "false",
      shield_active ? "true" : "false", shield_infeasible ? "true" : "false",
      shield_reason.c_str(), shield_action.c_str(),
      permit ? "true" : "false", conflict_ ? "true" : "false", writers_warn_,
      output_rate_hz_, self_uid_.c_str(),
      competitor_uid_.empty() ? "-" : competitor_uid_.c_str(),
      z_offset_, "world_enu",
      static_cast<unsigned long long>(diag_empty_),
      static_cast<int>(rings_obstacles), static_cast<int>(rings_gated_off),
      static_cast<int>(rings_target), gate_height_m, shield_enforced ? "true" : "false",
      static_cast<long long>(freshness_time.nanoseconds()), static_cast<long long>(ref_stamp_ns),
      static_cast<long long>(target_stamp_ns));
    msg.data = buf;
    track_status_pub_->publish(msg);
  }

  // 相位复位触发 —— 复用接管处同一套语义（trajectory_->reset(state); t0_=now）。
  // 有有效 odom 时以当前机体状态重置轨迹与高度基准；无 odom 时以零状态重置相位。
  void onResetPhase(const std::shared_ptr<std_srvs::srv::Trigger::Response> & res)
  {
    if (!trajectory_) {
      res->success = false;
      res->message = "trajectory_tracker 未 configure";
      return;
    }
    agc_control::State state;
    if (odomValid()) {
      const auto & odom = odom_;
      state.pos = agc_air::Vector3(
        odom.pose.pose.position.x, odom.pose.pose.position.y, odom.pose.pose.position.z);
      state.vel = worldVelFromOdom(odom);   // 机体系 FLU → 世界 ENU（ADR-0007）
      z_offset_ = state.pos.z() - trajectory_->sample(0.0).pos.z();
    }
    trajectory_->reset(state);
    if (controller_) {controller_->reset();}
    t0_ = now();  // 相位自 t=0 起算（契约 #hc-5）
    acquired_ = false;   // 相位复位即新一集起点，清"已获模式" / 冻结 / 最后有效参考（ADR-0016）。
    frozen_ = false;
    last_good_ref_ = agc_control::Reference();
    res->success = true;
    res->message = "phase reset: t0=0";
    // （ADR-0009）：相位复位必须**同时**重置航迹指向的搜索状态——
    // 否则上一集的搜索相位 / "已指向" 标记会被下一集复用（request 明令禁止）。
    search_center_yaw_ = last_yaw_;
    track_aim_logged_ = false;
    track_search_logged_ = false;
    RCLCPP_INFO(get_logger(), "相位复位（/agc/air/reset_phase）：轨迹相位 t0=0");
  }

  std::string world_frame_, traj_plugin_, ctrl_plugin_, traj_ns_, ctrl_ns_;
  std::string ref_topic_, tracking_ref_topic_, target_topic_, conflict_topic_;
  std::string rl_offset_topic_, own_name_, reset_phase_service_, track_status_topic_;
  std::string control_permit_topic_;   // 控制许可 claim/ack 话题（配套诊断，非 ABI；ADR-0010）
  std::string self_uid_;               // 进程实例唯一标识（区分同名重复节点；ADR-0010）
  double rate_hz_{50.0};
  double tracking_ref_timeout_s_{0.5};
  bool hold_before_tracking_{false};
  double target_max_age_s_{0.5};       // 目标源时间窗（超龄即失效）
  double confidence_min_{0.5};         // 目标 confidence 门槛（低于即失效）
  double rl_offset_timeout_s_{0.5};    // RL offset 寿命 / 生效窗口（ADR-0016）
  double rl_offset_max_m_{2.0};        // RL offset 能力限幅（幅值上限，m）
  double conflict_persist_s_{1.0};
  double conflict_clear_s_{2.0};       // 竞争者 claim 消失清冲突阈值（s；ADR-0010）
  double max_yaw_rate_{2.0};
  std::string observe_yaw_mode_{"velocity"};   // velocity（机头随速度）| target（对准目标）
  std::string yaw_aim_gt_topic_{"/agc/gt/target_uav"};   // 仅 target 臂使用（oracle 指向源）
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr yaw_aim_sub_;
  agc_air::Vector3 yaw_aim_pos_{agc_air::Vector3::Zero()};
  rclcpp::Time yaw_aim_stamp_{0, 0, RCL_ROS_TIME};
  bool have_yaw_aim_{false};
  bool aim_used_logged_{false}, aim_skipped_logged_{false};   // 一次性诊断

  pluginlib::ClassLoader<agc_control::TrajectoryGenerator> traj_loader_;
  pluginlib::ClassLoader<agc_control::Controller> ctrl_loader_;
  agc_control::TrajectoryGenerator::Ptr trajectory_;
  agc_control::Controller::Ptr controller_;
  SafetyShield shield_;

  nav_msgs::msg::Odometry odom_;
  rclcpp::Time odom_stamp_{0, 0, RCL_ROS_TIME};
  double odom_timeout_s_{0.5};
  bool have_odom_{false};
  rclcpp_lifecycle::LifecyclePublisher<trajectory_msgs::msg::MultiDOFJointTrajectory>::SharedPtr
    ref_pub_;
  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::Bool>::SharedPtr conflict_pub_;
  rclcpp_lifecycle::LifecyclePublisher<Command>::SharedPtr command_pub_;
  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::String>::SharedPtr track_status_pub_;
  rclcpp_lifecycle::LifecyclePublisher<Permit>::SharedPtr permit_pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_phase_srv_;

  rclcpp::Subscription<trajectory_msgs::msg::MultiDOFJointTrajectory>::SharedPtr tracking_ref_sub_;
  rclcpp::Subscription<agc_msgs::msg::TargetTrackArray>::SharedPtr target_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Vector3Stamped>::SharedPtr rl_offset_sub_;
  rclcpp::Subscription<Permit>::SharedPtr permit_sub_;
  rclcpp::TimerBase::SharedPtr timer_;

  agc_control::Reference tracking_ref_;
  rclcpp::Time tracking_ref_stamp_{0, 0, RCL_ROS_TIME};
  bool have_tracking_ref_{false};
  agc_air::Vector3 target_pos_{agc_air::Vector3::Zero()};

  // （ADR-0009）`observe_yaw_mode=track` 参数与状态。
  // 搜索相位基准 = 接管瞬间的机头朝向（`search_center_yaw_`），**不用真值播种**。
  double yaw_search_rate_dps_{25.0};
  double yaw_search_amplitude_deg_{120.0};
  double search_center_yaw_{0.0};
  bool track_aim_logged_{false};
  bool track_search_logged_{false};
  rclcpp::Time target_stamp_{0, 0, RCL_ROS_TIME};
  double target_confidence_{0.0};    // 目标门 confidence（ADR-0016）
  bool have_target_{false};
  // 诊断：空数组拍数（"本拍无新观测"，不是"目标丢失"）——不静默吞掉
  unsigned long long diag_empty_{0};
  agc_air::Vector3 rl_offset_{agc_air::Vector3::Zero()};
  rclcpp::Time rl_offset_stamp_{0, 0, RCL_ROS_TIME};   // RL offset 源时间（ADR-0016）
  bool have_rl_offset_{false};
  uint64_t authorized_epoch_{0};
  bool tracking_enabled_{false};
  double output_rate_hz_{0.0};

  // 已获模式 / 冻结 / 最后有效跟踪参考（供 hold 用）
  bool acquired_{false};
  bool frozen_{false};
  agc_control::Reference last_good_ref_;

  bool have_control_{false};
  double z_offset_{0.0};
  rclcpp::Time t0_{0, 0, RCL_ROS_TIME};
  double last_yaw_{0.0};
  // 控制许可状态
  bool conflict_{false};
  bool is_authorized_{false};
  bool competing_{false};                     // 观察到显式竞争者 claim（不同 uid 且 by==own_name）
  std::string competitor_uid_;                // 竞争者 uid（无则空）
  rclcpp::Time competing_first_{0, 0, RCL_ROS_TIME};   // 首次观察竞争者的时刻
  rclcpp::Time competing_last_{0, 0, RCL_ROS_TIME};    // 最近一次竞争者 claim 刷新的时刻
  std::size_t writers_warn_{0};               // setpoint 发布者计数（**仅告警**）
  bool last_claim_valid_{false};
  bool last_claim_permitted_{false};
  bool last_claim_conflict_{false};
  rclcpp::Time last_claim_time_{0, 0, RCL_ROS_TIME};
  bool last_conflict_pub_{false};             // 最近发布的 control_conflict 值
  bool last_conflict_pub_valid_{false};
};

}  // namespace agc_air

RCLCPP_COMPONENTS_REGISTER_NODE(agc_air::TrajectoryTracker)
