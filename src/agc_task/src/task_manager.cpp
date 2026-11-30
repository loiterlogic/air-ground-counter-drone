// task_manager —— 单线程事件驱动任务编排节点（Actor 模型）。
// 纯状态机与策略核位于 include/agc_task/{task_fsm,start_transaction,goal_pilot}.hpp（零 ROS 依赖）；
// 本文件仅承担 ROS 2 话题/服务/Action 适配，所有回调在 SingleThreadedExecutor 单线程串行执行。
// 见 ADR-0014、ADR-0020、ADR-0038。

#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <memory>
#include <random>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <agc_msgs/action/run_mission.hpp>
#include <agc_msgs/msg/agc_task_state.hpp>
#include <agc_msgs/msg/ground_goal_status.hpp>
#include <agc_msgs/msg/ground_odom_state.hpp>
#include <agc_msgs/msg/target_track_array.hpp>
#include <agc_msgs/srv/reset_scene.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "agc_control/qos_profiles.hpp"
#include "agc_control/sim_clock_guard.hpp"
#include "agc_task/core_replay_trace.hpp"
#include "agc_task/goal_pilot.hpp"
#include "agc_task/start_transaction.hpp"
#include "agc_task/task_fsm.hpp"

using Trigger = std_srvs::srv::Trigger;
using ResetScene = agc_msgs::srv::ResetScene;
using AgcTaskState = agc_msgs::msg::AgcTaskState;
using GroundOdomState = agc_msgs::msg::GroundOdomState;
using RunMission = agc_msgs::action::RunMission;
using GoalHandleRunMission = rclcpp_action::ServerGoalHandle<RunMission>;

class TaskManager : public rclcpp::Node
{
public:
  TaskManager()
  : Node("task_manager"),
    // wall_clock_ok: 进程级启动事务与 Action 反馈单调墙钟起点
    mono_origin_(std::chrono::steady_clock::now())
  {
    qos_monitor_.setLogger(get_logger());
    world_name_ = declare_parameter<std::string>("world_name", "agc_world");
    d_track_ = declare_parameter<double>("d_track_m", 3.0);
    t_dwell_ = declare_parameter<double>("t_dwell_s", 3.0);
    t_max_ = declare_parameter<double>("t_max_s", 120.0);
    confidence_min_ = declare_parameter<double>("confidence_min", 0.5);
    target_max_age_s_ = declare_parameter<double>("target_max_age_s", 0.5);
    odom_valid_max_age_s_ = declare_parameter<double>("odom_valid_max_age_s", 1.0);
    fsm_hz_ = declare_parameter<double>("fsm_hz", 10.0);
    tracking_milestone_is_terminal_ =
      declare_parameter<bool>("tracking_milestone_is_terminal", true);
    reset_call_timeout_s_ = declare_parameter<double>("reset_call_timeout_s", 8.0);
    car_odom_max_age_s_ = declare_parameter<double>("car_odom_max_age_s", 1.0);

    agc_task::GoalPilotConfig pilot_cfg;
    pilot_cfg.goal_x = declare_parameter<double>("goal_x", 4.0);
    pilot_cfg.goal_y = declare_parameter<double>("goal_y", 3.0);
    pilot_cfg.goal_follow_target = declare_parameter<bool>("goal_follow_target", false);
    pilot_cfg.goal_hold_valid_s = declare_parameter<double>("goal_hold_valid_s", 1.0);
    pilot_cfg.goal_predict_horizon_s = declare_parameter<double>("goal_predict_horizon_s", 1.5);
    pilot_cfg.goal_predict_max_speed_mps =
      declare_parameter<double>("goal_predict_max_speed_mps", 2.0);
    pilot_cfg.goal_pilot_step_m = declare_parameter<double>("goal_pilot_step_m", 1.0);
    pilot_.set_config(pilot_cfg);

    const auto cmd_topic = declare_parameter<std::string>("cmd_topic", "/agc/ground/cmd_vel");
    const auto state_topic = declare_parameter<std::string>("state_topic", "/agc/task/state");
    const auto goal_topic = declare_parameter<std::string>("goal_topic", "/agc/ground/goal");
    const auto goal_info_topic =
      declare_parameter<std::string>("goal_info_topic", "/agc/ground/goal_info");
    const auto target_topic = declare_parameter<std::string>("target_topic", "/agc/targets");
    const auto odom_state_topic =
      declare_parameter<std::string>("odom_state_topic", "/agc/ground/odom_state");
    const auto air_active_topic =
      declare_parameter<std::string>("air_active_controller_topic", "/agc/air/active_controller");
    const auto link_loss_confirm_topic =
      declare_parameter<std::string>("link_loss_confirm_topic", "/agc/task/link_loss_confirm");
    const auto epoch_topic =
      declare_parameter<std::string>("epoch_topic", "/agc/scenario/reset_epoch");
    const auto episode_topic =
      declare_parameter<std::string>("episode_topic", "/agc/task/episode");
    const auto dwell_event_topic =
      declare_parameter<std::string>("dwell_event_topic", "/agc/task/dwell_event");
    const auto air_conflict_topic =
      declare_parameter<std::string>("air_control_conflict_topic", "/agc/air/control_conflict");
    const auto retries_topic =
      declare_parameter<std::string>("reset_retries_topic", "/agc/task/reset_retries");
    const auto failed_topic =
      declare_parameter<std::string>("reset_failed_topic", "/agc/task/reset_failed");
    const auto mission_action_name =
      declare_parameter<std::string>("mission_action_name", "/agc/task/run_mission");

    reset_phase_service_ =
      declare_parameter<std::string>("reset_phase_service", "/agc/air/reset_phase");
    release_service_ =
      declare_parameter<std::string>("release_service", "/agc/air/release_control");
    air_odom_topic_ = declare_parameter<std::string>("air_odom_topic", "/agc/air/odom");
    air_hover_climb_m_ = declare_parameter<double>("air_hover_climb_m", 2.3);
    air_hover_timeout_s_ = declare_parameter<double>("air_hover_timeout_s", 45.0);
    air_present_ = declare_parameter<bool>("air_present", true);
    ground_controller_name_ =
      declare_parameter<std::string>("ground_controller_name", "agc_rl");
    scenario_ready_topic_ =
      declare_parameter<std::string>("scenario_ready_topic", "/agc/scenario/ready");
    scenario_ready_wait_s_ = declare_parameter<double>("scenario_ready_wait_s", 30.0);

    agc_task::StartTxConfig tx_cfg;
    tx_cfg.world_name = world_name_;
    tx_cfg.require_scenario_ready = !scenario_ready_topic_.empty();
    tx_cfg.scenario_ready_topic = scenario_ready_topic_;
    tx_cfg.scenario_ready_wait_s = scenario_ready_wait_s_;
    tx_cfg.service_wait_s = 2.0;
    tx_cfg.reset_call_timeout_s = reset_call_timeout_s_;
    tx_cfg.reset_max_attempts = 3;
    tx_cfg.epoch_wait_s = 0.5;
    tx_cfg.odom_valid_max_age_s = odom_valid_max_age_s_;
    tx_cfg.cmd_max_age_s = 0.5;
    tx_cfg.air_present = air_present_;
    tx_cfg.air_hover_climb_m = air_hover_climb_m_;
    tx_cfg.air_hover_timeout_s = air_hover_timeout_s_;
    start_tx_.set_config(tx_cfg);
    const auto core_trace = declare_parameter<std::string>("core_replay_trace_path", "");
    if (!core_trace.empty()) {
      try {
        core_trace_ = std::make_unique<agc_task::core_replay::CoreTrace>(core_trace, tx_cfg);
      } catch (const std::exception & e) {
        RCLCPP_WARN(get_logger(), "core replay trace disabled: %s", e.what());
      }
    }

    // ---- 订阅（单线程串行回调，无锁读写） ----
    cmd_sub_ = create_subscription<geometry_msgs::msg::TwistStamped>(
      cmd_topic, agc_control::controlCmdQoS(),
      [this](geometry_msgs::msg::TwistStamped::SharedPtr) {
        last_cmd_rx_ = now();
        have_cmd_ = true;
        if (start_tx_.active()) {pumpStartTransaction();}
      },
      qos_monitor_.subOptions(cmd_topic));
    target_sub_ = create_subscription<agc_msgs::msg::TargetTrackArray>(
      target_topic, agc_control::controlCmdQoS(),
      [this](agc_msgs::msg::TargetTrackArray::SharedPtr m) {
        // 空数组 = 本拍无新观测（非目标消失，见 ADR-0009 / ADR-0020）；保持上一有效航迹由年龄判过期。
        if (m->tracks.empty()) {
          ++diag_empty_;
          return;
        }
        const auto & t = m->tracks.front();
        have_target_ = true;
        target_id_ = t.target_id;
        target_x_ = t.pose.pose.position.x;
        target_y_ = t.pose.pose.position.y;
        target_conf_ = t.confidence;
        target_vx_ = t.twist.twist.linear.x;
        target_vy_ = t.twist.twist.linear.y;
        target_stamp_ = rclcpp::Time(t.header.stamp, RCL_ROS_TIME);
      },
      qos_monitor_.subOptions(target_topic));
    ground_odom_sub_ = create_subscription<GroundOdomState>(
      odom_state_topic, agc_control::controlCmdQoS(),
      [this](GroundOdomState::ConstSharedPtr m) {onGroundOdomState(*m);},
      qos_monitor_.subOptions(odom_state_topic));
    air_active_sub_ = create_subscription<std_msgs::msg::String>(
      air_active_topic, agc_control::stateLatchedQoS(),
      [this](std_msgs::msg::String::SharedPtr m) {
        air_controller_ = m->data;
        if (start_tx_.active()) {pumpStartTransaction();}
      },
      qos_monitor_.subOptions(air_active_topic));
    const auto hover_ready_topic = declare_parameter<std::string>(
      "hover_ready_epoch_topic", "/agc/air/hover_ready_epoch");
    hover_ready_sub_ = create_subscription<std_msgs::msg::Int32>(
      hover_ready_topic, agc_control::stateLatchedQoS(),
      [this](std_msgs::msg::Int32::ConstSharedPtr m) {
        hover_ready_epoch_ = m->data;
        last_hover_ready_rx_ = now();
        if (start_tx_.active()) {pumpStartTransaction();}
      }, qos_monitor_.subOptions(hover_ready_topic));
    air_conflict_sub_ = create_subscription<std_msgs::msg::Bool>(
      air_conflict_topic, agc_control::stateLatchedQoS(),
      [this](std_msgs::msg::Bool::SharedPtr m) {
        if (m->data != air_control_conflict_) {
          air_control_conflict_ = m->data;
          RCLCPP_WARN(
            get_logger(),
            "空中控制冲突 control_conflict=%s（只读记录，不改任务状态机；ADR-0010）",
            air_control_conflict_ ? "true" : "false");
        }
      },
      qos_monitor_.subOptions(air_conflict_topic));
    air_odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      air_odom_topic_, agc_control::sensorStreamQoS(),
      [this](nav_msgs::msg::Odometry::SharedPtr m) {
        air_z_ = m->pose.pose.position.z;
        have_air_odom_ = std::isfinite(air_z_);
        last_air_odom_rx_ = now();
        if (have_air_odom_ && !air_ground_reference_locked_ && air_z_ < air_z_min_) {
          air_z_min_ = air_z_;
        }
        if (start_tx_.active()) {pumpStartTransaction();}
      },
      qos_monitor_.subOptions(air_odom_topic_));
    link_loss_sub_ = create_subscription<std_msgs::msg::String>(
      link_loss_confirm_topic, agc_control::eventReliableQoS(),
      [this](std_msgs::msg::String::SharedPtr m) {
        const std::string & d = m->data;
        if (d == "LINK_LOSS_RTL" || d == "LINK_LOSS_LAND" ||
          d == "LINK_LOSS_HOLD" || d == "LINK_LOSS_LOST")
        {
          if (episode_epoch_ < 0) {return;}
          link_loss_reason_ = d;
          link_loss_rx_ = now();
        }
      },
      qos_monitor_.subOptions(link_loss_confirm_topic));
    epoch_sub_ = create_subscription<std_msgs::msg::Int32>(
      epoch_topic, agc_control::stateLatchedQoS(),
      [this](std_msgs::msg::Int32::SharedPtr m) {
        if (m->data <= current_epoch_) {return;}
        current_epoch_ = m->data;
        have_car_ = have_odom_valid_ = false;
        if (start_tx_.active()) {pumpStartTransaction();}
      },
      qos_monitor_.subOptions(epoch_topic));
    if (!scenario_ready_topic_.empty()) {
      scenario_ready_sub_ = create_subscription<std_msgs::msg::Bool>(
        scenario_ready_topic_, agc_control::stateLatchedQoS(),
        [this](std_msgs::msg::Bool::SharedPtr m) {
          scenario_ready_ = m->data;
          have_scenario_ready_ = true;
          scenario_ready_rx_ = now();
          if (start_tx_.active()) {pumpStartTransaction();}
        },
        qos_monitor_.subOptions(scenario_ready_topic_));
    }

    // ---- 发布器 ----
    state_pub_ = create_publisher<AgcTaskState>(
      state_topic, agc_control::stateLatchedQoS(), qos_monitor_.pubOptions(state_topic));
    goal_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(
      goal_topic, agc_control::controlCmdQoS(), qos_monitor_.pubOptions(goal_topic));
    goal_info_pub_ = create_publisher<agc_msgs::msg::GroundGoalStatus>(
      goal_info_topic, agc_control::stateLatchedQoS(), qos_monitor_.pubOptions(goal_info_topic));
    episode_pub_ = create_publisher<std_msgs::msg::Int32>(
      episode_topic, agc_control::stateLatchedQoS(), qos_monitor_.pubOptions(episode_topic));
    dwell_pub_ = create_publisher<std_msgs::msg::String>(
      dwell_event_topic, agc_control::eventReliableQoS(),
      qos_monitor_.pubOptions(dwell_event_topic));
    reset_retries_pub_ = create_publisher<std_msgs::msg::Int32>(
      retries_topic, agc_control::stateLatchedQoS(), qos_monitor_.pubOptions(retries_topic));
    reset_failed_pub_ = create_publisher<std_msgs::msg::Bool>(
      failed_topic, agc_control::stateLatchedQoS(), qos_monitor_.pubOptions(failed_topic));

    // ---- 异步服务客户端（直接挂在本节点，无隐藏辅助节点） ----
    reset_client_ = create_client<ResetScene>("/agc/scenario/reset_transaction");
    reset_phase_client_ = create_client<Trigger>(reset_phase_service_);
    release_client_ = create_client<Trigger>(release_service_);

    // ---- 兼容 Trigger 服务（/agc/task/start 采用延迟应答，绝不阻塞执行器） ----
    start_srv_ = create_service<Trigger>(
      "/agc/task/start",
      [this](
        std::shared_ptr<rmw_request_id_t> req_header,
        std::shared_ptr<Trigger::Request>) {
        onStartDeferred(std::move(req_header));
      },
      rclcpp::ServicesQoS());
    abort_srv_ = create_service<Trigger>(
      "/agc/task/abort",
      std::bind(&TaskManager::onAbort, this, std::placeholders::_1, std::placeholders::_2),
      rclcpp::ServicesQoS());

    // ---- 原生 ROS 2 Action 服务器（分阶段 Feedback + 即时 Cancel） ----
    mission_action_server_ = rclcpp_action::create_server<RunMission>(
      this,
      mission_action_name,
      [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const RunMission::Goal> goal) {
        return handleMissionGoal(std::move(goal));
      },
      [this](const std::shared_ptr<GoalHandleRunMission> goal_handle) {
        return handleMissionCancel(goal_handle);
      },
      [this](const std::shared_ptr<GoalHandleRunMission> goal_handle) {
        handleMissionAccepted(goal_handle);
      });

    // ---- 定时器 ----
    // wall_clock_ok: 启动事务与 Action 取消驱动定时器（/clock 冻结或仿真暂停时仍须推进超时与即时取消）。
    tx_timer_ = create_wall_timer(
      std::chrono::milliseconds(20), std::bind(&TaskManager::onTxTimer, this));
    // 业务态定时器全部对齐 ROS 仿真时钟域，低 RTF / 高 RTF / 暂停下与物理仿真同频。
    state_timer_ = create_timer(
      std::chrono::milliseconds(1000), std::bind(&TaskManager::onStateTimer, this));
    pilot_timer_ = create_timer(
      std::chrono::milliseconds(100), std::bind(&TaskManager::updatePilot, this));
    goal_timer_ = create_timer(
      std::chrono::milliseconds(1000), std::bind(&TaskManager::publishGoal, this));
    fsm_timer_ = create_timer(
      std::chrono::duration<double>(1.0 / fsm_hz_), std::bind(&TaskManager::tickFsm, this));

    clock_guard_.attach(get_clock(), get_logger());
    clock_guard_.trackTimer(state_timer_);
    clock_guard_.trackTimer(pilot_timer_);
    clock_guard_.trackTimer(goal_timer_);
    clock_guard_.trackTimer(fsm_timer_);
    clock_guard_.onJump([this](const agc_control::ClockJumpEvent & ev) {
      if (ev.backward) {
        onClockBackwardJump();
      }
      if (ev.ros_time_activated) {
        publishState();
      }
    });
  }

private:
  struct PendingServiceCall
  {
    agc_task::ServiceTarget target{agc_task::ServiceTarget::None};
    uint64_t token{0};
    int64_t request_id{-1};
  };

  static const char * nameOf(uint8_t s)
  {
    switch (s) {
      case AgcTaskState::IDLE: return "IDLE";
      case AgcTaskState::AIR_SEARCH: return "AIR_SEARCH";
      case AgcTaskState::TARGET_ACQUIRED: return "TARGET_ACQUIRED";
      case AgcTaskState::GROUND_APPROACH: return "GROUND_APPROACH";
      case AgcTaskState::TRACKING_SUCCESS: return "TRACKING_SUCCESS";
      case AgcTaskState::MISSION_FAILED: return "MISSION_FAILED";
      case AgcTaskState::ABORTED: return "ABORTED";
      case AgcTaskState::CAPTURE_CONFIRMED: return "CAPTURE_CONFIRMED";
      case AgcTaskState::INFRA_FAILURE: return "INFRA_FAILURE";
      default: return "OTHER";
    }
  }

  static bool isActive(uint8_t s) {return agc_task::TaskFsm::is_active(s);}

  double monoSeconds() const
  {
    // wall_clock_ok: 启动事务看门狗与 Action 反馈节流墙钟
    return std::chrono::duration<double>(
      std::chrono::steady_clock::now() - mono_origin_).count();
  }

  void onGroundOdomState(const GroundOdomState & state)
  {
    if (state.schema_version != GroundOdomState::VERSION) {
      have_car_ = have_odom_valid_ = false;
      return;
    }
    if (current_epoch_ < 0 || state.epoch_id != current_epoch_) {return;}
    const auto & odom = state.odom;
    const auto & stamp = odom.header.stamp;
    const auto & position = odom.pose.pose.position;
    const auto received = now();
    have_odom_valid_ = true;
    last_odom_valid_rx_ = received;
    odom_valid_ = state.valid && odom.header.frame_id == world_name_ &&
      odom.child_frame_id == "car/base_link" && stamp.sec >= 0 && stamp.nanosec < 1000000000u &&
      (stamp.sec != 0 || stamp.nanosec != 0) &&
      std::isfinite(position.x) && std::isfinite(position.y);
    have_car_ = odom_valid_;
    if (have_car_) {
      car_odom_stamp_ = rclcpp::Time(stamp);
      car_x_ = position.x;
      car_y_ = position.y;
      last_car_odom_rx_ = received;
    }
    if (start_tx_.active()) {pumpStartTransaction();}
  }

  void onClockBackwardJump()
  {
    have_target_ = false;
    have_car_ = false;
    have_cmd_ = false;
    have_odom_valid_ = false;
    have_air_odom_ = false;
    hover_ready_epoch_ = -1;
    link_loss_reason_.clear();
    target_stamp_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
    last_valid_target_stamp_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
    last_car_odom_rx_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
    last_cmd_rx_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
    last_odom_valid_rx_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
    link_loss_rx_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
    pilot_.reset_episode();
    fsm_.reset_dwell();
    if (core_trace_) {core_trace_->task_event("task_reset_dwell");}
    if (isActive(state_)) {
      start_time_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
    }
  }

  rclcpp::Client<Trigger>::SharedPtr clientFor(agc_task::ServiceTarget target) const
  {
    switch (target) {
      case agc_task::ServiceTarget::AirResetPhase: return reset_phase_client_;
      case agc_task::ServiceTarget::AirReleaseControl: return release_client_;
      default: return nullptr;
    }
  }

  static const char * serviceLabel(agc_task::ServiceTarget target)
  {
    switch (target) {
      case agc_task::ServiceTarget::ScenarioReset: return "scenario/reset_transaction";
      case agc_task::ServiceTarget::AirResetPhase: return "air/reset_phase";
      case agc_task::ServiceTarget::AirReleaseControl: return "air/release_control";
      default: return "unknown";
    }
  }

  agc_task::StartTxSnapshot makeStartSnapshot() const
  {
    agc_task::StartTxSnapshot snap;
    snap.mono_s = monoSeconds();
    snap.sim_ns = now().nanoseconds();
    snap.have_scenario_ready = have_scenario_ready_;
    snap.scenario_ready = scenario_ready_;
    snap.current_epoch = current_epoch_;
    snap.reset_service_ready = reset_client_ && reset_client_->service_is_ready();
    snap.phase_service_ready = reset_phase_client_ && reset_phase_client_->service_is_ready();
    snap.release_service_ready = release_client_ && release_client_->service_is_ready();
    snap.have_odom_valid = have_odom_valid_;
    snap.odom_valid = odom_valid_;
    snap.last_odom_valid_rx_ns = last_odom_valid_rx_.nanoseconds();
    const double car_age = (snap.sim_ns - car_odom_stamp_.nanoseconds()) * 1e-9;
    snap.have_car = have_car_ && car_age >= 0.0 && car_age <= odom_valid_max_age_s_ &&
      car_odom_stamp_.nanoseconds() > start_tx_.reset_done_ns();
    snap.last_car_odom_rx_ns = last_car_odom_rx_.nanoseconds();
    snap.have_cmd = have_cmd_;
    snap.last_cmd_rx_ns = last_cmd_rx_.nanoseconds();
    const auto air_age = (snap.sim_ns - last_air_odom_rx_.nanoseconds()) * 1e-9;
    const auto ready_age = (snap.sim_ns - last_hover_ready_rx_.nanoseconds()) * 1e-9;
    // Only actual hover for this reset can authorize the start transaction. Keep
    // the existing pure-core snapshot semantics: this is usable hover odometry.
    snap.have_air_odom = have_air_odom_ && air_age >= 0.0 &&
      air_age <= odom_valid_max_age_s_ && air_controller_ == "takeoff_controller" &&
      hover_ready_epoch_ >= 0 && hover_ready_epoch_ == current_epoch_ &&
      ready_age >= 0.0 && ready_age <= odom_valid_max_age_s_;
    snap.air_z = air_z_;
    snap.air_z_min = air_z_min_;
    return snap;
  }

  void sendDeferredStartResponse(
    std::shared_ptr<rmw_request_id_t> req_header, bool ok, const std::string & message)
  {
    if (!req_header || !rclcpp::ok()) {return;}
    Trigger::Response resp;
    resp.success = ok;
    resp.message = message;
    try {
      start_srv_->send_response(*req_header, resp);
    } catch (const std::exception & e) {
      RCLCPP_WARN(get_logger(), "发送 /agc/task/start 延迟应答失败：%s", e.what());
    }
  }

  // ---- /agc/task/start 延迟应答入口（不阻塞执行器） ----
  void onStartDeferred(std::shared_ptr<rmw_request_id_t> req_header)
  {
    if (isActive(state_)) {
      RCLCPP_WARN(get_logger(), "start 拒绝：active 重入（state=%s），不尝试 reset", nameOf(state_));
      sendDeferredStartResponse(
        std::move(req_header), false,
        "start rejected: already_active state=" + std::string(nameOf(state_)));
      return;
    }
    if (start_tx_.active() || pending_start_req_header_ || active_goal_handle_) {
      const char * phase_str = agc_task::start_phase::name_of(start_tx_.phase());
      RCLCPP_WARN(get_logger(), "start 拒绝：已有启动/任务事务进行中（phase=%s）", phase_str);
      sendDeferredStartResponse(
        std::move(req_header), false,
        std::string("start rejected: transaction_in_progress phase=") + phase_str);
      return;
    }

    pending_start_req_header_ = std::move(req_header);
    if (start_tx_.config().require_scenario_ready) {
      logStartPhase(agc_task::start_phase::WAIT_SCENARIO_READY);
    }
    beginObservedStart();
  }

  // ---- /agc/task/abort 入口（支持即时取消进行中的启动事务或中止活跃任务） ----
  void onAbort(const std::shared_ptr<Trigger::Request>, std::shared_ptr<Trigger::Response> res)
  {
    if (isActive(state_)) {
      if (fsm_.dwell_active()) {interruptDwell(now(), "TASK_PAUSED");}
      enterTerminal(AgcTaskState::ABORTED, "abort");
      res->success = true;
      res->message = "aborted";
      return;
    }
    if (start_tx_.active()) {
      RCLCPP_INFO(
        get_logger(), "abort 取消进行中的启动事务（phase=%s；既有 state=%s 保持不变）",
        agc_task::start_phase::name_of(start_tx_.phase()), nameOf(state_));
      applyStartEffects(cancelObservedStart("start rejected: cancelled_by_abort"));
      res->success = true;
      res->message = "aborted: cancelled in-flight start transaction";
      return;
    }
    res->success = false;
    res->message = "abort rejected: not_active state=" + std::string(nameOf(state_));
    RCLCPP_WARN(get_logger(), "abort 拒绝：非 active（state=%s，已锁存）", nameOf(state_));
  }

  // ---- Action Server 回调（全单线程非阻塞，严禁起后台线程） ----
  rclcpp_action::GoalResponse handleMissionGoal(std::shared_ptr<const RunMission::Goal>)
  {
    if (isActive(state_) || start_tx_.active() || pending_start_req_header_ || active_goal_handle_) {
      RCLCPP_WARN(
        get_logger(), "RunMission 目标拒绝：已有任务或启动事务进行中（state=%s phase=%s）",
        nameOf(state_), agc_task::start_phase::name_of(start_tx_.phase()));
      return rclcpp_action::GoalResponse::REJECT;
    }
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  rclcpp_action::CancelResponse handleMissionCancel(
    const std::shared_ptr<GoalHandleRunMission> & goal_handle)
  {
    if (!active_goal_handle_ || goal_handle != active_goal_handle_) {
      return rclcpp_action::CancelResponse::REJECT;
    }
    RCLCPP_INFO(
      get_logger(), "RunMission 收到取消请求（state=%s phase=%s）",
      nameOf(state_), agc_task::start_phase::name_of(start_tx_.phase()));
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  void handleMissionAccepted(const std::shared_ptr<GoalHandleRunMission> & goal_handle)
  {
    active_goal_handle_ = goal_handle;
    active_goal_start_only_ = goal_handle->get_goal()->start_only;
    action_start_mono_s_ = monoSeconds();
    last_feedback_mono_s_ = 0.0;
    beginObservedStart();
  }

  void completeActionCancel()
  {
    auto goal = std::move(active_goal_handle_);
    active_goal_handle_.reset();
    if (!goal) {return;}

    if (start_tx_.active()) {
      auto fx = cancelObservedStart("mission canceled during startup");
      cancelPendingServiceIfNeeded(fx);
    } else if (isActive(state_)) {
      if (fsm_.dwell_active()) {interruptDwell(now(), "TASK_PAUSED");}
      enterTerminal(AgcTaskState::ABORTED, "abort", false);
    }

    if (!rclcpp::ok()) {return;}
    auto result = std::make_shared<RunMission::Result>();
    result->success = false;
    result->final_state = state_;
    result->final_state_name = nameOf(state_);
    result->reason_code = reason_;
    result->episode_epoch = episode_epoch_;
    result->message = "mission canceled";
    try {
      goal->canceled(result);
    } catch (const std::exception & e) {
      RCLCPP_WARN(get_logger(), "发送 RunMission canceled 结果失败：%s", e.what());
    }
  }

  void publishActionFeedback(uint8_t phase, const std::string & detail)
  {
    if (!active_goal_handle_ || !rclcpp::ok()) {return;}
    auto fb = std::make_shared<RunMission::Feedback>();
    fb->phase = phase;
    fb->phase_name = agc_task::start_phase::name_of(phase);
    fb->task_state = state_;
    fb->task_state_name = nameOf(state_);
    fb->episode_epoch = episode_epoch_;
    fb->reset_attempt = start_tx_.reset_attempt();
    fb->elapsed_s = std::max(0.0, monoSeconds() - action_start_mono_s_);
    fb->detail = detail;
    active_goal_handle_->publish_feedback(fb);
    last_feedback_mono_s_ = monoSeconds();
  }

  void finishActiveAction(
    bool succeeded,
    const std::string & reason_code,
    const std::string & evidence,
    const std::string & message)
  {
    auto goal = std::move(active_goal_handle_);
    active_goal_handle_.reset();
    if (!goal || !rclcpp::ok()) {return;}

    auto result = std::make_shared<RunMission::Result>();
    result->success = succeeded;
    result->final_state = state_;
    result->final_state_name = nameOf(state_);
    result->reason_code = reason_code;
    result->episode_epoch = episode_epoch_;
    result->evidence = evidence;
    result->message = message;
    try {
      if (goal->is_canceling()) {
        goal->canceled(result);
      } else if (succeeded) {
        goal->succeed(result);
      } else {
        goal->abort(result);
      }
    } catch (const std::exception & e) {
      RCLCPP_WARN(get_logger(), "发送 RunMission 终态结果失败：%s", e.what());
    }
  }

  // ---- 启动事务驱动与异步服务调用 ----
  void onTxTimer()
  {
    if (active_goal_handle_ && active_goal_handle_->is_canceling()) {
      completeActionCancel();
      return;
    }
    if (start_tx_.active()) {
      pumpStartTransaction();
    }
    if (active_goal_handle_ && (monoSeconds() - last_feedback_mono_s_) >= 0.5) {
      const uint8_t phase = start_tx_.active() ? start_tx_.phase() : agc_task::start_phase::ACTIVE;
      publishActionFeedback(phase, reason_);
    }
    // 当 /clock 暂停或尚未推进导致 state_timer_ 未触发时，以 1 Hz 墙钟兜底保活状态心跳。
    if ((monoSeconds() - last_state_pub_mono_s_) >= 1.0) {
      publishState();
    }
  }

  void beginObservedStart()
  {
    const auto snap = makeStartSnapshot();
    const auto fx = start_tx_.begin(snap);
    if (core_trace_) {core_trace_->start_event("start_begin", snap, fx);}
    applyStartEffects(fx);
  }

  agc_task::StartTxEffects cancelObservedStart(const std::string & message)
  {
    const auto fx = start_tx_.cancel(message);
    if (core_trace_) {core_trace_->start_cancel(message, fx);}
    return fx;
  }

  void pumpStartTransaction()
  {
    if (!start_tx_.active()) {return;}
    const auto snap = makeStartSnapshot();
    const auto fx = start_tx_.tick(snap);
    if (core_trace_) {core_trace_->start_event("start_tick", snap, fx);}
    applyStartEffects(fx);
  }

  void cancelPendingServiceIfNeeded(const agc_task::StartTxEffects & fx)
  {
    if (fx.cancel_service == agc_task::ServiceTarget::None) {return;}
    if (pending_call_.target == fx.cancel_service && pending_call_.token == fx.cancel_token) {
      if (pending_call_.target == agc_task::ServiceTarget::ScenarioReset) {
        reset_client_->remove_pending_request(pending_call_.request_id);
      } else if (auto cli = clientFor(pending_call_.target)) {
        cli->remove_pending_request(pending_call_.request_id);
      }
      RCLCPP_WARN(
        get_logger(), "%s 异步调用已超时/取消并清理待决请求", serviceLabel(fx.cancel_service));
      pending_call_ = PendingServiceCall{};
    }
  }

  void dispatchServiceCall(agc_task::ServiceTarget target, uint64_t token)
  {
    auto cli = clientFor(target);
    if (!cli) {return;}
    auto req = std::make_shared<Trigger::Request>();
    auto fri = cli->async_send_request(
      req,
      [this, token](rclcpp::Client<Trigger>::SharedFuture fut) {
        onServiceResponse(token, fut);
      });
    pending_call_.target = target;
    pending_call_.token = token;
    pending_call_.request_id = fri.request_id;
  }

  void dispatchReset(uint64_t token, uint64_t sequence)
  {
    auto req = std::make_shared<ResetScene::Request>();
    req->request_id = reset_client_id_ + std::to_string(sequence);
    const auto future = reset_client_->async_send_request(
      req, [this, token, id = req->request_id](rclcpp::Client<ResetScene>::SharedFuture fut) {
        auto status = agc_task::ServiceCallStatus::Indeterminate;
        agc_task::ResetCommit commit;
        try {
          const auto resp = fut.get();
          if (resp && resp->request_id == id) {
            if (!resp->success) {
              status = agc_task::ServiceCallStatus::Failed;
            } else if (resp->committed_at.sec >= 0 && resp->committed_at.nanosec < 1000000000u) {
              commit = {resp->committed_epoch, rclcpp::Time(resp->committed_at).nanoseconds()};
              status = agc_task::ServiceCallStatus::Ok;
            }
          }
        } catch (const std::exception & e) {
          RCLCPP_WARN(get_logger(), "复位回执异常：%s", e.what());
        }
        applyServiceResult(token, status, commit);
      });
    pending_call_ = {agc_task::ServiceTarget::ScenarioReset, token, future.request_id};
  }

  void onServiceResponse(uint64_t token, rclcpp::Client<Trigger>::SharedFuture fut)
  {
    agc_task::ServiceCallStatus status = agc_task::ServiceCallStatus::Failed;
    try {
      const auto resp = fut.get();
      status = (resp && resp->success)
        ? agc_task::ServiceCallStatus::Ok
        : agc_task::ServiceCallStatus::Failed;
    } catch (const std::exception & e) {
      RCLCPP_WARN(get_logger(), "异步服务应答异常：%s", e.what());
      status = agc_task::ServiceCallStatus::Indeterminate;
    }
    applyServiceResult(token, status);
  }

  void applyServiceResult(
    uint64_t token, agc_task::ServiceCallStatus status, agc_task::ResetCommit commit = {})
  {
    if (pending_call_.token == token) {
      pending_call_ = PendingServiceCall{};
    }
    const auto snap = makeStartSnapshot();
    const auto fx = start_tx_.on_service_result(token, status, snap, commit);
    if (core_trace_) {core_trace_->start_service(token, status, snap, fx, commit);}
    applyStartEffects(fx);
  }

  void logStartPhase(uint8_t phase)
  {
    // wall_clock_ok: timestamp of an observational log, never a transaction input.
    const auto wall_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::system_clock::now().time_since_epoch()).count();
    // wall_clock_ok: correlate observations across processes, not a control deadline.
    const auto mono_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
    RCLCPP_INFO(
      get_logger(), "startup_phase=%s wall_unix_ns=%lld mono_ns=%lld sim_ns=%lld",
      agc_task::start_phase::name_of(phase), static_cast<long long>(wall_ns),
      static_cast<long long>(mono_ns), static_cast<long long>(now().nanoseconds()));
  }

  void applyStartEffects(const agc_task::StartTxEffects & fx)
  {
    cancelPendingServiceIfNeeded(fx);

    if (fx.publish_reset_stats) {
      reset_retries_ = fx.reset_retries;
      reset_failed_ = fx.reset_failed;
      publishResetStats();
    }
    if (fx.publish_episode) {
      episode_epoch_ = fx.episode_epoch;
      std_msgs::msg::Int32 ep;
      ep.data = episode_epoch_;
      episode_pub_->publish(ep);
    }
    if (fx.phase_changed && pending_start_req_header_) {
      // The pure transaction can enter and leave these phases on the same snapshot.
      if (fx.publish_episode) {logStartPhase(agc_task::start_phase::WAITING_EPOCH);}
      if (fx.phase == agc_task::start_phase::RELEASING_CONTROL) {
        logStartPhase(agc_task::start_phase::WAITING_AIR_HOVER);
      }
      if (fx.phase != agc_task::start_phase::WAIT_SCENARIO_READY) {logStartPhase(fx.phase);}
    }
    if (fx.phase_changed) {
      if (fx.phase == agc_task::start_phase::WAITING_GATES && !air_present_) {
        RCLCPP_INFO(
          get_logger(), "air_present=false（声明无空中域）：跳过相位复位门禁（契约 #hc-5 不适用）");
      }
      publishActionFeedback(fx.phase, agc_task::start_phase::name_of(fx.phase));
    }
    if (fx.call_service == agc_task::ServiceTarget::ScenarioReset) {
      dispatchReset(fx.request_token, fx.reset_request_sequence);
    } else if (fx.call_service != agc_task::ServiceTarget::None) {
      if (fx.call_service == agc_task::ServiceTarget::AirReleaseControl) {
        air_ground_reference_locked_ = true;
      }
      dispatchServiceCall(fx.call_service, fx.request_token);
    }
    if (fx.finished) {
      onStartTransactionFinished(fx);
    }
  }

  void onStartTransactionFinished(const agc_task::StartTxEffects & fx)
  {
    auto req_header = std::move(pending_start_req_header_);
    pending_start_req_header_.reset();

    switch (fx.outcome) {
      case agc_task::StartTxOutcome::Succeeded:
        if (air_present_) {
          RCLCPP_INFO(
            get_logger(),
            "空中控制权交接：已触发 %s（takeoff_controller → trajectory_tracker）",
            release_service_.c_str());
        }
        start_time_ = now();
        fsm_.reset_episode();
        if (core_trace_) {core_trace_->task_event("task_reset_episode");}
        pilot_.reset_episode();
        last_dwell_segment_s_ = 0.0;
        dwell_valid_total_s_ = 0.0;
        latched_state_ = 0xFF;
        latched_epoch_ = -1;
        link_loss_reason_.clear();
        link_loss_rx_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
        setState(AgcTaskState::AIR_SEARCH, "ok");
        RCLCPP_INFO(get_logger(), "起始门禁证据(通过): %s", fx.evidence.c_str());
        RCLCPP_INFO(get_logger(), "start OK -> AIR_SEARCH");
        if (req_header) {logStartPhase(agc_task::start_phase::ACTIVE);}
        sendDeferredStartResponse(std::move(req_header), true, fx.message);
        if (active_goal_handle_) {
          publishActionFeedback(agc_task::start_phase::ACTIVE, "AIR_SEARCH");
          if (active_goal_start_only_) {
            finishActiveAction(true, "ok", fx.evidence, fx.message);
          }
        }
        break;

      case agc_task::StartTxOutcome::InfraFailure:
        if (!fx.evidence.empty()) {
          RCLCPP_INFO(
            get_logger(), "起始门禁证据(失败=%s): %s",
            fx.reason_code.c_str(), fx.evidence.c_str());
        }
        RCLCPP_WARN(get_logger(), "start rejected: %s", fx.reason_code.c_str());
        enterTerminal(AgcTaskState::INFRA_FAILURE, fx.reason_code, false);
        sendDeferredStartResponse(std::move(req_header), false, fx.message);
        finishActiveAction(false, fx.reason_code, fx.evidence, fx.message);
        break;

      case agc_task::StartTxOutcome::Indeterminate:
      case agc_task::StartTxOutcome::Rejected:
        if (fx.message.find("scenario_not_ready") != std::string::npos) {
          RCLCPP_WARN(
            get_logger(), "start 拒绝：scenario_not_ready（%s；state 保持 %s）",
            fx.message.c_str(), nameOf(state_));
        } else {
          RCLCPP_WARN(
            get_logger(), "start 拒绝/非确定性：%s（state 保持 %s）",
            fx.message.c_str(), nameOf(state_));
        }
        sendDeferredStartResponse(std::move(req_header), false, fx.message);
        finishActiveAction(false, reason_, fx.evidence, fx.message);
        break;

      case agc_task::StartTxOutcome::Canceled:
        sendDeferredStartResponse(std::move(req_header), false, fx.message);
        finishActiveAction(false, reason_, fx.evidence, fx.message);
        break;

      default:
        break;
    }
  }

  // ---- 状态机终态锁存与事件发布 ----
  void enterTerminal(uint8_t s, const std::string & reason, bool notify_action = true)
  {
    latched_state_ = s;
    latched_epoch_ = episode_epoch_;
    setState(s, reason);
    if (notify_action && active_goal_handle_) {
      const bool ok =
        (s == AgcTaskState::TRACKING_SUCCESS || s == AgcTaskState::CAPTURE_CONFIRMED);
      finishActiveAction(
        ok, reason, "",
        std::string("terminal: ") + nameOf(s) + " (" + reason + ")");
    }
  }

  void publishDwellEvent(const std::string & kind, const std::string & reason, double seg)
  {
    char buf[256];
    if (kind == "DWELL_START") {
      std::snprintf(
        buf, sizeof(buf), "DWELL_START ep=%d target=%s",
        episode_epoch_, fsm_.dwell_target_id().c_str());
    } else {
      std::snprintf(
        buf, sizeof(buf), "DWELL_INTERRUPT ep=%d reason=%s seg=%.3f total=%.3f",
        episode_epoch_, reason.c_str(), seg, dwell_valid_total_s_);
    }
    std_msgs::msg::String m;
    m.data = buf;
    dwell_pub_->publish(m);
  }

  void interruptDwell(const rclcpp::Time & t, const std::string & reason)
  {
    if (!fsm_.dwell_active()) {return;}
    const double seg = t.seconds() - fsm_.dwell_segment_start_s();
    last_dwell_segment_s_ = seg;
    dwell_valid_total_s_ += seg;
    publishDwellEvent("DWELL_INTERRUPT", reason, seg);
    fsm_.reset_dwell();
    if (core_trace_) {core_trace_->task_event("task_reset_dwell");}
  }

  void onStateTimer()
  {
    publishState();
    if (isActive(state_)) {
      double age = NAN;
      const bool fresh = targetFresh(age);
      const bool age_ok = have_target_ && std::isfinite(age) && age >= 0.0 &&
        age <= target_max_age_s_;
      const bool conf_ok = target_conf_ >= confidence_min_;
      RCLCPP_INFO(
        get_logger(),
        "目标门诊断：state=%s have=%d age=%.3f/%.3f age_ok=%d conf=%.3f/%.3f conf_ok=%d "
        "fresh=%d 空数组=%llu",
        nameOf(state_), static_cast<int>(have_target_), age, target_max_age_s_,
        static_cast<int>(age_ok), static_cast<double>(target_conf_), confidence_min_,
        static_cast<int>(conf_ok), static_cast<int>(fresh),
        static_cast<unsigned long long>(diag_empty_));
    }
  }

  void publishResetStats()
  {
    std_msgs::msg::Int32 r;
    r.data = reset_retries_;
    reset_retries_pub_->publish(r);
    std_msgs::msg::Bool f;
    f.data = reset_failed_;
    reset_failed_pub_->publish(f);
  }

  void setState(uint8_t s, const std::string & reason)
  {
    state_ = s;
    reason_ = reason;
    fsm_.force_state(s);
    if (core_trace_) {core_trace_->task_force(s);}
    publishState();
    if (active_goal_handle_ && isActive(s)) {
      publishActionFeedback(agc_task::start_phase::ACTIVE, reason);
    }
  }

  bool targetFresh(double & age_out) const
  {
    if (!have_target_) {return false;}
    age_out = (now() - target_stamp_).seconds();
    return age_out >= 0.0 && age_out <= target_max_age_s_ && target_conf_ >= confidence_min_;
  }

  agc_task::TaskFsmInputs buildFsmInputs(const rclcpp::Time & t) const
  {
    agc_task::TaskFsmInputs in;
    in.now_s = t.seconds();
    in.start_s = start_time_.seconds();
    in.t_max_s = t_max_;

    double age = NAN;
    in.fresh = targetFresh(age);
    in.have_target = have_target_;
    in.target_conf = target_conf_;
    in.confidence_min = confidence_min_;
    in.current_epoch = current_epoch_;
    in.target_id = target_id_;
    in.target_x = target_x_;
    in.target_y = target_y_;

    const double car_age = (t - car_odom_stamp_).seconds();
    in.have_car = have_car_ && car_age >= 0.0;
    in.car_age_s = in.have_car
      ? car_age
      : std::numeric_limits<double>::infinity();
    in.car_x = car_x_;
    in.car_y = car_y_;

    in.have_cmd = have_cmd_;
    in.cmd_age_s = have_cmd_
      ? (t - last_cmd_rx_).seconds()
      : std::numeric_limits<double>::infinity();
    in.cmd_fresh_s = 0.5;

    in.d_track_m = d_track_;
    in.t_dwell_s = t_dwell_;
    in.car_odom_max_age_s = car_odom_max_age_s_;
    in.tracking_milestone_is_terminal = tracking_milestone_is_terminal_;

    in.link_loss_reason = link_loss_reason_;
    in.link_loss_rx_s = link_loss_rx_.seconds();
    return in;
  }

  void applyFsmDecision(const agc_task::TaskFsmDecision & d)
  {
    if (d.dwell_interrupted) {
      last_dwell_segment_s_ = d.dwell_segment_s;
      dwell_valid_total_s_ += d.dwell_segment_s;
      publishDwellEvent("DWELL_INTERRUPT", d.dwell_interrupt_reason, d.dwell_segment_s);
    }
    if (d.dwell_started) {
      publishDwellEvent("DWELL_START", "", 0.0);
    }
    if (d.state_changed) {
      if (d.terminal) {
        enterTerminal(d.next_state, d.reason);
      } else {
        setState(d.next_state, d.reason);
      }
    }
  }

  void tickFsm()
  {
    if (active_goal_handle_ && active_goal_handle_->is_canceling()) {
      completeActionCancel();
      return;
    }
    if (!isActive(state_)) {return;}
    const auto t = now();
    if (start_time_.nanoseconds() == 0 && t.nanoseconds() > 0) {
      start_time_ = t;
    }
    const auto in = buildFsmInputs(t);
    const auto d = fsm_.step(in);
    if (core_trace_) {core_trace_->task_step(in, d);}
    applyFsmDecision(d);
  }

  void publishState()
  {
    last_state_pub_mono_s_ = monoSeconds();
    AgcTaskState msg;
    msg.header.stamp = now();
    msg.header.frame_id = "agc_world";
    msg.state = state_;
    msg.state_name = nameOf(state_);
    msg.reason_code = reason_;
    msg.air_controller = air_controller_.empty() ? "none" : air_controller_;
    msg.ground_controller =
      (state_ == AgcTaskState::GROUND_APPROACH || state_ == AgcTaskState::TRACKING_SUCCESS)
      ? ground_controller_name_
      : "none";
    msg.target_id = target_id_;
    double age = NAN;
    targetFresh(age);
    if (have_target_ && have_car_) {
      msg.target_xy_distance_m =
        static_cast<float>(std::hypot(target_x_ - car_x_, target_y_ - car_y_));
    } else {
      msg.target_xy_distance_m = std::nanf("");
    }
    msg.target_obs_age_s = std::isnan(age) ? std::nanf("") : static_cast<float>(age);
    msg.tracking_milestone_met = fsm_.tracking_milestone_met();
    state_pub_->publish(msg);
  }

  agc_task::GoalTargetObservation buildGoalObservation(const rclcpp::Time & tnow) const
  {
    agc_task::GoalTargetObservation obs;
    obs.now_s = tnow.seconds();
    double age = NAN;
    obs.target_fresh = targetFresh(age);
    obs.target_age_s = age;
    obs.target_id = target_id_;
    obs.target_x = target_x_;
    obs.target_y = target_y_;
    obs.target_vx = target_vx_;
    obs.target_vy = target_vy_;
    obs.target_stamp_s = target_stamp_.seconds();
    return obs;
  }

  void updatePilot()
  {
    pilot_.update_pilot(buildGoalObservation(now()));
  }

  void publishGoal()
  {
    using Status = agc_msgs::msg::GroundGoalStatus;
    using Reason = agc_task::GoalReason;
    const rclcpp::Time tnow = now();
    const auto obs = buildGoalObservation(tnow);
    const auto dec = pilot_.evaluate(obs);

    if (dec.reason == Reason::TargetFresh) {
      last_valid_target_stamp_ = target_stamp_;
    }

    Status info;
    info.header.frame_id = "agc_world";
    info.header.stamp = tnow;
    info.epoch_id = current_epoch_;
    info.schema_version = Status::VERSION;
    info.valid = dec.valid;
    info.target_age_s = dec.age_s;
    info.revision = dec.rev;
    info.target_id = dec.target_id;
    switch (dec.reason) {
      case Reason::TargetLost: info.reason = Status::TARGET_LOST; break;
      case Reason::FixedGoal: info.reason = Status::FIXED_GOAL; break;
      case Reason::TargetFresh: info.reason = Status::TARGET_FRESH; break;
      case Reason::HoldLastValid: info.reason = Status::HOLD_LAST_VALID; break;
      case Reason::Expired: info.reason = Status::EXPIRED; break;
    }
    if (dec.reason == Reason::FixedGoal) {
      info.source_stamp = tnow;
    } else if (dec.reason != Reason::TargetLost) {
      info.source_stamp = last_valid_target_stamp_;
    }

    if (dec.valid) {
      geometry_msgs::msg::PoseStamped goal;
      goal.header.frame_id = info.header.frame_id;
      goal.header.stamp = info.source_stamp;
      goal.pose.orientation.w = 1.0;
      goal.pose.position.x = dec.x;
      goal.pose.position.y = dec.y;
      goal_pub_->publish(goal);
    }

    goal_info_pub_->publish(info);
  }

  // ---- 配置 ----
  // wall_clock_ok: 启动事务看门狗与状态兜底心跳单调墙钟起点
  std::chrono::steady_clock::time_point mono_origin_;
  double last_state_pub_mono_s_{-1.0};
  std::string world_name_, reset_phase_service_, ground_controller_name_;
  std::string release_service_, air_odom_topic_, scenario_ready_topic_;
  double air_hover_climb_m_{2.3};
  double air_hover_timeout_s_{45.0};
  double d_track_{3.0}, t_dwell_{3.0}, t_max_{120.0}, confidence_min_{0.5}, target_max_age_s_{0.5};
  double odom_valid_max_age_s_{1.0};
  double fsm_hz_{10.0};
  double reset_call_timeout_s_{8.0};
  double car_odom_max_age_s_{1.0};
  double scenario_ready_wait_s_{30.0};
  bool air_present_{true};
  bool tracking_milestone_is_terminal_{true};

  // ---- 纯核心状态对象 ----
  agc_task::TaskFsm fsm_;
  agc_task::StartTransaction start_tx_;
  std::unique_ptr<agc_task::core_replay::CoreTrace> core_trace_;
  agc_task::GoalPilot pilot_;

  // ---- 任务与观测缓存（单线程串行读写） ----
  uint8_t state_{AgcTaskState::IDLE};
  uint8_t latched_state_{0xFF};
  int latched_epoch_{-1};
  std::string reason_;

  bool odom_valid_{false};
  bool have_odom_valid_{false};
  bool have_cmd_{false};
  rclcpp::Time last_odom_valid_rx_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_car_odom_rx_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_cmd_rx_{0, 0, RCL_ROS_TIME};
  rclcpp::Time start_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_valid_target_stamp_{0, 0, RCL_ROS_TIME};

  double last_dwell_segment_s_{0.0};
  double dwell_valid_total_s_{0.0};

  bool have_target_{false};
  unsigned long long diag_empty_{0};
  std::string target_id_;
  double target_x_{0.0}, target_y_{0.0};
  double target_vx_{0.0}, target_vy_{0.0};
  float target_conf_{0.0f};
  rclcpp::Time target_stamp_{0, 0, RCL_ROS_TIME};

  bool have_car_{false};
  rclcpp::Time car_odom_stamp_{0, 0, RCL_ROS_TIME};
  double car_x_{0.0}, car_y_{0.0};

  bool have_air_odom_{false};
  double air_z_{0.0};
  // Preserve the first takeoff's ground baseline; a later airborne drop is not a new datum.
  double air_z_min_{std::numeric_limits<double>::infinity()};
  bool air_ground_reference_locked_{false};
  rclcpp::Time last_air_odom_rx_{0, 0, RCL_ROS_TIME};
  int32_t hover_ready_epoch_{-1};
  rclcpp::Time last_hover_ready_rx_{0, 0, RCL_ROS_TIME};

  std::string air_controller_;
  bool air_control_conflict_{false};
  std::string link_loss_reason_;
  rclcpp::Time link_loss_rx_{0, 0, RCL_ROS_TIME};

  int current_epoch_{-1};
  int episode_epoch_{-1};
  int reset_retries_{0};
  bool reset_failed_{false};
  bool scenario_ready_{false};
  bool have_scenario_ready_{false};
  rclcpp::Time scenario_ready_rx_{0, 0, RCL_ROS_TIME};

  // ---- 进行中的异步请求 / 延迟应答 / Action 句柄 ----
  PendingServiceCall pending_call_;
  std::shared_ptr<rmw_request_id_t> pending_start_req_header_;
  std::shared_ptr<GoalHandleRunMission> active_goal_handle_;
  bool active_goal_start_only_{false};
  double action_start_mono_s_{0.0};
  double last_feedback_mono_s_{0.0};

  // ---- ROS 2 I/O 句柄 ----
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_sub_;
  rclcpp::Subscription<agc_msgs::msg::TargetTrackArray>::SharedPtr target_sub_;
  rclcpp::Subscription<GroundOdomState>::SharedPtr ground_odom_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr air_active_sub_, link_loss_sub_;
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr hover_ready_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr air_conflict_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr air_odom_sub_;
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr epoch_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr scenario_ready_sub_;

  rclcpp::Publisher<AgcTaskState>::SharedPtr state_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pub_;
  rclcpp::Publisher<agc_msgs::msg::GroundGoalStatus>::SharedPtr goal_info_pub_;
  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr episode_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr dwell_pub_;
  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr reset_retries_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr reset_failed_pub_;

  const std::string reset_client_id_ = [] {
      std::random_device random;
      std::string id;
      for (int i = 0; i < 4; ++i) {
        id += std::to_string(static_cast<uint32_t>(random())) + "-";
      }
      return id;
    }();
  rclcpp::Client<ResetScene>::SharedPtr reset_client_;
  rclcpp::Client<Trigger>::SharedPtr reset_phase_client_, release_client_;
  rclcpp::Service<Trigger>::SharedPtr start_srv_, abort_srv_;
  rclcpp_action::Server<RunMission>::SharedPtr mission_action_server_;
  rclcpp::TimerBase::SharedPtr tx_timer_, state_timer_, goal_timer_, fsm_timer_, pilot_timer_;
  agc_control::QosEventMonitor qos_monitor_;
  agc_control::SimClockGuard clock_guard_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<TaskManager>();
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
