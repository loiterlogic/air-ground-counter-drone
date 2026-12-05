// ground_safety_filter —— 地面安全层（自研，ADR-0045）。
// 唯一职责：把 `/agc/ground/cmd_vel_raw` 的**速度意图**按可停性判据裁剪或归零。

#include <algorithm>
#include <array>
#include <chrono>
#include <deque>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <agc_msgs/msg/ground_navigation_map.hpp>
#include "agc_ground/lidar_safety_filter.hpp"
#include <cmath>
#include <cstring>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/int32.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/create_timer_ros.hpp>
#include <tf2_ros/message_filter.hpp>
#include <tf2_ros/transform_listener.hpp>

#include <agc_msgs/msg/agc_task_state.hpp>
#include <agc_msgs/msg/ground_goal_status.hpp>
#include <agc_msgs/msg/ground_odom_state.hpp>
#include <agc_msgs/msg/ground_safety_status.hpp>

#include "agc_control/qos_profiles.hpp"
#include "agc_control/sim_clock_guard.hpp"
#include "agc_ground/ground_map_snapshot.hpp"
#include "agc_ground/safety_policy.hpp"
#include "agc_ground/safety_trace.hpp"

class GroundSafetyFilter : public rclcpp::Node
{
  using Navigation = agc_msgs::msg::GroundNavigationMap;
  using GroundOdomState = agc_msgs::msg::GroundOdomState;
  using Status = agc_msgs::msg::GroundSafetyStatus;
  using GroundSnapshot = agc_ground::GroundMapSnapshotView::Snapshot;
  // wall_clock_ok: realtime input-liveness watchdog; not an observation timestamp.
  using SteadyClock = std::chrono::steady_clock;
  using CloudFilter = tf2_ros::MessageFilter<sensor_msgs::msg::PointCloud2>;

public:
  GroundSafetyFilter()
  : Node("ground_safety_filter", rclcpp::NodeOptions().use_clock_thread(false)),
    qos_monitor_(get_logger())
  {
    const auto in_topic = declare_parameter<std::string>(
      "cmd_in_topic", "/agc/ground/cmd_vel_raw");
    const auto out_topic = declare_parameter<std::string>(
      "cmd_out_topic", "/agc/ground/cmd_vel");
    const auto map_topic = declare_parameter<std::string>("map_topic", "/agc/map");
    const auto odom_state_topic = declare_parameter<std::string>(
      "odom_state_topic", "/agc/ground/odom_state");
    const auto state_topic = declare_parameter<std::string>(
      "state_topic", "/agc/task/state");
    const auto status_topic = declare_parameter<std::string>(
      "status_topic", "/agc/ground/safety_status");
    expected_cmd_frame_ = declare_parameter<std::string>(
      "expected_cmd_frame", "car/base_link");
    expected_map_frame_ = declare_parameter<std::string>(
      "expected_map_frame", "agc_world");
    rate_hz_ = declare_parameter<double>("rate_hz", 20.0);
    const double hz = (std::isfinite(rate_hz_) && rate_hz_ > 1.0) ? rate_hz_ : 20.0;
    budget_ms_ = declare_parameter<double>("budget_ms", 20.0);
    // 步进式"整拍预算"：实际测量耗时会写进诊断；超过 budget_ms 记 BUDGET_EXCEEDED。
    // 这样"超预算"是一条**显式状态**，不是静默变慢。

    agc_ground::SafetyParams p;
    p.d_emergency = declare_parameter<double>("d_emergency", p.d_emergency);
    p.d_collision = declare_parameter<double>("d_collision", p.d_collision);
    p.d_safety = declare_parameter<double>("d_safety", p.d_safety);
    p.d_recover_slow = declare_parameter<double>("d_recover_slow", p.d_collision);
    p.d_recover_pass = declare_parameter<double>("d_recover_pass", p.d_safety + 0.5);
    p.recover_ticks = declare_parameter<int>("recover_ticks", p.recover_ticks);
    p.t_cmd_timeout = declare_parameter<double>("t_cmd_timeout", p.t_cmd_timeout);
    p.t_body_timeout = declare_parameter<double>("t_body_timeout", p.t_body_timeout);
    p.clock_skew_tolerance_s = declare_parameter<double>(
      "clock_skew_tolerance_s", p.clock_skew_tolerance_s);
    const auto step_mode = declare_parameter<std::string>("step_mode", "realtime");
    if (step_mode != "realtime" && step_mode != "lockstep_sync") {
      throw std::invalid_argument("invalid ground safety step_mode");
    }
    realtime_ = step_mode == "realtime";
    realtime_input_watchdog_s_ = declare_parameter<double>("realtime_input_watchdog_s", 0.35);
    if (!(realtime_input_watchdog_s_ > 0.0 && realtime_input_watchdog_s_ <= 0.4)) {
      throw std::invalid_argument("realtime_input_watchdog_s must be in (0, 0.4]");
    }
    p.t_map_timeout = declare_parameter<double>("t_map_timeout", p.t_map_timeout);
    p.t_permit_timeout = declare_parameter<double>("t_permit_timeout", p.t_permit_timeout);
    p.v_cap = declare_parameter<double>("v_cap", p.v_cap);
    p.w_cap = declare_parameter<double>("w_cap", p.w_cap);
    p.footprint_half_length = declare_parameter<double>(
      "footprint_half_length", p.footprint_half_length);
    p.footprint_half_width = declare_parameter<double>(
      "footprint_half_width", p.footprint_half_width);
    p.a_brake = declare_parameter<double>("a_brake", p.a_brake);
    p.t_react = declare_parameter<double>("t_react", p.t_react);
    p.cell_epsilon = declare_parameter<double>("cell_epsilon", p.cell_epsilon);
    p.slow_min_ratio = declare_parameter<double>("slow_min_ratio", p.slow_min_ratio);
    p.enforce_lateral_escape_floor = declare_parameter<bool>(
      "enforce_lateral_escape_floor", p.enforce_lateral_escape_floor);
    p.dynamic_stop_distance = declare_parameter<bool>(
      "dynamic_stop_distance", p.dynamic_stop_distance);
    p.d_stop_margin = declare_parameter<double>("d_stop_margin", p.d_stop_margin);
    p.lateral_reach_required_m = declare_parameter<double>(
      "lateral_reach_required_m", p.lateral_reach_required_m);
    p.lateral_window_s = declare_parameter<double>(
      "lateral_window_s", p.lateral_window_s);
    p.lateral_eff_ratio = declare_parameter<double>(
      "lateral_eff_ratio", p.lateral_eff_ratio);
    p.unknown_ratio_limit = declare_parameter<double>(
      "unknown_ratio_limit", p.unknown_ratio_limit);
    p.sweep_cell_limit = declare_parameter<int>("sweep_cell_limit", p.sweep_cell_limit);
    p.sweep_pose_samples = declare_parameter<int>(
      "sweep_pose_samples", p.sweep_pose_samples);
    p.enforce = declare_parameter<bool>("enforce", p.enforce);
    p.permit_require = declare_parameter<bool>("permit_require", p.permit_require);
    const auto permit_states = declare_parameter<std::vector<int64_t>>(
      "permit_states", {3, 4});   // GROUND_APPROACH / TRACKING_SUCCESS
    p.permit_states.clear();
    for (auto s : permit_states) {p.permit_states.push_back(static_cast<int>(s));}

    const auto lidar_topic = declare_parameter<std::string>("lidar_topic", "/agc/car_lidar/points");
    lidar_frame_ = declare_parameter<std::string>("lidar_frame", "agc_car/car/lidar_link/lidar3d");
    lidar_body_frame_ = declare_parameter<std::string>("lidar_body_frame", "car/base_link");
    for (const auto & frame : {lidar_frame_, lidar_body_frame_}) {
      if (frame.empty() || frame.front() == '/' || frame == "base_link") {
        throw std::invalid_argument("invalid safety lidar frame: " + frame);
      }
    }
    lidar_params_.half_length_m = p.footprint_half_length;
    lidar_params_.half_width_m = p.footprint_half_width;
    lidar_params_.h_min_m = declare_parameter<double>("lidar_h_min_m", 0.15);
    lidar_params_.h_top_m = declare_parameter<double>("lidar_h_top_m", 0.623);
    lidar_max_points_ = declare_parameter<int>("lidar_max_points", 5760);
    dual_config_.lidar_max_age_s = declare_parameter<double>("lidar_max_age_s", 0.3);
    dual_config_.lidar_memory_s = declare_parameter<double>("lidar_memory_s", 2.0);
    dual_config_.lidar_stale_cap_mps = declare_parameter<double>("v_max_lidar_degraded", 0.8);
    dual_config_.camera_stale_cap_mps = declare_parameter<double>("v_max_cam_degraded", 1.0);
    dual_config_.lidar_sweep_margin_m = declare_parameter<double>("lidar_sweep_margin_m", 0.10);
    dual_config_.lidar_voxel_size_m = declare_parameter<double>("lidar_voxel_size_m", 0.05);
    dual_config_.lidar_ray_clear_enabled = declare_parameter<bool>(
      "lidar_ray_clear_enabled", dual_config_.lidar_ray_clear_enabled);
    dual_config_.lidar_ray_clear_blind_min_m = declare_parameter<double>(
      "lidar_ray_clear_blind_min_m", dual_config_.lidar_ray_clear_blind_min_m);
    dual_config_.lidar_ray_clear_margin_m = declare_parameter<double>(
      "lidar_ray_clear_margin_m", dual_config_.lidar_ray_clear_margin_m);
    dual_config_.expect_overhead_source = declare_parameter<bool>(
      "expect_overhead_source", dual_config_.expect_overhead_source);
    dual_config_.expect_lidar_source = declare_parameter<bool>(
      "expect_lidar_source", dual_config_.expect_lidar_source);
    if (!dual_config_.expect_overhead_source && !dual_config_.expect_lidar_source) {
      throw std::invalid_argument("at least one map obstacle source must be expected");
    }
    const auto safety_mode_str = declare_parameter<std::string>(
      "safety_mode", agc_ground::toString(dual_config_.safety_mode));
    const auto parsed_safety_mode = agc_ground::parseSafetyMode(safety_mode_str);
    if (!parsed_safety_mode) {
      throw std::invalid_argument("invalid safety_mode: " + safety_mode_str);
    }
    dual_config_.safety_mode = *parsed_safety_mode;

    auto & envelope = dual_config_.braking_envelope;
    envelope.enabled = declare_parameter<bool>("braking_envelope_enabled", envelope.enabled);
    const auto envelope_mode_str = declare_parameter<std::string>(
      "braking_envelope_mode", agc_ground::toString(envelope.mode));
    const auto parsed_mode = agc_ground::parseBrakingEnvelopeMode(envelope_mode_str);
    if (!parsed_mode) {
      throw std::invalid_argument("invalid braking_envelope_mode: " + envelope_mode_str);
    }
    envelope.mode = *parsed_mode;
    envelope.period_s = declare_parameter<double>("braking_envelope_tick_bound_s", 1.0 / hz);
    envelope.margin_m = declare_parameter<double>("braking_envelope_margin_m", envelope.margin_m);
    envelope.obstacle_speed_mps = declare_parameter<double>(
      "braking_envelope_obstacle_speed_mps", envelope.obstacle_speed_mps);
    envelope.tracking_speed_error_mps = declare_parameter<double>(
      "braking_envelope_tracking_error_mps", envelope.tracking_speed_error_mps);
    envelope.rear_passive_clip = declare_parameter<bool>(
      "braking_envelope_rear_passive_clip", envelope.rear_passive_clip);

    auto & cbf = dual_config_.cbf;
    cbf.gamma = declare_parameter<double>("cbf_gamma", cbf.gamma);
    cbf.margin_m = declare_parameter<double>("cbf_margin_m", cbf.margin_m);
    cbf.lookahead_offset_m = declare_parameter<double>(
      "cbf_lookahead_offset_m", cbf.lookahead_offset_m);
    cbf.horizon_m = declare_parameter<double>("cbf_horizon_m", cbf.horizon_m);
    cbf.weight_v = declare_parameter<double>("cbf_weight_v", cbf.weight_v);
    cbf.weight_w = declare_parameter<double>("cbf_weight_w", cbf.weight_w);
    cbf.obstacle_speed_mps = declare_parameter<double>(
      "cbf_obstacle_speed_mps", cbf.obstacle_speed_mps);
    cbf.use_sensor_age = declare_parameter<bool>("cbf_use_sensor_age", cbf.use_sensor_age);
    cbf.treat_unknown_as_obstacle = declare_parameter<bool>(
      "cbf_treat_unknown_as_obstacle", cbf.treat_unknown_as_obstacle);
    cbf.accel_limit_mps2 = declare_parameter<double>("cbf_accel_limit_mps2", cbf.accel_limit_mps2);
    cbf.period_s = 1.0 / hz;

    if ((dual_config_.safety_mode == agc_ground::SafetyMode::kFixed ||
      dual_config_.safety_mode == agc_ground::SafetyMode::kCbfQp) && envelope.enabled)
    {
      throw std::invalid_argument(
        "conflicting safety_mode=" + safety_mode_str + " with braking_envelope_enabled=true");
    }
    if (dual_config_.safety_mode == agc_ground::SafetyMode::kEnvelopeIsotropic) {
      envelope.enabled = true;
      envelope.mode = agc_ground::BrakingEnvelopeMode::kIsotropic;
    } else if (dual_config_.safety_mode == agc_ground::SafetyMode::kEnvelopeDirectional) {
      envelope.enabled = true;
      envelope.mode = agc_ground::BrakingEnvelopeMode::kDirectional;
    }

    const auto effective_mode = agc_ground::effectiveSafetyMode(dual_config_);
    const auto ablation = declare_parameter<std::string>("simulation_ablation", "none");
    if (ablation != "none") {
      if ((ablation != "release" && ablation != "lidar_veto") ||
        !get_parameter("use_sim_time").as_bool() || !p.enforce ||
        effective_mode != agc_ground::SafetyMode::kFixed)
      {
        throw std::invalid_argument("invalid simulation safety ablation");
      }
      dual_config_.simulation_skip_map_release = ablation == "release";
      dual_config_.simulation_skip_lidar_veto = ablation == "lidar_veto";
    }
    if (agc_ground::usesBrakingEnvelope(dual_config_) &&
      (!envelope.valid() || envelope.period_s < 1.0 / hz ||
      envelope.tracking_speed_error_mps >= p.v_cap))
    {
      throw std::invalid_argument("invalid braking envelope settings or tick bound below period");
    }
    if (effective_mode == agc_ground::SafetyMode::kCbfQp &&
      !cbf.validForFootprint(p.footprint_half_length))
    {
      throw std::invalid_argument("invalid cbf_qp safety filter parameters");
    }
    if (!(lidar_max_points_ > 0 && dual_config_.lidar_max_age_s > 0.0 &&
      dual_config_.lidar_max_age_s <= dual_config_.lidar_memory_s && dual_config_.lidar_memory_s <= 2.0 &&
      lidar_params_.h_min_m > 0.0 &&
      lidar_params_.h_min_m < lidar_params_.h_top_m && lidar_params_.h_top_m <= 1.0 &&
      dual_config_.lidar_stale_cap_mps > 0.0 &&
      dual_config_.lidar_stale_cap_mps <= p.v_cap && dual_config_.camera_stale_cap_mps > 0.0 && dual_config_.camera_stale_cap_mps <= p.v_cap &&
      dual_config_.lidar_sweep_margin_m >= 0.0 && dual_config_.lidar_sweep_margin_m <= p.cell_epsilon &&
      std::isfinite(dual_config_.lidar_voxel_size_m) && dual_config_.lidar_voxel_size_m >= 0.0 &&
      dual_config_.lidar_voxel_size_m <= 0.25 &&
      std::isfinite(dual_config_.lidar_ray_clear_blind_min_m) &&
      dual_config_.lidar_ray_clear_blind_min_m >= 0.0 &&
      std::isfinite(dual_config_.lidar_ray_clear_margin_m) &&
      dual_config_.lidar_ray_clear_margin_m >= 0.0))
    {throw std::invalid_argument("invalid lidar safety parameter");}
    policy_.setParams(p);
    // **启动期拒绝非法参数**：静默夹到合法区间会让"配置意图"与"实际行为"脱节。
    if (!policy_.paramsError().empty()) {
      RCLCPP_ERROR(
        get_logger(), "参数非法，拒绝启动：%s（ADR-0045）", policy_.paramsError().c_str());
      throw std::runtime_error("ground_safety_filter: " + policy_.paramsError());
    }

    const auto trace_path = declare_parameter<std::string>("trace_path", "");
    if (!trace_path.empty()) {
      try {
        trace_ = std::make_unique<agc_ground::SafetyTraceWriter>(trace_path, p, dual_config_);
      } catch (const std::exception & e) {
        RCLCPP_WARN(get_logger(), "safety replay trace disabled: %s", e.what());
      }
    }

    const int64_t cmd_deadline_ms = std::max<int64_t>(
      0, declare_parameter<int64_t>("cmd_deadline_ms", 0));

    // 输出用 ControlCmdQoS（非 latched、KEEP_LAST(1)）：持续实时命令流，不积压旧帧。
    pub_ = create_publisher<geometry_msgs::msg::TwistStamped>(
      out_topic, agc_control::controlCmdQoS(std::chrono::milliseconds(cmd_deadline_ms)),
      qos_monitor_.pubOptions(out_topic));
    // 诊断 latched（StateLatchedQoS）：任何时刻都能读到最近一次判定（非 ABI、非命令者）。
    status_pub_ = create_publisher<Status>(
      status_topic, agc_control::stateLatchedQoS(), qos_monitor_.pubOptions(status_topic));

    agc_control::SubEventHooks cmd_hooks;
    cmd_hooks.on_upstream_lost = [this]() {
      have_cmd_ = false;
    };
    if (cmd_deadline_ms > 0) {
      cmd_hooks.on_deadline_missed = [this](const rclcpp::QOSDeadlineRequestedInfo &) {
        have_cmd_ = false;
      };
    }
    sub_cmd_ = create_subscription<geometry_msgs::msg::TwistStamped>(
      in_topic, agc_control::controlCmdQoS(std::chrono::milliseconds(cmd_deadline_ms)),
      [this](geometry_msgs::msg::TwistStamped::SharedPtr m) {onCommand(*m);},
      qos_monitor_.subOptions(in_topic, rclcpp::SubscriptionOptions{}, std::move(cmd_hooks)));
    const auto navigation_topic = map_topic + "/navigation";
    sub_map_ = create_subscription<Navigation>(
      navigation_topic, agc_control::stateLatchedQoS(),
      [this](Navigation::ConstSharedPtr m) {onNavigation(m);},
      qos_monitor_.subOptions(navigation_topic));
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_buffer_->setCreateTimerInterface(std::make_shared<tf2_ros::CreateTimerROS>(
      get_node_base_interface(), get_node_timers_interface()));
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_, this, false);
    if (dual_config_.expect_lidar_source) {
      lidar_filter_ = std::make_unique<CloudFilter>(
        *tf_buffer_, expected_map_frame_, 8, get_node_logging_interface(),
        get_node_clock_interface(), std::chrono::milliseconds(100));
      lidar_filter_->registerCallback(
        [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {onLidar(*msg);});
      sub_lidar_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        lidar_topic, agc_control::sensorStreamQoS(),
        [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
          if (msg->header.frame_id == lidar_frame_ &&
            msg->header.stamp.sec >= 0 && msg->header.stamp.nanosec < 1000000000u &&
            (msg->header.stamp.sec != 0 || msg->header.stamp.nanosec != 0))
          {
            lidar_filter_->add(msg);
          }
        },
        qos_monitor_.subOptions(lidar_topic));
    } else {
      lidar_stale_ = false;
    }
    sub_reset_epoch_ = create_subscription<std_msgs::msg::Int32>(
      "/agc/scenario/reset_epoch", agc_control::stateLatchedQoS(),
      [this](std_msgs::msg::Int32::ConstSharedPtr msg) {
        if (msg->data < 0 || (reset_epoch_ && msg->data <= *reset_epoch_)) {return;}
        if (reset_epoch_) {onClockBackwardJump();}
        reset_epoch_ = msg->data;
      });
    sub_odom_ = create_subscription<GroundOdomState>(
      odom_state_topic, agc_control::controlCmdQoS(),
      [this](GroundOdomState::ConstSharedPtr m) {onOdomState(*m);},
      qos_monitor_.subOptions(odom_state_topic));
    sub_goal_ = create_subscription<agc_msgs::msg::GroundGoalStatus>(
      "/agc/ground/goal_info", agc_control::stateLatchedQoS(),
      [this](agc_msgs::msg::GroundGoalStatus::ConstSharedPtr msg) {
        if (!validStamp(msg->header.stamp)) {goal_valid_ = false; return;}
        if (rclcpp::Time(msg->header.stamp).nanoseconds() <= input_floor_ns_) {return;}
        goal_valid_ = msg->schema_version == msg->VERSION && msg->valid &&
          (!reset_epoch_ || msg->epoch_id == *reset_epoch_);
        goal_update_s_ = rclcpp::Time(msg->header.stamp, get_clock()->get_clock_type()).seconds();
      },
      qos_monitor_.subOptions("/agc/ground/goal_info"));
    sub_state_ = create_subscription<agc_msgs::msg::AgcTaskState>(
      state_topic, agc_control::stateLatchedQoS(),
      [this](agc_msgs::msg::AgcTaskState::SharedPtr m) {onState(*m);},
      qos_monitor_.subOptions(state_topic));

    const auto period = std::chrono::duration<double>(1.0 / hz);
    timer_ = create_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(period),
      std::bind(&GroundSafetyFilter::tick, this));

    clock_guard_.attach(get_clock(), get_logger());
    clock_guard_.trackTimer(timer_);
    clock_guard_.onJump([this](const agc_control::ClockJumpEvent & ev) {
      if (!ev.needsReset()) {return;}
      onClockBackwardJump();
    });

    RCLCPP_INFO(
      get_logger(),
      "地面安全层启动：%s → %s；放行地图 %s，车载激光独立否决；%.1f Hz；预算 %.1f ms",
      in_topic.c_str(), out_topic.c_str(), map_topic.c_str(), hz, budget_ms_);
    // 执行开关必须在启动日志里可见：关闭时输出是全透传（含不做的限幅与零速），
    // 谁看到这条日志都不该把它当成"安全层在工作"。
    if (realtime_) {
      // wall_clock_ok: fail-safe heartbeat independent of the ROS timer.
      wall_watchdog_ = create_wall_timer(std::chrono::milliseconds(50), [this]() {
        (void)stopOnRealtimeInputLoss(now(), SteadyClock::now(), true);
      });
    }
    if (!policy_.params().enforce) {
      RCLCPP_WARN(
        get_logger(),
        "执行开关关闭（enforce=false）：只判定不执行——state/reason/净空照常发布，"
        "%s 透传 %s 原值（独立实时输入看门狗仍会置零）。仅供算法评估，不可部署。",
        out_topic.c_str(), in_topic.c_str());
    }
  }

private:
  static bool validStamp(const builtin_interfaces::msg::Time & s)
  {
    return s.sec >= 0 && s.nanosec < 1000000000u;
  }

  struct InputProgress
  {
    int64_t stamp_ns{-1};
    SteadyClock::time_point observed{SteadyClock::now()};

    void observe(int64_t stamp)
    {
      if (stamp > stamp_ns) {stamp_ns = stamp; observed = SteadyClock::now();}
    }

    bool expired(SteadyClock::time_point time, double limit) const
    {
      return std::chrono::duration<double>(time - observed).count() >= limit;
    }
  };

  bool stopOnRealtimeInputLoss(
    const rclcpp::Time & stamp, SteadyClock::time_point time, bool wall_tick = false)
  {
    if (!realtime_) {return false;}
    clock_progress_.observe(stamp.nanoseconds());
    const bool sim_clock = get_clock()->ros_time_is_active();
    const bool no_clock = sim_clock && clock_progress_.expired(time, realtime_input_watchdog_s_);
    const bool no_odom = odom_progress_.expired(time, realtime_input_watchdog_s_);
    const bool no_cmd = cmd_progress_.expired(time, realtime_input_watchdog_s_);
    if (!no_clock && !no_odom && !no_cmd) {
      watchdog_state_.reset();
      return false;
    }
    const auto state = no_clock ? agc_ground::SafetyState::kClockAnomaly :
      (no_odom ? agc_ground::SafetyState::kBodyInvalid : agc_ground::SafetyState::kNoCommand);
    const bool new_fault = state != watchdog_state_;
    if (new_fault) {
      // Clock/odom loss revokes the cached drive inputs. Nonzero can resume only with
      // samples newer than this ROS timestamp, checked again by the ordinary ROS-clock gates.
      if (no_clock || no_odom) {
        input_floor_ns_ = std::max(input_floor_ns_, stamp.nanoseconds());
        have_odom_ = odom_valid_ = have_map_ = have_map_valid_ = have_permit_ = false;
        goal_valid_ = false;
        map_.reset();
        ground_snapshot_.reset();
        map_source_.reset();
      }
      command_floor_ns_ = std::max(command_floor_ns_, stamp.nanoseconds());
      have_cmd_ = false;
      policy_.reset();
      if (trace_) {trace_->reset();}
      watchdog_state_ = state;
    }
    // Stop on the first detection from either timer. A sustained fault has only
    // the wall heartbeat; the ROS timer must not publish another zero stream.
    if (!new_fault && !wall_tick) {return true;}
    agc_ground::SafetyDecision d;
    d.state = state;
    d.reason = no_clock ? "clock_progress_timeout" :
      (no_odom ? "odom_progress_timeout" : "command_progress_timeout");
    d.enforced = true;  // A liveness fault is not an algorithm-comparison arm.
    d.diag.minor_negative_skew_count = policy_.minorNegativeSkewCount();
    lidar_stale_ = dual_config_.expect_lidar_source;
    publishCommand(d);
    publishStatus(d, stamp);
    return true;
  }

  void clearLidar()
  {
    if (lidar_filter_) {lidar_filter_->clear();}
    tf_buffer_->clear();
    lidar_frames_.clear();
    have_lidar_rx_ = false;
    last_lidar_rx_s_ = 0.0;
    last_lidar_stamp_ = -1.0;
  }

  void onClockBackwardJump()
  {
    have_cmd_ = false;
    input_floor_ns_ = command_floor_ns_ = -1;
    clock_progress_ = odom_progress_ = cmd_progress_ = InputProgress{};
    watchdog_state_.reset();
    goal_valid_ = false;
    have_map_valid_ = false;
    cmd_stamp_s_ = 0.0;
    have_odom_ = false;
    odom_stamp_s_ = 0.0;
    have_map_ = false;
    map_.reset();
    map_stamp_s_ = 0.0;
    have_permit_ = false;
    permit_stamp_s_ = 0.0;
    odom_valid_ = false;
    goal_update_s_ = -1.0;
    clearLidar();
    map_source_.reset();
    ground_snapshot_.reset();
    policy_.reset();
    if (trace_) {trace_->reset();}
  }

  void onCommand(const geometry_msgs::msg::TwistStamped & m)
  {
    if (!validStamp(m.header.stamp)) {have_cmd_ = false; return;}
    const auto clock = now();
    // Zero stamps keep the existing receive-time fallback, but cannot reopen a tripped watchdog.
    const rclcpp::Time wire(m.header.stamp);
    const auto stamp = wire.nanoseconds() == 0 ? clock : wire;
    if (wire.nanoseconds() <= command_floor_ns_) {return;}
    if (stamp <= clock) {cmd_progress_.observe(stamp.nanoseconds());}
    cmd_ = m;
    have_cmd_ = true;
    cmd_stamp_s_ = stamp.seconds();
  }

  void onNavigation(const Navigation::ConstSharedPtr & msg)
  {
    if (msg->schema_version != Navigation::VERSION) {
      have_map_valid_ = true;
      map_valid_ = have_map_ = false;
      map_.reset();
      map_source_.reset();
      ground_snapshot_.reset();
      return;
    }
    if (reset_epoch_ && msg->epoch_id != *reset_epoch_) {return;}
    const auto & grid = msg->risk.map;
    have_map_valid_ = true;
    if (validStamp(grid.header.stamp) && rclcpp::Time(grid.header.stamp).nanoseconds() <= input_floor_ns_) {
      return;
    }
    map_valid_ = msg->valid && validStamp(grid.header.stamp);
    map_source_.reset();
    ground_snapshot_.reset();
    have_map_ = !grid.data.empty() && validStamp(grid.header.stamp);
    map_ = have_map_ ? nav_msgs::msg::OccupancyGrid::ConstSharedPtr(msg, &grid) : nullptr;
    if (!have_map_) {return;}
    map_stamp_s_ = rclcpp::Time(grid.header.stamp).seconds();
    map_frame_ok_ = grid.header.frame_id == expected_map_frame_;
    if (!map_valid_ || !validStamp(msg->sources.header.stamp)) {return;}
    ground_snapshot_ = GroundSnapshot::ConstSharedPtr(msg, &msg->risk);
    map_source_ = agc_ground::MapSourceStatusRecord{
      rclcpp::Time(msg->sources.header.stamp).nanoseconds(),
      msg->sources.header.frame_id == expected_map_frame_,
      msg->sources.cam_valid, msg->sources.lidar_valid,
      msg->sources.cam_age_s, msg->sources.lidar_age_s, msg->sources.mode,
      msg->camera_max_age_s, msg->lidar_max_age_s};
  }

  void onOdomState(const GroundOdomState & state)
  {
    const bool known = state.schema_version == GroundOdomState::VERSION;
    if (known && (!reset_epoch_ || state.epoch_id != *reset_epoch_)) {return;}
    if (!known || !state.valid) {
      if (odom_valid_) {clearLidar();}
      odom_valid_ = false;
      ground_snapshot_.reset();
      return;
    }
    onOdom(state.odom);
  }

  void onOdom(const nav_msgs::msg::Odometry & m)
  {
    if (validStamp(m.header.stamp) && rclcpp::Time(m.header.stamp).nanoseconds() <= input_floor_ns_) {
      return;
    }
    const auto previous = odom_.pose.pose.position;
    const double previous_stamp = odom_stamp_s_;
    const bool previous_valid = have_odom_ && odom_finite_;
    odom_ = m;
    odom_valid_ = true;
    have_odom_ = true;
    if (!validStamp(m.header.stamp) || (m.header.stamp.sec == 0 && m.header.stamp.nanosec == 0)) {
      odom_finite_ = false;
      if (previous_valid) {clearLidar();}
      return;
    }
    odom_stamp_s_ = rclcpp::Time(m.header.stamp).seconds();
    odom_finite_ = agc_ground::validGroundOrientation(m.pose.pose.orientation) &&
      m.header.frame_id == expected_map_frame_ && m.child_frame_id == "car/base_link" &&
      std::isfinite(m.pose.pose.position.x) &&
      std::isfinite(m.pose.pose.position.y) && std::isfinite(m.pose.pose.position.z) &&
      std::isfinite(std::hypot(m.twist.twist.linear.x, m.twist.twist.linear.y)) &&
      std::isfinite(m.twist.twist.angular.z);
    const auto & pos = m.pose.pose.position;
    const auto t = now().seconds();
    if (odom_finite_ && odom_stamp_s_ <= t + policy_.params().clock_skew_tolerance_s &&
      t - odom_stamp_s_ <= policy_.params().t_body_timeout)
    {
      odom_progress_.observe(rclcpp::Time(m.header.stamp).nanoseconds());
    }
    if (previous_valid && (!odom_finite_ || odom_stamp_s_ < previous_stamp ||
      std::hypot(pos.x - previous.x, pos.y - previous.y) > 0.5))
    {
      clearLidar();
    }
  }

  void onState(const agc_msgs::msg::AgcTaskState & m)
  {
    if (!validStamp(m.header.stamp)) {have_permit_ = false; return;}
    if (rclcpp::Time(m.header.stamp).nanoseconds() <= input_floor_ns_) {return;}
    task_state_ = m.state;
    have_permit_ = true;
    permit_stamp_s_ = rclcpp::Time(m.header.stamp).seconds();
  }

  void onLidar(const sensor_msgs::msg::PointCloud2 & msg)
  {
    if (!dual_config_.expect_lidar_source) {return;}
    if (!odom_valid_ || !have_odom_ || !odom_finite_ ||
      msg.is_bigendian || msg.width == 0 || msg.height == 0 ||
      static_cast<uint64_t>(msg.width) * msg.height > static_cast<uint64_t>(lidar_max_points_) ||
      msg.point_step < 3 * sizeof(float) || msg.point_step > 128 ||
      static_cast<uint64_t>(msg.point_step) * msg.width > msg.row_step ||
      static_cast<uint64_t>(msg.row_step) * msg.height != msg.data.size()) {return;}
    std::array<uint32_t, 3> offsets{};
    const std::array<std::string, 3> names{"x", "y", "z"};
    for (size_t i = 0; i < 3; ++i) {
      const auto f = std::find_if(msg.fields.begin(), msg.fields.end(),
        [&](const auto & field) {return field.name == names[i];});
      if (f == msg.fields.end() || f->datatype != sensor_msgs::msg::PointField::FLOAT32 ||
        f->count != 1 || f->offset > msg.point_step - sizeof(float) ||
        f->offset % sizeof(float) != 0) {return;}
      offsets[i] = f->offset;
    }
    if (offsets[0] == offsets[1] || offsets[0] == offsets[2] || offsets[1] == offsets[2]) {return;}
    const rclcpp::Time time(msg.header.stamp);
    const double stamp = time.seconds();
    const double age = now().seconds() - stamp;
    if (stamp <= last_lidar_stamp_ || !(age >= 0.0 && age <= dual_config_.lidar_max_age_s)) {return;}
    tf2::Transform world_from_lidar, body_from_lidar;
    double body_yaw = 0.0;
    try {
      const auto body_tf = tf_buffer_->lookupTransform(expected_map_frame_, lidar_body_frame_, time);
      const double z = body_tf.transform.translation.z;
      if (!(z >= 0.0 && z <= 0.25)) {return;}
      body_yaw = agc_ground::groundYaw(body_tf.transform.rotation);
      tf2::fromMsg(
        tf_buffer_->lookupTransform(expected_map_frame_, msg.header.frame_id, time).transform,
        world_from_lidar);
      tf2::fromMsg(
        tf_buffer_->lookupTransform(lidar_body_frame_, msg.header.frame_id, time).transform,
        body_from_lidar);
    } catch (const tf2::TransformException &) {
      return;
    }
    const auto sensor_origin = world_from_lidar.getOrigin();
    const double sensor_x = sensor_origin.x();
    const double sensor_y = sensor_origin.y();
    const double c_yaw = std::cos(body_yaw);
    const double s_yaw = std::sin(body_yaw);
    const bool do_ray_clear = dual_config_.lidar_ray_clear_enabled && !lidar_frames_.empty();
    if (do_ray_clear) {lidar_ray_clear_ws_.reset();}
    LidarFrame frame;
    frame.stamp = stamp;
    frame.sensor_origin = {sensor_x, sensor_y};
    const bool measure_visibility = agc_ground::usesBrakingEnvelope(dual_config_);
    agc_ground::LidarVisibility visibility;
    frame.points.swap(lidar_recycled_points_);
    bool have_return = false;
    for (uint32_t row = 0; row < msg.height; ++row) {
      for (uint32_t col = 0; col < msg.width; ++col) {
        const auto * data = msg.data.data() + static_cast<size_t>(row) * msg.row_step +
          static_cast<size_t>(col) * msg.point_step;
        std::array<float, 3> xyz{};
        for (size_t i = 0; i < 3; ++i) {std::memcpy(&xyz[i], data + offsets[i], sizeof(float));}
        const double range = std::hypot(xyz[0], xyz[1], xyz[2]);
        if (!(range >= 0.2 && range <= 20.0)) {continue;}
        have_return = true;
        const tf2::Vector3 local(xyz[0], xyz[1], xyz[2]);
        const auto body = body_from_lidar * local;
        const auto world = world_from_lidar * local;
        const bool blocks = agc_ground::lidarPointBlocks(
          body.x(), body.y(), world.z(), lidar_params_);
        const double dx = world.x() - sensor_x;
        const double dy = world.y() - sensor_y;
        if (do_ray_clear) {
          const double rx = c_yaw * dx + s_yaw * dy;
          const double ry = -s_yaw * dx + c_yaw * dy;
          lidar_ray_clear_ws_.observeReturn(rx, ry, world.z(), blocks, lidar_params_);
        }
        if (measure_visibility) {
          visibility.observe(dx, dy, world.z(), blocks, lidar_params_);
        }
        if (blocks) {frame.points.push_back({world.x(), world.y()});}
      }
    }
    if (!have_return) {
      frame.points.swap(lidar_recycled_points_);
      return;
    }
    if (do_ray_clear) {
      lidar_ray_clear_ws_.finalize(dual_config_.lidar_ray_clear_margin_m);
      agc_ground::clearPenetratedLidarMemory(
        lidar_frames_, sensor_x, sensor_y, body_yaw,
        lidar_ray_clear_ws_, dual_config_.lidar_ray_clear_blind_min_m);
    }
    if (measure_visibility) {
      const auto sectors = visibility.sectorRadii();
      double min_r = std::numeric_limits<double>::infinity();
      for (double r : sectors) {min_r = std::min(min_r, r);}
      frame.visible_radius_m = std::isfinite(min_r) ? min_r : 0.0;
      if (agc_ground::effectiveBrakingEnvelopeMode(dual_config_) ==
        agc_ground::BrakingEnvelopeMode::kDirectional)
      {
        frame.visible_sector_radii_m = sectors;
      }
    }
    last_lidar_stamp_ = stamp;
    last_lidar_rx_s_ = now().seconds();
    have_lidar_rx_ = true;
    agc_ground::rememberLidarFrame(
      lidar_frames_, std::move(frame), dual_config_.lidar_voxel_size_m, lidar_dedup_ws_,
      &lidar_recycled_points_);
  }

  agc_ground::DualSourceSafetyInputs sourceInputs(const agc_ground::SafetyInputs & in) const
  {
    agc_ground::DualSourceSafetyInputs ds_in;
    ds_in.map_stamp_ns = map_ ? rclcpp::Time(map_->header.stamp).nanoseconds() : 0;
    ds_in.last_lidar_stamp_s = last_lidar_stamp_;
    ds_in.lidar_rx_age_s = (have_lidar_rx_ && in.now_s >= last_lidar_rx_s_)
      ? (in.now_s - last_lidar_rx_s_)
      : std::numeric_limits<double>::infinity();
    ds_in.goal_valid = goal_valid_;
    ds_in.goal_update_s = goal_update_s_;

    return ds_in;
  }

  void tick()
  {
    // wall_clock_ok: 单拍算力耗时统计（budget_ms）
    const auto t0 = std::chrono::steady_clock::now();
    const auto tick_stamp = now();
    if (stopOnRealtimeInputLoss(tick_stamp, t0)) {return;}

    agc_ground::SafetyInputs in;
    in.now_s = tick_stamp.seconds();

    in.has_command = have_cmd_;
    if (have_cmd_) {
      in.command.v = cmd_.twist.linear.x;
      in.command.w = cmd_.twist.angular.z;
      in.command.frame_ok = (cmd_.header.frame_id == expected_cmd_frame_);
      in.command.finite =
        std::isfinite(cmd_.twist.linear.x) && std::isfinite(cmd_.twist.linear.y) &&
        std::isfinite(cmd_.twist.linear.z) && std::isfinite(cmd_.twist.angular.x) &&
        std::isfinite(cmd_.twist.angular.y) && std::isfinite(cmd_.twist.angular.z);
      in.command.holonomic_ok = std::fabs(cmd_.twist.linear.y) <= 1e-6;
      in.command.stamp_s = cmd_stamp_s_;
    }

    in.has_body = have_odom_;
    if (have_odom_) {
      in.body.x = odom_.pose.pose.position.x;
      in.body.y = odom_.pose.pose.position.y;
      in.body.yaw = agc_ground::groundYaw(odom_.pose.pose.orientation);
      in.body.valid = odom_valid_;
      in.body.finite = odom_finite_;
      in.body.stamp_s = odom_stamp_s_;
      in.body.vx_mps = odom_.twist.twist.linear.x;
      in.body.vy_mps = odom_.twist.twist.linear.y;
      in.body.wz_radps = odom_.twist.twist.angular.z;
      in.body.speed_mps = std::hypot(in.body.vx_mps, in.body.vy_mps);
    }

    in.has_map = have_map_;
    if (have_map_) {
      in.map.data = map_->data.empty() ? nullptr : map_->data.data();
      in.map.width = static_cast<int>(map_->info.width);
      in.map.height = static_cast<int>(map_->info.height);
      in.map.resolution = map_->info.resolution;
      in.map.origin_x = map_->info.origin.position.x;
      in.map.origin_y = map_->info.origin.position.y;
      in.map.frame_ok = map_frame_ok_;
      in.map.stamp_s = map_stamp_s_;
      // 尺寸自洽：`data.size` 必须等于 `width*height`，否则逐格读取会越界。
      const size_t expect = static_cast<size_t>(in.map.width) *
        static_cast<size_t>(in.map.height);
      if (in.map.data == nullptr || map_->data.size() != expect ||
        in.map.width <= 0 || in.map.height <= 0)
      {
        in.map.data = nullptr;
      }
      // Clock skew tolerance does not relax the self-occlusion snapshot proof.
      if (in.map.data && in.map.frame_ok && in.has_body && in.body.valid && in.body.finite &&
        in.body.stamp_s <= in.now_s)
      {
        const auto & params = policy_.params();
        const agc_ground::GroundMapFootprint body{
          in.body.x, in.body.y, in.body.yaw, params.footprint_half_length,
          params.footprint_half_width, odom_.header.stamp, odom_.header.frame_id};
        in.map.data = ground_map_view_.cells(
          *map_, ground_snapshot_.get(), body, tick_stamp.nanoseconds());
      }
    }
    // `/agc/map/valid=false` 才是"知识不新鲜"的权威判据；没收到过就按 null 处理（缺省 true），
    // 因为地图自身的时间戳超时已由 t_map_timeout 兜住。
    in.map_valid_flag = have_map_valid_ && map_valid_;

    in.has_permit = have_permit_;
    if (have_permit_) {
      in.permit.state = static_cast<int>(task_state_);
      in.permit.stamp_s = permit_stamp_s_;
    }

    const auto sources = sourceInputs(in);
    agc_ground::DualSourceSafetyResult outcome;
    auto decision = agc_ground::stepSafety(
      policy_, in, dual_config_, sources, map_source_, lidar_frames_, lidar_sweep_ws_, outcome,
      &lidar_recycled_points_);
    lidar_stale_ = outcome.lidar_stale;
    cam_degraded_ = outcome.cam_degraded;
    // wall_clock_ok: 单拍算力耗时统计（budget_ms）
    const double elapsed_ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - t0).count();
    agc_ground::applySafetyBudget(decision, policy_.params().enforce, elapsed_ms, budget_ms_);

    publishCommand(decision);
    publishStatus(decision, tick_stamp);
    if (trace_ && !trace_->write(in, sources, map_source_, lidar_frames_, decision, outcome, budget_ms_)) {
      RCLCPP_ERROR(get_logger(), "Safety trace write failed");
      trace_.reset();
    }
  }

  void publishCommand(const agc_ground::SafetyDecision & d)
  {
    geometry_msgs::msg::TwistStamped out;
    out.header.stamp = now();
    out.header.frame_id = expected_cmd_frame_;
    out.twist.linear.x = d.out_v;
    out.twist.angular.z = d.out_w;
    pub_->publish(out);
    // 状态变化时打一条（节流）：稳态不刷屏，但转变必须可见。
    if (d.state != last_logged_state_) {
      if (agc_ground::isDrivingState(d.state)) {
        RCLCPP_INFO(
          get_logger(), "安全层 %s → %s（%s）v=%.3f w=%.3f",
          agc_ground::toString(last_logged_state_), agc_ground::toString(d.state),
          d.reason.c_str(), d.out_v, d.out_w);
      } else {
        RCLCPP_WARN(
          get_logger(), "安全层 %s → %s（%s）零速",
          agc_ground::toString(last_logged_state_), agc_ground::toString(d.state),
          d.reason.c_str());
      }
      last_logged_state_ = d.state;
    }
  }

  void publishStatus(const agc_ground::SafetyDecision & d, const rclcpp::Time & stamp)
  {
    Status m;
    const auto & g = d.diag;
    const auto & p = policy_.params();
    m.header.stamp = stamp;
    m.header.frame_id = expected_cmd_frame_;
    m.schema_version = Status::VERSION;
    m.code = static_cast<uint8_t>(d.state);
    m.state = agc_ground::toString(d.state);
    m.reason = d.reason;
    if (g.minor_negative_skew_count != 0) {
      m.reason += " minor_negative_skew_count=" + std::to_string(g.minor_negative_skew_count);
    }
    m.driving = agc_ground::isDrivingState(d.state);
    m.enforced = d.enforced;
    m.enforce = p.enforce;
    m.v_raw = g.v_raw;
    m.w_raw = g.w_raw;
    m.v_out = d.out_v;
    m.w_out = d.out_w;
    m.map_age_s = g.map_age_s;
    m.cmd_age_s = g.cmd_age_s;
    m.body_age_s = g.body_age_s;
    m.permit_age_s = g.permit_age_s;
    m.s_brake_m = g.s_brake_m;
    m.d_min_m = g.d_min_m;
    m.d_min_cell = {g.d_min_cell_x, g.d_min_cell_y};
    m.d_corridor_m = g.d_corridor_m;
    m.d_corridor_cell = {g.d_corridor_cell_x, g.d_corridor_cell_y};
    m.swept_cells = g.swept_cells;
    m.swept_blocked = g.swept_blocked;
    m.swept_unknown = g.swept_unknown;
    m.unknown_ratio = g.unknown_ratio;
    m.budget_ms = g.budget_ms;
    m.params.d_emergency = p.d_emergency;
    m.params.d_collision = p.d_collision;
    m.params.d_safety = p.d_safety;
    m.params.a_brake = p.a_brake;
    m.params.t_react = p.t_react;
    m.lidar_stale = lidar_stale_;
    m.cam_degraded = cam_degraded_;
    m.qos_incompatible = qos_monitor_.incompatibleQosCount();
    status_pub_->publish(m);
  }

  using LidarFrame = agc_ground::LidarWorldFrame;
  agc_ground::LidarSafetyParams lidar_params_;
  // rclcpp::spin, TF listener without its own thread, and ROS-clock timers
  // serialize onLidar and tick. This buffer never contains retained points.
  std::deque<LidarFrame> lidar_frames_;
  LidarFrame::Points lidar_recycled_points_;
  std::optional<agc_ground::MapSourceStatusRecord> map_source_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  std::unique_ptr<CloudFilter> lidar_filter_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_lidar_;
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr sub_reset_epoch_;
  std::optional<int32_t> reset_epoch_;
  bool have_lidar_rx_{false};
  double last_lidar_rx_s_{0.0};
  double last_lidar_stamp_{-1.0};
  agc_ground::DualSourceSafetyConfig dual_config_;
  std::unique_ptr<agc_ground::SafetyTraceWriter> trace_;
  agc_ground::LidarVoxelDedupWorkspace lidar_dedup_ws_;
  agc_ground::LidarSweepWorkspace lidar_sweep_ws_;
  agc_ground::LidarRayClearEnvelope lidar_ray_clear_ws_;
  int lidar_max_points_{5760};
  bool lidar_stale_{true}, cam_degraded_{false}, goal_valid_{false};
  double goal_update_s_{-1.0};
  rclcpp::Subscription<agc_msgs::msg::GroundGoalStatus>::SharedPtr sub_goal_;

  std::string expected_cmd_frame_, expected_map_frame_, lidar_frame_, lidar_body_frame_;
  double rate_hz_{20.0}, budget_ms_{20.0};
  bool realtime_{true};
  double realtime_input_watchdog_s_{0.35};
  InputProgress clock_progress_, odom_progress_, cmd_progress_;
  int64_t input_floor_ns_{-1}, command_floor_ns_{-1};
  std::optional<agc_ground::SafetyState> watchdog_state_;
  rclcpp::TimerBase::SharedPtr wall_watchdog_;

  agc_ground::SafetyPolicy policy_;
  agc_ground::SafetyState last_logged_state_{agc_ground::SafetyState::kStartup};

  geometry_msgs::msg::TwistStamped cmd_;
  bool have_cmd_{false};
  double cmd_stamp_s_{0.0};

  nav_msgs::msg::OccupancyGrid::ConstSharedPtr map_;
  GroundSnapshot::ConstSharedPtr ground_snapshot_;
  agc_ground::GroundMapSnapshotView ground_map_view_;
  bool have_map_{false}, map_frame_ok_{false};
  double map_stamp_s_{0.0};

  bool map_valid_{true}, have_map_valid_{false};

  nav_msgs::msg::Odometry odom_;
  bool have_odom_{false}, odom_finite_{true};
  double odom_stamp_s_{0.0};
  bool odom_valid_{false};

  uint8_t task_state_{0};
  bool have_permit_{false};
  double permit_stamp_s_{0.0};

  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr pub_;
  rclcpp::Publisher<Status>::SharedPtr status_pub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr sub_cmd_;
  rclcpp::Subscription<Navigation>::SharedPtr sub_map_;
  rclcpp::Subscription<GroundOdomState>::SharedPtr sub_odom_;
  rclcpp::Subscription<agc_msgs::msg::AgcTaskState>::SharedPtr sub_state_;
  rclcpp::TimerBase::SharedPtr timer_;
  agc_control::QosEventMonitor qos_monitor_;
  agc_control::SimClockGuard clock_guard_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<GroundSafetyFilter>());
  rclcpp::shutdown();
  return 0;
}
