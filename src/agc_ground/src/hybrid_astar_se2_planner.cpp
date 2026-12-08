// hybrid_astar_se2_planner —— 地面 Hybrid A* on SE(2) 全局规划。
// 失败不发布、依赖消费侧过期门；见 ADR-0048。

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp/executors/multi_threaded_executor.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "std_msgs/msg/header.hpp"
#include "std_msgs/msg/int32.hpp"
#include "std_msgs/msg/string.hpp"
#include "agc_msgs/msg/agc_task_state.hpp"
#include "agc_msgs/msg/ground_goal_status.hpp"
#include "agc_msgs/msg/ground_navigation_map.hpp"
#include "agc_msgs/msg/ground_odom_state.hpp"

#include "agc_control/qos_profiles.hpp"
#include "agc_control/sim_clock_guard.hpp"
#include "agc_ground/goal_projection.hpp"
#include "agc_ground/ground_map_snapshot.hpp"
#include "agc_ground/path_continuity.hpp"
#include "agc_ground/planner_engine.hpp"
#include "agc_ground/planner_interface.hpp"
#include "agc_ground/planner_types.hpp"
#include "agc_ground/replan_policy.hpp"

#ifdef AGC_GROUND_GUI_CHANNEL_EXPERIMENT
#include "gui_channel_planner.hpp"
#endif

namespace agc_ground
{

class HybridAstarSe2PlannerNode : public rclcpp::Node
{
public:
  using Navigation = agc_msgs::msg::GroundNavigationMap;
  using GroundOdomState = agc_msgs::msg::GroundOdomState;

  HybridAstarSe2PlannerNode()
  : rclcpp::Node("hybrid_astar_se2_planner", rclcpp::NodeOptions().use_clock_thread(false)),
    qos_monitor_(get_logger())
  {
    // ---- 算法选择 ----
    planner_algorithm_ = declare_parameter<std::string>(
      "planner_algorithm", planner::kDefaultPlannerId);

    // ---- 话题 ----
    map_topic_ = declare_parameter<std::string>("map_topic", "/agc/map");
    const auto odom_state_topic =
      declare_parameter<std::string>("odom_state_topic", "/agc/ground/odom_state");
    goal_topic_ = declare_parameter<std::string>("goal_topic", "/agc/ground/goal");
    goal_info_topic_ = declare_parameter<std::string>(
      "goal_info_topic", "/agc/ground/goal_info");
    state_topic_ = declare_parameter<std::string>("state_topic", "/agc/task/state");
    path_topic_ = declare_parameter<std::string>("path_topic", "/agc/ground/path");
    status_topic_ = declare_parameter<std::string>(
      "status_topic", "/agc/ground/planner_status");
    // 非命令型请求：由命令源在卡死恢复时发一次「从当前位姿重算」（ADR-0054）。
    // 只作为一次重规划触发，不承载速度/方向语义，也不改变路径契约。
    replan_request_topic_ = declare_parameter<std::string>(
      "replan_request_topic", "/agc/ground/replan_request");
    world_frame_ = declare_parameter<std::string>("world_frame", "agc_world");

    // ---- 时序 ----
    rate_hz_ = declare_parameter<double>("rate_hz", 5.0);
    map_timeout_s_ = declare_parameter<double>("map_timeout_s", 2.0);
    odom_timeout_s_ = declare_parameter<double>("odom_timeout_s", 0.5);
    goal_timeout_s_ = declare_parameter<double>("goal_timeout_s", 2.0);
    require_task_auth_ = declare_parameter<bool>("require_task_auth", true);

    // ---- 重规划判据 ----
    replan_period_s_ = declare_parameter<double>("replan_period_s", 4.0);
    replan_displacement_m_ = declare_parameter<double>("replan_displacement_m", 1.0);
    max_path_age_s_ = declare_parameter<double>("max_path_age_s", 9.0);
    signature_free_delta_cells_ = declare_parameter<int>("signature_free_delta_cells", 200);
    // 「新增阻挡」的死区（格）。默认 0 = 已知自由处一旦出现阻挡立即重规划（安全方向）；
    // 放宽它是标定量。原口径「阻挡集哈希不等」会被整集翻动每帧触发（ADR-0013/0048）。
    signature_blocked_delta_cells_ =
      declare_parameter<int>("signature_blocked_delta_cells", 0);
    rcl_interfaces::msg::ParameterDescriptor budget_descriptor;
    budget_descriptor.read_only = true;
    budget_descriptor.description = "wall_time (realtime) or expansions (simulation clock)";
    const auto budget_mode = declare_parameter<std::string>(
      "budget_mode", "wall_time", budget_descriptor);
    if (budget_mode == "expansions") {
      params_.budget_mode = planner::BudgetMode::kExpansions;
    } else if (budget_mode != "wall_time") {
      throw std::invalid_argument("budget_mode must be wall_time or expansions");
    }
    // wall_time 模式下的端到端硬预算。
    plan_budget_s_ = declare_parameter<double>("plan_budget_s", 3.6);
    plan_budget_optimization_s_ = declare_parameter<double>("plan_budget_optimization_s", 0.35);
    plan_budget_commit_s_ = declare_parameter<double>("plan_budget_commit_s", 0.25);
    // 起步证据等待的**独立**上限（ADR-0057 (a)、ADR-0063 决策 6）：等配套自车遮挡证据
    // 不该吃掉整段规划预算，也不该被记成「搜索超时」——它是可恢复的输入缺口。
    start_evidence_wait_s_ = declare_parameter<double>("start_evidence_wait_s", 0.6);
    // 失败重试的**快**节拍：只有等待类失败（`start_evidence_missing`，即证据缺口）用它；
    // 真失败（搜索穷尽 / 复核不过 / 已知阻挡）仍用 `replan_period_s`（ADR-0057 (b)）。
    replan_retry_period_s_ = declare_parameter<double>("replan_retry_period_s", 0.4);
    // 地图仍在快速铺开（已知自由格增量 ≥ 该值）时，搜索预算按 `map_growth_search_budget_s`
    // 压缩：搜索期间地图换代会把「搜索时通过的路径」在提交复核时判成 footprint collision。
    map_growth_free_delta_cells_ = declare_parameter<int>("map_growth_free_delta_cells", 200);
    map_growth_search_budget_s_ = declare_parameter<double>("map_growth_search_budget_s", 1.0);
    const auto map_growth_limit = declare_parameter<int>("map_growth_max_expanded_nodes", 0);

    // ---- 路径 ----
    goal_tol_m_ = declare_parameter<double>("goal_reached_tol_m", 0.3);
    // ADR-0013：目标点落在阻挡区时的**投影**搜索半径（m）。0 = 关闭投影（严格模式）。
    // 病灶：`goal_follow_target=true` 时 goal 直接取目标机 XY，而目标机在 12 m 高空飞越
    // 障碍区——它的正下方常常没有可通行地面，`kGoalCollision` 会让规划器每拍都失败，
    // 车永远不动（实测 224 s 只走了 8.8 m，终态 TIMEOUT）。
    // 投影把 goal 挪到最近的**可通行**点，语义是「到目标附近」而不是「到目标正下方」。
    goal_projection_max_m_ = declare_parameter<double>("goal_projection_max_m", 3.0);
    params_.curvature_tolerance_frac = declare_parameter<double>(
      "curvature_tolerance_frac", params_.curvature_tolerance_frac);
    commit_pose_heading_tol_rad_ = declare_parameter<double>(
      "commit_pose_heading_tol_rad", commit_pose_heading_tol_rad_);

    // ---- 重规划连续锚点（A 节；默认开启，置 false 即退回逐次当前位姿重算）----
    // 取「旧路径投影点 + 提前量」为后缀起点，桥段 + 后缀合成一条完整路径才发布。
    replan_anchor_enabled_ = declare_parameter<bool>("replan_anchor_enabled", true);
    replan_anchor_ahead_m_ = declare_parameter<double>("replan_anchor_ahead_m", 2.0);
    replan_anchor_min_remaining_m_ = declare_parameter<double>(
      "replan_anchor_min_remaining_m", 3.0);
    replan_anchor_max_lateral_error_m_ = declare_parameter<double>(
      "replan_anchor_max_lateral_error_m", 0.60);
    replan_anchor_max_heading_error_rad_ = declare_parameter<double>(
      "replan_anchor_max_heading_error_rad", 1.2);
    replan_anchor_bridge_step_m_ = declare_parameter<double>("replan_anchor_bridge_step_m", 0.1);
    replan_anchor_adaptive_ = declare_parameter<bool>("replan_anchor_adaptive", true);
    replan_anchor_commit_window_s_ = declare_parameter<double>(
      "replan_anchor_commit_window_s", 0.50);
    replan_anchor_margin_m_ = declare_parameter<double>("replan_anchor_margin_m", 0.20);
    replan_anchor_min_m_ = declare_parameter<double>("replan_anchor_min_m", 1.0);
    replan_anchor_max_m_ = declare_parameter<double>("replan_anchor_max_m", 8.0);
    // 锚点提前量公式里的**可保证执行能力**（不是实测名义值）：τ 取实测 p95 + 0.05 s，
    // a 取 1.0 m/s²（实测 3.2754 的保守下界）。用它算"等待期间不会越过未提交锚点"。
    replan_anchor_react_s_ = declare_parameter<double>("replan_anchor_react_s", 0.2341);
    replan_anchor_brake_accel_ = declare_parameter<double>(
      "replan_anchor_brake_accel_mps2", 1.0);
    // 投影限界窗口：只在上一次进度附近找，避免折返时选到后段。
    replan_track_back_m_ = declare_parameter<double>("replan_track_back_m", 1.0);
    replan_track_fwd_m_ = declare_parameter<double>("replan_track_fwd_m", 6.0);

    // ---- 规划参数 ----
    params_.footprint_half_length = declare_parameter<double>(
      "footprint_half_length", params_.footprint_half_length);
    params_.footprint_half_width = declare_parameter<double>(
      "footprint_half_width", params_.footprint_half_width);
    params_.footprint_margin = declare_parameter<double>(
      "footprint_margin", params_.footprint_margin);
    params_.primitive_dt = declare_parameter<double>("primitive_dt", params_.primitive_dt);
    params_.primitive_max_step_m = declare_parameter<double>(
      "primitive_max_step_m", params_.primitive_max_step_m);
    params_.yaw_bins = declare_parameter<int>("yaw_bins", params_.yaw_bins);
    params_.search_time_budget_s = declare_parameter<double>(
      "search_time_budget_s", params_.search_time_budget_s);
    params_.max_expanded_nodes = declare_parameter<int>(
      "max_expanded_nodes", params_.max_expanded_nodes);
    params_.goal_position_tolerance_m = declare_parameter<double>(
      "goal_position_tolerance_m", params_.goal_position_tolerance_m);
    params_.heuristic_weight = declare_parameter<double>(
      "heuristic_weight", params_.heuristic_weight);
    params_.clearance_target_m = declare_parameter<double>(
      "clearance_target_m", params_.clearance_target_m);
    params_.corridor_enabled = declare_parameter<bool>(
      "corridor_enabled", params_.corridor_enabled);
    params_.corridor_clearance_m = declare_parameter<double>(
      "corridor_clearance_m", params_.corridor_clearance_m);
    params_.corridor_max_scan_m = declare_parameter<double>(
      "corridor_max_scan_m", params_.corridor_max_scan_m);
    params_.commit_unknown_scan_m = declare_parameter<double>(
      "commit_unknown_scan_m", params_.commit_unknown_scan_m);
    params_.optimization_enabled = declare_parameter<bool>(
      "optimization_enabled", params_.optimization_enabled);
    params_.optimization_max_iterations = declare_parameter<int>(
      "optimization_max_iterations", params_.optimization_max_iterations);
    params_.optimization_time_budget_s = declare_parameter<double>(
      "optimization_time_budget_s", params_.optimization_time_budget_s);
    params_.optimization_max_step_m = declare_parameter<double>(
      "optimization_max_step_m", params_.optimization_max_step_m);
    params_.smoothing_passes = declare_parameter<int>(
      "smoothing_passes", params_.smoothing_passes);
    params_.smoothing_window_m = declare_parameter<double>(
      "smoothing_window_m", params_.smoothing_window_m);
    params_.seam_heading_tol_rad = declare_parameter<double>(
      "seam_heading_tol_rad", params_.seam_heading_tol_rad);
    params_.analytic_min_turn_radius_m = declare_parameter<double>(
      "analytic_min_turn_radius_m", params_.analytic_min_turn_radius_m);
    params_.analytic_connect_max_dist_m = declare_parameter<double>(
      "analytic_connect_max_dist_m", params_.analytic_connect_max_dist_m);
    params_.analytic_connect_min_budget_s = declare_parameter<double>(
      "analytic_connect_min_budget_s", params_.analytic_connect_min_budget_s);
    params_.frontier_min_expansions = declare_parameter<int>(
      "frontier_min_expansions", params_.frontier_min_expansions);
    // 运动基元集：曲率档 / 速度档 / 原地旋转角速度档（ADR-0048 (d)）。
    // **必须能配**：它们是「标定前不得写成永久契约」的那一组数值，藏在代码默认值里
    // 就等于把标定结果写死，生产配置与离线默认值会静默漂移。
    params_.v_set = declare_parameter<std::vector<double>>("v_set", params_.v_set);
    params_.curvature_fractions = declare_parameter<std::vector<double>>(
      "curvature_fractions", params_.curvature_fractions);
    params_.omega_set = declare_parameter<std::vector<double>>("omega_set", params_.omega_set);
    params_.allow_in_place_rotation = declare_parameter<bool>(
      "allow_in_place_rotation", params_.allow_in_place_rotation);
    // 代价权重（搜索边代价 + 弹性带代价）。
    params_.w_time = declare_parameter<double>("w_time", params_.w_time);
    params_.w_length = declare_parameter<double>("w_length", params_.w_length);
    params_.w_turn = declare_parameter<double>("w_turn", params_.w_turn);
    params_.w_clearance = declare_parameter<double>("w_clearance", params_.w_clearance);
    params_.w_cost = declare_parameter<double>("w_cost", params_.w_cost);
    params_.lambda_smooth = declare_parameter<double>("lambda_smooth", params_.lambda_smooth);
    params_.lambda_clearance = declare_parameter<double>(
      "lambda_clearance", params_.lambda_clearance);
    params_.lambda_curvature = declare_parameter<double>(
      "lambda_curvature", params_.lambda_curvature);
    params_.lambda_curvature_rate = declare_parameter<double>(
      "lambda_curvature_rate", params_.lambda_curvature_rate);
    params_.lambda_length = declare_parameter<double>("lambda_length", params_.lambda_length);
    params_.lambda_heading = declare_parameter<double>("lambda_heading", params_.lambda_heading);
    params_.kappa_max = declare_parameter<double>("kappa_max", params_.kappa_max);
    params_.v_cap = declare_parameter<double>("v_cap", params_.v_cap);
    params_.w_cap = declare_parameter<double>("w_cap", params_.w_cap);
    params_.a_lat_max = declare_parameter<double>("a_lat_max", params_.a_lat_max);
    params_.a_acc_max = declare_parameter<double>("a_acc_max", params_.a_acc_max);
    params_.a_brake_max = declare_parameter<double>("a_brake_max", params_.a_brake_max);
    params_.w_acc_max = declare_parameter<double>("w_acc_max", params_.w_acc_max);
    params_.direct_link_enabled = declare_parameter<bool>(
      "direct_link_enabled", params_.direct_link_enabled);
    // 最大接近兜底（ADR-0013）：严格规划失败时返回搜索树里离 goal 最近的可通行节点。
    params_.best_approach_enabled = declare_parameter<bool>(
      "best_approach_enabled", params_.best_approach_enabled);
    params_.unknown_goal_stall_expansions = static_cast<int>(declare_parameter<int>(
      "unknown_goal_stall_expansions", params_.unknown_goal_stall_expansions));
    params_.resample_spacing_m = declare_parameter<double>(
      "resample_spacing_m", params_.resample_spacing_m);
    params_.signature_free_delta_cells = signature_free_delta_cells_;

    // ---- 发布 ----
    path_pub_ = create_publisher<nav_msgs::msg::Path>(
      path_topic_, agc_control::controlCmdQoS(), qos_monitor_.pubOptions(path_topic_));
    // 诊断：非命令型，StateLatchedQoS（与 `/agc/ground/safety_status` 同款）。
    status_pub_ = create_publisher<std_msgs::msg::String>(
      status_topic_, agc_control::stateLatchedQoS(), qos_monitor_.pubOptions(status_topic_));

    // ---- 订阅：只更新带时间戳的缓存，**不在回调里规划** ----
    const auto latched = agc_control::stateLatchedQoS();
    // With no private /clock thread, lockstep runs inputs, time updates and the planning tick
    // in one mutually-exclusive group. Realtime retains independent input/planning groups.
    input_callback_group_ = wallBudget() ?
      create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive) :
      get_node_base_interface()->get_default_callback_group();
    planner_callback_group_ = wallBudget() ?
      create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive) :
      input_callback_group_;
    rclcpp::SubscriptionOptions input_options;
    input_options.callback_group = input_callback_group_;
    const auto navigation_topic = map_topic_ + "/navigation";
    map_sub_ = create_subscription<Navigation>(
      navigation_topic, latched,
      [this](Navigation::ConstSharedPtr msg) {onNavigation(msg);},
      qos_monitor_.subOptions(navigation_topic, input_options));
    reset_epoch_sub_ = create_subscription<std_msgs::msg::Int32>(
      "/agc/scenario/reset_epoch", latched,
      [this](std_msgs::msg::Int32::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> guard(input_mutex_);
        if (msg->data <= reset_epoch_) {return;}
        reset_epoch_ = msg->data;
        latest_odom_.reset();
        clock_reset_seq_.fetch_add(1, std::memory_order_release);
      }, qos_monitor_.subOptions("/agc/scenario/reset_epoch", input_options));
    odom_sub_ = create_subscription<GroundOdomState>(
      odom_state_topic, agc_control::controlCmdQoS(),
      [this](GroundOdomState::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> guard(input_mutex_);
        if (msg->schema_version != GroundOdomState::VERSION) {
          latest_odom_.reset();
        } else if (reset_epoch_ >= 0 && msg->epoch_id == reset_epoch_) {
          latest_odom_ = std::move(msg);
        }
      }, qos_monitor_.subOptions(odom_state_topic, input_options));
    goal_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      goal_topic_, agc_control::controlCmdQoS(),
      [this](geometry_msgs::msg::PoseStamped::SharedPtr msg) {onGoal(msg);},
      qos_monitor_.subOptions(goal_topic_, input_options));
    goal_info_sub_ = create_subscription<agc_msgs::msg::GroundGoalStatus>(
      goal_info_topic_, latched,
      [this](agc_msgs::msg::GroundGoalStatus::ConstSharedPtr msg) {
        goal_info_valid_ = msg->schema_version == msg->VERSION && msg->valid;
        have_goal_info_ = true;
      }, qos_monitor_.subOptions(goal_info_topic_, input_options));
    replan_request_sub_ = create_subscription<std_msgs::msg::String>(
      replan_request_topic_, agc_control::controlCmdQoS(),
      [this](std_msgs::msg::String::SharedPtr msg) {
        // 一次请求只消费一次；内容仅作诊断（请求不是命令，不带速度语义）。
        replan_requested_ = true;
        ++replan_requests_;
        last_replan_request_ = msg->data;
      }, qos_monitor_.subOptions(replan_request_topic_, input_options));
    state_sub_ = create_subscription<agc_msgs::msg::AgcTaskState>(
      state_topic_, latched,
      [this](agc_msgs::msg::AgcTaskState::SharedPtr msg) {
        state_ = msg->state;
        state_stamp_ = now();
        have_state_ = true;
        if (state_ != agc_msgs::msg::AgcTaskState::GROUND_APPROACH) {
          deferred_start_.reset();
          deferred_commit_.reset();
        }
      }, qos_monitor_.subOptions(state_topic_, input_options));

#ifdef AGC_GROUND_GUI_CHANNEL_EXPERIMENT
    planner_ = std::make_unique<planner::replay::GuiChannelPlanner>(
      declare_parameter<int>("experiment.gate", 0));
#else
    planner_ = planner::createPlanner(planner_algorithm_);
#endif
    if (!std::isfinite(start_evidence_wait_s_) || start_evidence_wait_s_ < 0.0) {
      throw std::invalid_argument("start_evidence_wait_s must be finite and >= 0");
    }
    if (!std::isfinite(replan_anchor_commit_window_s_) || replan_anchor_commit_window_s_ <= 0.0) {
      throw std::invalid_argument("replan_anchor_commit_window_s must be finite and positive");
    }
    if (!wallBudget()) {
      if (!get_parameter("use_sim_time").as_bool()) {
        throw std::invalid_argument("expansions budget requires use_sim_time=true");
      }
      if (planner_->name() != planner::kDefaultPlannerId) {
        throw std::invalid_argument("expansions budget requires the builtin hybrid_astar_se2 planner");
      }
      if (!std::isfinite(plan_budget_s_) || plan_budget_s_ <= 0.0) {
        throw std::invalid_argument("nominal plan_budget_s must be finite and positive");
      }
      if (map_growth_limit < 0) {
        throw std::invalid_argument("map_growth_max_expanded_nodes must be >= 0 (0 = derive)");
      }
      // A proxy based on configured shares of the realtime budget, not measured throughput.
      const double normal_s = std::min(params_.search_time_budget_s,
        plan_budget_s_ - plan_budget_optimization_s_ - plan_budget_commit_s_);
      if (map_growth_limit == 0 && (!std::isfinite(normal_s) || normal_s <= 0.0 ||
        !std::isfinite(map_growth_search_budget_s_) || map_growth_search_budget_s_ <= 0.0))
      {
        throw std::invalid_argument("automatic map-growth cap requires positive wall allocations");
      }
      map_growth_max_expanded_nodes_ = planner::mapGrowthExpansionLimit(
        params_.max_expanded_nodes, map_growth_limit, map_growth_search_budget_s_, normal_s);
      RCLCPP_INFO(get_logger(), "expansion budgets: normal=%d, map_growth=%d (%s), optimization=%d",
        params_.max_expanded_nodes, map_growth_max_expanded_nodes_,
        map_growth_limit == 0 ? "configuration-derived" : "configured",
        params_.optimization_max_iterations);
    }
    const std::string cfg_err = planner_->validateConfig(params_);
    if (!cfg_err.empty()) {
      throw std::runtime_error(
        "planner '" + planner_->name() + "' config invalid: " + cfg_err);
    }

    const auto period = std::chrono::duration<double>(1.0 / std::max(rate_hz_, 1e-3));
    timer_ = create_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(period),
      std::bind(&HybridAstarSe2PlannerNode::tick, this), planner_callback_group_);

    clock_guard_.attach(get_clock(), get_logger());
    clock_guard_.trackTimer(timer_);
    clock_guard_.onJump([this](const agc_control::ClockJumpEvent & ev) {
      if (!ev.backward) {return;}
      {
        std::lock_guard<std::mutex> guard(input_mutex_);
        map_.reset();
        ground_snapshot_.reset();
        map_mode_ = -1;
        have_map_ = false;
        map_valid_ = false;
        have_map_free_cells_ = false;
        latest_odom_.reset();
        have_goal_ = false;
        have_state_ = false;
      }
      clock_reset_seq_.fetch_add(1, std::memory_order_release);
    });

    RCLCPP_INFO(
      get_logger(),
      "%s：map=%s odom=%s goal=%s path=%s frame=%s rate=%.1fHz "
      "corridor=%.2fm(lethal-only) footprint_margin=%.3fm —— 不发速度",
      planner_->name().c_str(), map_topic_.c_str(), odom_state_topic.c_str(),
      goal_topic_.c_str(), path_topic_.c_str(), world_frame_.c_str(), rate_hz_,
      params_.corridor_clearance_m, params_.footprint_margin);
  }

private:
  bool wallBudget() const {return params_.budget_mode == planner::BudgetMode::kWallTime;}

  // ---- 回调：只缓存 ----

  void onNavigation(const Navigation::ConstSharedPtr & msg)
  {
    std::lock_guard<std::mutex> guard(input_mutex_);
    if (msg->schema_version != Navigation::VERSION) {
      have_map_ = map_valid_ = have_map_free_cells_ = false;
      map_mode_ = -1;
      map_growth_free_delta_ = 0;
      map_.reset();
      ground_snapshot_.reset();
      force_replan_ = true;
      return;
    }
    const auto & grid = msg->risk.map;
    if (map_epoch_ && msg->epoch_id < *map_epoch_) {return;}
    if (map_epoch_ && msg->epoch_id != *map_epoch_) {
      have_map_free_cells_ = false;
      clock_reset_seq_.fetch_add(1, std::memory_order_release);
    }
    map_epoch_ = msg->epoch_id;
    have_map_ = true;
    map_valid_ = msg->valid;
    map_mode_ = msg->sources.header == grid.header ? msg->sources.mode : -1;
    if (!planner::gridStorageMatches(grid.info.width, grid.info.height, grid.data.size())) {
      map_.reset();
      ground_snapshot_.reset();
      force_replan_ = true;
      return;
    }
    const rclcpp::Time stamp(grid.header.stamp);
    if (!map_ || map_stamp_ != stamp) {
      const int free_cells = std::count(grid.data.begin(), grid.data.end(), 0);
      map_growth_free_delta_ = have_map_free_cells_ ? free_cells - last_map_free_cells_ : 0;
      last_map_free_cells_ = free_cells;
      have_map_free_cells_ = true;
    }
    map_ = nav_msgs::msg::OccupancyGrid::ConstSharedPtr(msg, &grid);
    ground_snapshot_ = GroundMapSnapshotView::Snapshot::ConstSharedPtr(msg, &msg->risk);
    map_stamp_ = stamp;
  }

  void useOdom(const GroundOdomState::ConstSharedPtr & state)
  {
    have_odom_ = static_cast<bool>(state);
    odom_valid_ = false;
    if (!state || !state->valid) {return;}
    const auto & odom = state->odom;
    const auto & stamp = odom.header.stamp;
    const auto & position = odom.pose.pose.position;
    const auto & orientation = odom.pose.pose.orientation;
    if (odom.header.frame_id != world_frame_ || odom.child_frame_id != "car/base_link" ||
      stamp.sec < 0 || stamp.nanosec >= 1000000000u || (stamp.sec == 0 && stamp.nanosec == 0) ||
      !validGroundOrientation(orientation) || !std::isfinite(position.x) ||
      !std::isfinite(position.y) || !std::isfinite(odom.twist.twist.linear.x))
    {
      return;
    }
    car_x_ = position.x;
    car_y_ = position.y;
    car_yaw_ = groundYaw(orientation);
    odom_source_header_ = odom.header;
    // 当前车速 = 时间参数化的**起点速度**。不接它时 `a_acc_max` 在生产链上
    // 事实上永不生效（剖面凭空假设从静止起步），加速约束等于没有。
    car_speed_ = std::max(0.0, odom.twist.twist.linear.x);
    odom_stamp_ = rclcpp::Time(stamp);
    odom_valid_ = true;
  }

  void onGoal(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
  {
    goal_x_ = msg->pose.position.x;
    goal_y_ = msg->pose.position.y;
    goal_stamp_ = now();
    // **不**因为任意浮点变化就强制重规划：重规划交给 needReplan 的阈值判据
    // （对齐 ADR-0013 (f)：目标变化是离散事件，位移比较用阈值而非浮点相等）。
    if (!have_goal_) {
      have_goal_ = true;
      force_replan_ = true;
    }
  }

  // 输入是否新鲜。**负年龄一律拒绝**：仿真 reset / 时钟回跳后，reset 之前收到的输入
  // 会得到 `now - t < 0`；若只判 `<= limit`，旧输入会在新时刻被「重新包装」成新鲜数据。
  bool fresh(const rclcpp::Time & t, double limit_s) const
  {
    if (limit_s <= 0.0) {return true;}
    const double age = (now() - t).seconds();
    return age >= 0.0 && age <= limit_s;
  }

  // 与 RL 节点同口径：仅 GROUND_APPROACH 允许规划。
  bool authorized() const
  {
    if (!require_task_auth_) {return true;}
    if (!have_state_) {return false;}
    if (!fresh(state_stamp_, 3.0)) {return false;}
    return state_ == agc_msgs::msg::AgcTaskState::GROUND_APPROACH;
  }

  // 地图视图借用**本轮快照**（ADR-0057），供签名与不使用自车豁免的查询。
  planner::GridView gridView() const
  {
    planner::GridView g;
    if (!map_tick_) {return g;}
    g.cells = map_tick_->data.data();
    g.width = static_cast<int>(map_tick_->info.width);
    g.height = static_cast<int>(map_tick_->info.height);
    g.resolution = map_tick_->info.resolution;
    g.origin_x = map_tick_->info.origin.position.x;
    g.origin_y = map_tick_->info.origin.position.y;
    g.frame = map_tick_->header.frame_id;
    g.stamp_s = map_stamp_tick_.seconds();
    return g;
  }

  planner::ReplanPolicyConfig replanPolicyConfig() const
  {
    planner::ReplanPolicyConfig cfg;
    cfg.replan_guard_s = kReplanGuardS;
    cfg.replan_period_s = replan_period_s_;
    cfg.replan_retry_period_s = replan_retry_period_s_;
    cfg.replan_displacement_m = replan_displacement_m_;
    cfg.max_path_age_s = max_path_age_s_;
    cfg.signature_free_delta_cells = signature_free_delta_cells_;
    cfg.signature_blocked_delta_cells = signature_blocked_delta_cells_;
    cfg.plan_budget_optimization_s = plan_budget_optimization_s_;
    cfg.plan_budget_commit_s = plan_budget_commit_s_;
    cfg.map_growth_free_delta_cells = map_growth_free_delta_cells_;
    cfg.map_growth_search_budget_s = map_growth_search_budget_s_;
    cfg.replan_anchor_adaptive = replan_anchor_adaptive_;
    cfg.replan_anchor_commit_window_s = replan_anchor_commit_window_s_;
    cfg.replan_anchor_ahead_m = replan_anchor_ahead_m_;
    cfg.replan_anchor_react_s = replan_anchor_react_s_;
    cfg.replan_anchor_brake_accel = replan_anchor_brake_accel_;
    cfg.replan_anchor_margin_m = replan_anchor_margin_m_;
    cfg.replan_anchor_min_m = replan_anchor_min_m_;
    cfg.replan_anchor_max_m = replan_anchor_max_m_;
    cfg.rate_hz = rate_hz_;
    cfg.footprint_margin = params_.footprint_margin;
    return cfg;
  }

  // 延后提交允许的位姿漂移：车按本拍车速正常前进的位移 + 车体外扩裕量（ADR-0057）。
  double commitPoseTolerance(double elapsed_s) const
  {
    return planner::commitPoseTolerance(car_speed_, elapsed_s, rate_hz_, params_.footprint_margin);
  }

  // 把 goal 改选到最近的**可通行且离自车足够远**的位姿（ADR-0048 的目标改选一节）。
  // 几何判定在 `planner::projectGoalToPassable`（goal_projection.hpp，无 ROS 依赖）：
  // 车脚下唯一候选如实报 `at_car`，由 `tick` 按「已到位」发布退化路径。
  // **粘滞**（ADR-0048 的目标改选一节）：改选点一旦被采用就在后续拍沿用，
  // 除非它变得不可通行 / 超出投影半径 / 进了到位容差。没有这一层，同一原始 goal
  // 会随每 0.5 s 的栅格重建给出不同替代点，下游看到的是一个**每拍漂移的目标**。
  planner::GoalProjection projectGoal(const planner::GridView & grid)
  {
    planner::Pose2D raw;
    raw.x = goal_x_;
    raw.y = goal_y_;
    planner::Pose2D car;
    car.x = car_x_;
    car.y = car_y_;
    car.yaw = car_yaw_;
    const auto proj = planner::projectGoalToPassable(
      grid, raw, car, params_, goal_projection_max_m_, goal_tol_m_,
      have_projected_goal_ ? &projected_goal_ : nullptr);
    // 记录/清空粘滞状态：只有"确实改选且可用"的位姿才值得记住。
    if (proj.ok && proj.projected && !proj.at_car) {
      projected_goal_ = proj.pose;
      have_projected_goal_ = true;
    } else {
      have_projected_goal_ = false;
    }
    if (proj.ok && proj.projected && proj.at_car) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "goal 落在阻挡区（%.2f,%.2f）→ 唯一可通行点（%.2f,%.2f）就在自车 %.2f m 内 → 按已到位处理",
        raw.x, raw.y, proj.pose.x, proj.pose.y,
        std::hypot(proj.pose.x - car.x, proj.pose.y - car.y));
    } else if (proj.ok && proj.projected) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "goal 落在阻挡区（%.2f,%.2f）→ 投影到最近可通行点（%.2f,%.2f），偏移 %.2f m",
        raw.x, raw.y, proj.pose.x, proj.pose.y, proj.offset_m);
    } else if (!proj.ok) {
      // 半径内无可通行点：**不**外扩，交回原 goal 让规划器如实报 kGoalCollision。
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "goal（%.2f,%.2f）周围 %.1f m 内无可通行点 → 不投影，规划将如实失败",
        raw.x, raw.y, goal_projection_max_m_);
    }
    return proj;
  }

  bool needReplan(double now_s)
  {
    planner::ReplanTriggerInput in;
    in.now_s = now_s;
    in.force_replan = force_replan_;
    in.replan_requested = replan_requested_;
    in.last_attempt_ok = last_attempt_ok_;
    in.last_attempt_retryable = last_attempt_retryable_;
    in.have_plan = have_plan_;
    in.last_attempt_s = last_attempt_s_;
    in.last_commit_s = last_commit_s_;
    in.goal_x = goal_x_;
    in.goal_y = goal_y_;
    in.planned_goal_x = planned_goal_x_;
    in.planned_goal_y = planned_goal_y_;
    in.planned_signature = planned_signature_;
    const auto d = planner::evaluateReplanTrigger(
      in, replanPolicyConfig(), [this]() {return planner::computeMapSignature(gridView());});
    if (d.consume_force_replan) {force_replan_ = false;}
    if (d.consume_replan_request) {replan_requested_ = false;}
    if (!d.reason.empty()) {replan_reason_ = d.reason;}
    return d.should_replan;
  }

  // 一次锚点尝试的全部可观测事实（进 planner status）。
  struct AnchorAttempt
  {
    bool ok{false};
    std::string reject;
    double s_car{0.0}, ahead_m{0.0}, s_anchor{0.0};
    double lateral_m{0.0}, heading_err_rad{0.0}, remaining_m{0.0};
    planner::Pose2D anchor;
  };

  double anchorAheadFor(double speed) const
  {
    return planner::adaptiveAnchorAhead(speed, replanPolicyConfig());
  }

  AnchorAttempt prepareAnchor(const planner::GridView & grid, double now_s)
  {
    AnchorAttempt a;
    if (!replan_anchor_enabled_) {
      anchor_mode_ = "off";
      return a;
    }
    // 脱困/倒车后请求的恢复重规划必须从当前真实位姿无锚点重算（ADR-0054 / ADR-0065）。
    if (replan_reason_ == "recovery_requested") {
      anchor_mode_ = "skipped";
      anchor_reject_ = "recovery_requested";
      return a;
    }
    if (!have_plan_ || committed_path_.size() < 2 ||
      committed_arcs_.s.size() != committed_path_.size())
    {
      anchor_mode_ = "skipped";
      anchor_reject_ = "no_path";
      return a;
    }
    if (anchor_suspend_) {
      anchor_mode_ = "skipped";
      anchor_reject_ = "suspended";
      return a;
    }
    // 超龄路径只用来触发重规划，**不**作为可复用前缀（A1：路径超龄禁用锚定）。
    if (now_s - last_commit_s_ > max_path_age_s_) {
      anchor_mode_ = "rejected";
      anchor_reject_ = "stale_path";
      return a;
    }
    anchor_mode_ = "requested";
    planner::Pose2D car;
    car.x = car_x_;
    car.y = car_y_;
    car.yaw = car_yaw_;
    planner::ProjectionOptions popt;
    popt.bounded = has_progress_;
    popt.s_hint = path_progress_s_;
    popt.back_m = replan_track_back_m_;
    popt.forward_m = std::max(replan_track_fwd_m_, replan_anchor_max_m_);
    popt.max_lateral_error_m = replan_anchor_max_lateral_error_m_;
    popt.max_heading_error_rad = replan_anchor_max_heading_error_rad_;
    const planner::PathProjection pr = planner::projectOntoPath(
      committed_path_, committed_arcs_, car, popt);
    a.lateral_m = std::isfinite(pr.lateral_error_m) ? pr.lateral_error_m : -1.0;
    a.heading_err_rad = std::isfinite(pr.heading_error_rad) ? pr.heading_error_rad : -1.0;
    a.s_car = pr.s;
    if (pr.valid) {
      path_progress_s_ = pr.s;
      has_progress_ = true;
    }
    const double ahead = anchorAheadFor(car_speed_);
    const planner::AnchorDecision ad = planner::selectAnchor(
      committed_path_, committed_arcs_, pr, ahead, replan_anchor_min_remaining_m_);
    a.ahead_m = ad.ahead_m;
    a.s_anchor = ad.s_anchor;
    a.remaining_m = ad.remaining_m;
    anchor_ahead_m_ = ad.ahead_m;
    if (!ad.ok) {
      anchor_mode_ = "rejected";
      anchor_reject_ = ad.reject;
      return a;
    }
    a.anchor = ad.anchor;
    // 桥段：[当前投影点, 锚点] —— 它与新后缀受同样口径的 footprint / 未知复核。
    const std::vector<planner::Pose2D> bridge = planner::extractByArcLength(
      committed_path_, committed_arcs_, pr.s, ad.s_anchor, replan_anchor_bridge_step_m_);
    if (bridge.size() < 2) {
      anchor_mode_ = "rejected";
      anchor_reject_ = "bridge_too_short";
      return a;
    }
    const planner::SweepReport band = planner::classifySweep(
      grid, bridge, params_.footprint_half_length, params_.footprint_half_width,
      params_.footprint_margin);
    anchor_bridge_m_ = ad.s_anchor - pr.s;
    if (!band.ok()) {
      anchor_mode_ = "rejected";
      anchor_reject_ = (band.worst == planner::SweepBand::kBlocked) ?
        "bridge_blocked" : "bridge_unknown";
      return a;
    }
    a.ok = true;
    return a;
  }

  void commitPath(const std::vector<planner::Pose2D> & poses, double now_s)
  {
    committed_path_ = poses;
    committed_arcs_ = planner::buildArcLengthTable(poses);
    path_progress_s_ = 0.0;
    has_progress_ = false;
    last_commit_s_ = now_s;
    ++path_version_;
    have_plan_ = true;
  }

  void clearCommittedPath()
  {
    committed_path_.clear();
    committed_arcs_ = planner::ArcLengthTable{};
    path_progress_s_ = 0.0;
    has_progress_ = false;
    have_plan_ = false;
  }

  static double pathLengthOf(const std::vector<planner::Pose2D> & poses)
  {
    double len = 0.0;
    for (size_t i = 1; i < poses.size(); ++i) {
      len += std::hypot(poses[i].x - poses[i - 1].x, poses[i].y - poses[i - 1].y);
    }
    return len;
  }

  GroundMapFootprint groundFootprint() const
  {
    return {
      car_x_, car_y_, car_yaw_, params_.footprint_half_length, params_.footprint_half_width,
      odom_source_header_.stamp, odom_source_header_.frame_id};
  }

  planner::GridView planningGrid(const GroundMapFootprint & body, const rclcpp::Time & stamp)
  {
    auto grid = gridView();
    if (odom_valid_ && grid.frame == world_frame_) {
      grid.cells = ground_map_view_.cells(
        *map_tick_, ground_snapshot_tick_.get(), body, stamp.nanoseconds());
    }
    return grid;
  }

  bool startPassable(const planner::GridView & grid, const GroundMapFootprint & body) const
  {
    return planner::startPosePassable(
      grid, {body.x, body.y, body.yaw}, body.half_length, body.half_width,
      params_.footprint_margin);
  }

  bool startBlockedByKnownRisk(
    const planner::GridView & grid, const GroundMapFootprint & body) const
  {
    return planner::startPoseBlockedByKnownRisk(
      grid, {body.x, body.y, body.yaw}, body.half_length, body.half_width,
      params_.footprint_margin);
  }

  static void applyPathValidation(
    planner::PathResult & result, planner::HybridAstarSe2Planner::ValidateResult valid)
  {
    result.curvature = std::move(valid.curvature);
    result.speed_profile = std::move(valid.time_param.profile);
    result.clearance_min_m = valid.clearance_min;
    result.max_curvature = valid.time_param.max_curvature;
    result.max_linear_accel = valid.time_param.max_linear_accel;
    result.max_linear_decel = valid.time_param.max_linear_decel;
    result.max_angular_accel = valid.time_param.max_angular_accel;
    result.max_angular_velocity = valid.time_param.max_angular_velocity;
    result.final_path_points = static_cast<int>(result.poses.size());
    result.path_length_m = pathLengthOf(result.poses);
  }

  void resumeDeferredCommit(const rclcpp::Time & tick_stamp)
  {
    auto & candidate = *deferred_commit_;
    rclcpp::Time commit_stamp = tick_stamp;
    const auto elapsed_wall = [&candidate]() {
        // wall_clock_ok: realtime-only deferred commit deadline and pose tolerance.
        return std::chrono::duration<double>(
          std::chrono::steady_clock::now() - candidate.started).count();
      };
    const auto evidence_expired = [&](const rclcpp::Time & stamp) {
        return (stamp - candidate.wait_started).seconds() >= start_evidence_wait_s_;
      };
    auto & result = candidate.result;
    const auto & start = result.poses.front();
    if (wallBudget() ? elapsed_wall() + plan_budget_commit_s_ >= plan_budget_s_ :
      evidence_expired(tick_stamp))
    {
      result.success = false;
      result.failure = planner::PlanFailure::kMapStale;
      result.detail = wallBudget() ? "no fresh self occlusion snapshot within the commit budget" :
        "no fresh self occlusion snapshot within the commit evidence wait";
    } else if (replan_requested_ ||
      std::hypot(goal_x_ - candidate.goal_x, goal_y_ - candidate.goal_y) > replan_displacement_m_ ||
      std::hypot(car_x_ - start.x, car_y_ - start.y) > commitPoseTolerance(
      wallBudget() ? elapsed_wall() : tick_stamp.seconds() - candidate.request_stamp))
    {
      result.success = false;
      result.failure = planner::PlanFailure::kValidationFailed;
      result.detail = "pose or goal moved while waiting for self occlusion evidence";
    } else {
      const auto body = groundFootprint();
      planner::PlannerSnapshot verify;
      verify.grid = planningGrid(body, tick_stamp);
      if (!startPassable(verify.grid, body)) {return;}
      const bool used_self_occlusion = verify.grid.cells != map_tick_->data.data();
      if (used_self_occlusion &&
        rclcpp::Time(ground_snapshot_tick_->observation_stamp) <= candidate.observation_stamp)
      {
        return;
      }
      verify.params = params_;
      verify.start_speed = car_speed_;
      // **截断到车当前位置**，而不是把首点挪到新车位（后者会让首段与第二点错位，
      // 实测曲率 4.2 /m → 整次规划作废）。车已走过的前缀不再进入发布路径。
      planner::Pose2D car_pose;
      car_pose.x = body.x;
      car_pose.y = body.y;
      car_pose.yaw = body.yaw;
      const auto arcs_now = planner::buildArcLengthTable(result.poses);
      planner::ProjectionOptions popt;
      popt.max_lateral_error_m = params_.footprint_margin;
      popt.max_heading_error_rad = commit_pose_heading_tol_rad_;
      const auto realigned = planner::alignPathToPose(
        result.poses, arcs_now, car_pose, popt, params_.resample_spacing_m);
      if (!realigned.ok) {
        result.success = false;
        result.failure = planner::PlanFailure::kValidationFailed;
        result.detail = "pose moved off the planned path (" + realigned.reject + ")";
      } else {
        result.poses = realigned.poses;
        auto valid = planner::HybridAstarSe2Planner::validatePath(verify, result.poses);
        if (!valid.ok) {
          result.success = false;
          result.failure = valid.failure;
          result.detail = "fresh snapshot revalidation: " + valid.detail;
        } else {
          applyPathValidation(result, std::move(valid));
          result.map_signature = planner::blockedSignature(verify.grid);
          result.detail = "committed after fresh self occlusion revalidation";
        }
      }
      commit_stamp = now();
      if (result.success && ((wallBudget() ? elapsed_wall() >= plan_budget_s_ :
        evidence_expired(commit_stamp)) || (used_self_occlusion &&
        !GroundMapSnapshotView::fresh(*ground_snapshot_tick_, body, commit_stamp.nanoseconds()))))
      {
        result.success = false;
        result.failure = planner::PlanFailure::kMapStale;
        result.detail = "self occlusion evidence expired during commit revalidation";
      }
    }
    auto completed = std::move(candidate);
    deferred_commit_.reset();
    finishPlan(completed.result, commit_stamp, completed.request_stamp, completed.started);
  }

  void tick()
  {
    const rclcpp::Time tick_stamp = now();
    const double now_s = tick_stamp.seconds();

    // Keep this tick's grid and odometry alive while callbacks receive new samples.
    uint64_t reset_seq;
    GroundOdomState::ConstSharedPtr odom_tick;
    {
      std::lock_guard<std::mutex> guard(input_mutex_);
      reset_seq = clock_reset_seq_.load(std::memory_order_acquire);
      odom_tick = latest_odom_;
      map_tick_ = map_;
      ground_snapshot_tick_ = ground_snapshot_;
      map_stamp_tick_ = map_stamp_;
      map_growth_delta_tick_ = map_growth_free_delta_;
      have_map_tick_ = have_map_;
      map_valid_tick_ = map_valid_ && map_epoch_ && *map_epoch_ == reset_epoch_;
      map_mode_tick_ = map_mode_;
    }
    useOdom(odom_tick);
    if (reset_seq != seen_clock_reset_seq_) {
      seen_clock_reset_seq_ = reset_seq;
      deferred_start_.reset();
      deferred_commit_.reset();
      clearCommittedPath();
      have_plan_ = false;
      force_replan_ = true;
      last_commit_s_ = 0.0;
      last_attempt_s_ = 0.0;
    }

    // episode 边界：离开 GROUND_APPROACH（reset / 终态）即作废旧路径前缀 —— 锚点不跨 episode。
    if (have_state_ && state_ != last_task_state_) {
      if (state_ != agc_msgs::msg::AgcTaskState::GROUND_APPROACH) {
        clearCommittedPath();
        anchor_suspend_ = true;
      } else {
        // 进入可规划态：从当前位姿重算，不复用上一 episode 的路径。
        force_replan_ = true;
        failed_attempts_ = 0;        // 新 episode 的失败计数独立
        replan_requested_ = false;   // 上一 episode 的恢复请求不得跨 episode 生效
      }
      last_task_state_ = state_;
    }

    // ---- 输入前置：任一不满足就**不发**（不重发旧路径刷新 stamp）----
    //
    // **每一次拒绝都要能归因**：早先这里是一串裸 `return`，结果整链实跑时规划器
    // 一次都没发布，日志里也看不出卡在哪一项 —— 与「失败必须显式可解释」直接冲突。
    // 现在每项拒绝都记一条**节流**诊断（原因变化时才打），既不刷屏也能定位。
    const char * blocked = nullptr;
    if (!have_map_tick_) {blocked = "no_map";}
    else if (!map_tick_) {blocked = "map_invalid_size";}
    else if (!have_odom_) {blocked = "no_odom";}
    else if (!odom_valid_) {blocked = "odom_valid_false";}
    else if (!have_goal_) {blocked = "no_goal";}
    else if (!fresh(odom_stamp_, odom_timeout_s_)) {blocked = "odom_stale";}
    else if (!fresh(goal_stamp_, goal_timeout_s_)) {blocked = "goal_stale";}
    else if (!map_valid_tick_) {blocked = "map_valid_false";}
    else if (have_goal_info_ && !goal_info_valid_) {blocked = "goal_info_invalid";}
    else if (!authorized()) {blocked = "not_authorized";}
    else if (!fresh(map_stamp_tick_, map_timeout_s_)) {blocked = "map_stale";}
    if (blocked != nullptr) {
      deferred_start_.reset();
      deferred_commit_.reset();
      logBlocked(blocked);
      return;
    }
    last_blocked_reason_.clear();

    if (deferred_commit_) {
      resumeDeferredCommit(tick_stamp);
      return;
    }

    // wall_clock_ok: 规划算力预算与耗时统计
    auto t_begin = std::chrono::steady_clock::now();
    double request_stamp = now_s;
    const bool resumed_start = deferred_start_.has_value();
    if (resumed_start) {
      const auto & waiting = *deferred_start_;
      request_stamp = waiting.request_stamp;
      const double waited = (tick_stamp - waiting.wait_started).seconds();
      // 等待上限**就是** `start_evidence_wait_s_`：它是独立的等待窗，不是「预算减去
      // 后续两段」的余数 —— 后者在 0.6 s 窗下会恒为负，等于当场判超时。
      if (waited >= start_evidence_wait_s_) {
        planner::PathResult timeout;
        // **独立的失败码**：证据缺口不是搜索超时（ADR-0057 (a)）。混用会让
        // 「等了多久证据」与「搜索跑了多久」在指标上无法区分。
        timeout.failure = planner::PlanFailure::kStartEvidenceMissing;
        timeout.detail = "no usable paired start snapshot within the start evidence wait";
        start_snapshot_wait_ms_ = waited * 1000.0;
        const auto wait_wall_started = waiting.started;
        deferred_start_.reset();
        finishPlan(timeout, tick_stamp, request_stamp, wait_wall_started);
        return;
      }
      const auto body = groundFootprint();
      if (!odom_valid_)
      {
        return;
      }
      const auto grid = planningGrid(body, tick_stamp);
      const bool passable = startPassable(grid, body);
      if (!passable && !startBlockedByKnownRisk(grid, body)) {return;}
      start_snapshot_wait_ms_ = waited * 1000.0;
      const auto wait_wall_started = waiting.started;
      deferred_start_.reset();
      if (!passable) {
        const auto center = planner::classifyPlanningCell(
          planner::cellValueAtWorld(grid, body.x, body.y));
        planner::PathResult failure;
        failure.failure = center == planner::CellBand::kFree ?
          planner::PlanFailure::kStartCollision : planner::PlanFailure::kStartNotFree;
        failure.detail = "known risk at start while waiting for self occlusion evidence";
        finishPlan(failure, tick_stamp, request_stamp, wait_wall_started);
        return;
      }
    } else {
      if (!needReplan(now_s)) {return;}
      start_snapshot_wait_ms_ = 0.0;
    }

    // ---- 已到位：发布退化但合法的 2 点同点路径 ----
    const auto commit_arrival = [&](const std::string & reason) {
        anchor_mode_ = "skipped";
        anchor_reject_ = reason;
        const rclcpp::Time commit_stamp = now();
        publishDegeneratePath(commit_stamp);
        planned_goal_x_ = goal_x_;
        planned_goal_y_ = goal_y_;
        planned_car_x_ = car_x_;
        planned_car_y_ = car_y_;
        planned_signature_ = planner::computeMapSignature(gridView());
        clearCommittedPath();          // 退化路径没有可复用前缀
        have_plan_ = true;
        last_commit_s_ = commit_stamp.seconds();
        last_attempt_s_ = request_stamp;
        last_attempt_ok_ = true;
        last_plan_wall_ms_ = 0.0;
        publishStatus(nullptr, reason);
      };
    const double dist_to_goal = std::hypot(goal_x_ - car_x_, goal_y_ - car_y_);
    if (dist_to_goal <= goal_tol_m_) {
      commit_arrival("arrived");
      return;
    }

    // 锚点切换仅改变搜索起点，自车遮挡仍按本拍里程计位姿验证。
    planner::PlannerSnapshot snap;
    const auto body = groundFootprint();
    snap.grid = planningGrid(body, tick_stamp);
    planning_map_stamp_ns_ = map_stamp_tick_.nanoseconds();
    const bool checked_self_occlusion = snap.grid.cells != map_tick_->data.data();
    planning_self_map_stamp_ns_ = ground_snapshot_tick_ ?
      rclcpp::Time(ground_snapshot_tick_->map.header.stamp).nanoseconds() : 0;
    planning_self_observation_stamp_ns_ = ground_snapshot_tick_ ?
      rclcpp::Time(ground_snapshot_tick_->observation_stamp).nanoseconds() : 0;
    planning_self_used_ = checked_self_occlusion;
    snap.start.x = car_x_;
    snap.start.y = car_y_;
    snap.start.yaw = car_yaw_;
    // goal 投影：目标机在高空飞越障碍，其正下方未必可通行。
    // 这里把 goal 挪到最近的**可通行**格（半径 goal_projection_max_m_ 内），
    // 使「跟随目标」在地面语义上成立（ADR-0013）。
    const planner::GoalProjection projection = projectGoal(snap.grid);
    if (projection.ok && projection.at_car) {
      // 原 goal 不可通行，唯一可通行点就在车脚下：再算必然是一条失败短路径。
      commit_arrival("arrived_projected");
      return;
    }
    snap.goal.x = projection.pose.x;
    snap.goal.y = projection.pose.y;
    // 用投影给出的**到达航向**（与搜索收尾同式）。置 0 会造出"未填"的正东占位，
    // 让搜索按一个不存在的约束去判 footprint —— 见 goal_projection.hpp 的 travelYaw。
    snap.goal.yaw = projection.pose.yaw;
    snap.goal_valid = have_goal_info_ ? goal_info_valid_ : true;
    snap.authorized = authorized();
    snap.params = params_;
    snap.start_speed = car_speed_;
    snap.replan_reason = replan_reason_;

    // ---- 连续锚点（A1/A2；默认开启，失败即回退当前位姿重算）----
    anchor_mode_ = "off";
    anchor_reject_.clear();
    anchor_ahead_m_ = 0.0;
    anchor_bridge_m_ = 0.0;
    anchor_seam_jump_rad_ = 0.0;
    anchor_lateral_m_ = 0.0;
    if (anchor_suspend_ && planner::shouldReleaseAnchorSuspend(replan_reason_)) {
      anchor_suspend_ = false;
    }
    const AnchorAttempt anchor = prepareAnchor(snap.grid, now_s);
    anchor_ahead_m_ = anchor.ahead_m;
    anchor_lateral_m_ = anchor.lateral_m;

    // 端到端硬预算：快照 / 预处理 / 搜索 / 优化 / 锚点回退 / 提交复核共用一个 deadline。
    // 内部两段预算只是这段预算的**分配**，任一段用完即整次失败（不发布半成品）。
    const auto elapsed = [&t_begin]() {
        // wall_clock_ok: 规划算力耗时统计
        return std::chrono::duration<double>(
          std::chrono::steady_clock::now() - t_begin).count();
      };
    const auto remaining = [&]() {return plan_budget_s_ - elapsed();};
    const auto policy_cfg = replanPolicyConfig();
    const auto anchor_commit_rejection = [&](const rclcpp::Time & stamp) -> const char * {
        if (planner::anchorCommitExpired((stamp - tick_stamp).seconds(), elapsed(), wallBudget(),
          policy_cfg))
        {
          return "commit_window_expired";
        }
        if (checked_self_occlusion &&
          !GroundMapSnapshotView::fresh(*ground_snapshot_tick_, body, stamp.nanoseconds()))
        {
          return "anchor_snapshot_stale";
        }
        return nullptr;
      };
    if (wallBudget()) {
      const auto budget = planner::allocatePlanBudget(
        remaining(), params_.search_time_budget_s, params_.optimization_time_budget_s,
        map_growth_delta_tick_, policy_cfg);
      snap.params.search_time_budget_s = budget.search_budget_s;
      snap.params.optimization_time_budget_s = budget.optimization_budget_s;
    } else if (map_growth_delta_tick_ >= map_growth_free_delta_cells_) {
      snap.params.max_expanded_nodes = map_growth_max_expanded_nodes_;
    }
    planner::PathResult result;
    bool anchor_plan_failed = false;
    if (anchor.ok) {
      planner::PlannerSnapshot anchor_snap = snap;
      anchor_snap.start = anchor.anchor;
      // 后缀的起速**不套用当前车速**：旧前缀的剖面不进入 Path，锚点处的切向速度
      // 无法如实给出，取 0（保守）。整条拼接路径的可行性由下面的复核按真实车速判定。
      anchor_snap.start_speed = 0.0;
      anchor_snap.replan_reason = replan_reason_ + "+anchor";
      bool have_anchor_budget = true;
      if (wallBudget()) {
        auto & search = anchor_snap.params.search_time_budget_s;
        auto & optimization = anchor_snap.params.optimization_time_budget_s;
        const double work = std::min(remaining(), replan_anchor_commit_window_s_ - elapsed()) -
          plan_budget_commit_s_;
        have_anchor_budget = work > 0.0 && search > 0.0;
        if (have_anchor_budget) {
          const double scale = std::min(1.0, work / (search + optimization));
          search *= scale;
          optimization *= scale;
        }
      }
      if (have_anchor_budget) {result = planner_->plan(anchor_snap);}
      if (result.success) {
        const planner::PathAssembly asm_res = planner::assemblePath(
          committed_path_, committed_arcs_, anchor.s_car, anchor.s_anchor, result.poses,
          replan_anchor_bridge_step_m_, params_.seam_heading_tol_rad);
        anchor_bridge_m_ = asm_res.bridge_length_m;
        anchor_seam_jump_rad_ = asm_res.seam_heading_jump_rad;
        if (!asm_res.ok) {
          anchor_reject_ = asm_res.reject;
        } else {
          // 拼接路径必须走**与规划器相同**的发布前复核（footprint / 走廊 / 曲率 /
          // 时间参数化按真实车速），而不是在节点里另写一套更松的检查。
          auto val = planner::HybridAstarSe2Planner::validatePath(snap, asm_res.poses);
          if (const char * reject = anchor_commit_rejection(now())) {
            anchor_reject_ = reject;
          } else if (val.ok) {
            result.poses = asm_res.poses;
            applyPathValidation(result, std::move(val));
            result.detail += "; anchored bridge";
            anchor_mode_ = "accepted";
          } else {
            anchor_reject_ = "assembled_invalid: " + val.detail;
          }
        }
      } else {
        anchor_reject_ = have_anchor_budget ?
          std::string("suffix_") + planner::toString(result.failure) : "commit_window_expired";
      }
      if (anchor_mode_ != "accepted") {
        anchor_mode_ = "rejected";
        anchor_plan_failed = true;
        // 本世代不再锚定：下一次从当前位姿重算（拼接失败不得发布半成品）。
        anchor_suspend_ = true;
      }
    } else {
      // 锚点未启用 / 未满足条件：按现行口径从当前位姿规划（不改原有行为）。
      result = planner_->plan(snap);
    }

    if (anchor_plan_failed && !wallBudget()) {
      // The anchored suffix and fallback share one expansion quota. As in realtime, fallback
      // does not run the optimizer a second time; it still passes all safety checks.
      const int expanded = result.expanded_nodes;
      const int left = snap.params.max_expanded_nodes - expanded;
      if (left > 0) {
        planner::PlannerSnapshot fb = snap;
        fb.params.max_expanded_nodes = left;
        fb.params.optimization_enabled = false;
        fb.replan_reason = replan_reason_ + "+fallback";
        result = planner_->plan(fb);
        result.expanded_nodes += expanded;
      } else {
        result.success = false;
        result.failure = planner::PlanFailure::kSearchExhausted;
        result.outcome = planner::PlanOutcome::kFailure;
        result.detail = "anchor rejected and fallback expansion limit exhausted";
      }
    } else if (anchor_plan_failed) {
      // 回退**共用**同一个 deadline（不连跑两个完整搜索），并给提交复核留出余量。
      const double left = remaining() - plan_budget_commit_s_;
      if (left > 0.05) {
        planner::PlannerSnapshot fb = snap;
        fb.params.search_time_budget_s = std::min(left, snap.params.search_time_budget_s);
        fb.params.optimization_time_budget_s = 0.0;
        fb.params.optimization_enabled = false;
        fb.replan_reason = replan_reason_ + "+fallback";
        result = planner_->plan(fb);
      } else {
        result.success = false;
        result.failure = planner::PlanFailure::kSearchTimeout;
        result.detail = "anchor rejected and fallback budget exhausted";
      }
    }

    // 端到端超时：**不发布**、不刷新旧路径戳（旧路径按自己的提交时刻继续计龄）。
    // 内部两段预算各自满足也可能整次超时（锚点回退 + 拼接复核都要时间）。
    if (result.success && wallBudget() && elapsed() > plan_budget_s_) {
      result.success = false;
      result.failure = planner::PlanFailure::kSearchTimeout;
      result.detail = "end-to-end budget " + std::to_string(plan_budget_s_) +
        " s exhausted at " + std::to_string(elapsed()) + " s";
    }

    const rclcpp::Time commit_stamp = now();
    if (result.success && anchor_mode_ == "accepted") {
      if (const char * reject = anchor_commit_rejection(commit_stamp)) {
        anchor_mode_ = "rejected";
        anchor_reject_ = reject;
        anchor_suspend_ = true;
        result.success = false;
        result.failure = planner::PlanFailure::kValidationFailed;
        result.detail = reject;
      }
    }
    if (!resumed_start && odom_valid_ &&
      snap.grid.frame == world_frame_ &&
      (result.failure == planner::PlanFailure::kStartNotFree ||
      result.failure == planner::PlanFailure::kStartCollision) &&
      !startPassable(snap.grid, body) && !startBlockedByKnownRisk(snap.grid, body))
    {
      deferred_start_ = DeferredStart{t_begin, tick_stamp, request_stamp};
      RCLCPP_INFO(
        get_logger(), "起步等待有效的自车遮挡快照（%s）", planner::toString(result.failure));
      return;
    }
    if (result.success && checked_self_occlusion &&
      !GroundMapSnapshotView::fresh(*ground_snapshot_tick_, body, commit_stamp.nanoseconds()))
    {
      deferred_commit_ = DeferredCommit{
        std::move(result), t_begin, commit_stamp, request_stamp,
        rclcpp::Time(ground_snapshot_tick_->observation_stamp),
        goal_x_, goal_y_};
      return;
    }
    finishPlan(result, commit_stamp, request_stamp, t_begin);
  }

  void finishPlan(
    const planner::PathResult & result, const rclcpp::Time & commit_stamp, double request_stamp,
    // wall_clock_ok: 规划墙钟耗时统计参数
    std::chrono::steady_clock::time_point started)
  {
    // wall_clock_ok: 规划墙钟耗时统计
    last_plan_wall_ms_ = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - started).count() * 1e3;
    last_attempt_s_ = request_stamp;
    last_attempt_ok_ = result.success;
    const auto body = groundFootprint();
    last_attempt_retryable_ = planner::isRetryablePlanFailure(
      result, gridView(), {body.x, body.y, body.yaw},
      body.half_length, body.half_width, params_.footprint_margin, goal_x_, goal_y_);

    if (!result.success) {
      // 规划失败 → **不发布**（ADR-0013）。由消费侧 `path.max_age_s` 过期门零速。
      //
      // 为什么不再画"粗略直线"：那是**几何上可能穿障**的伪造路径，会把
      // "规划器失败"伪装成"有路径"，同时污染 `goal_consistency` 语义。
      // 真正该做的事在**搜索层**：`kBestApproach` 兜底会把车推到离 goal 最近的
      // **真实可通行节点**（见 kinodynamic_search.hpp），失败时才有真实路径可用。
      //
      // 等待类失败**不**计入 `consecutive_failures_`：它的语义是「路径规划反复
      // 失败到需要恢复」，而输入缺口既不是搜索失败，也不该触发恢复（ADR-0054）。
      if (!last_attempt_retryable_) {++consecutive_failures_;}
      ++failed_attempts_;
      publishStatus(&result, replan_reason_);
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "规划失败 %s（%s）expanded=%d %.0fms 连续失败=%d anchor=%s/%s",
        planner::toString(result.failure), result.detail.c_str(),
        result.expanded_nodes, result.planning_time_s * 1e3, consecutive_failures_,
        anchor_mode_.c_str(), anchor_reject_.c_str());
      return;
    }

    {
      std::lock_guard<std::mutex> guard(input_mutex_);
      if (seen_clock_reset_seq_ != clock_reset_seq_.load(std::memory_order_acquire) ||
        !latest_odom_ || !latest_odom_->valid)
      {
        return;
      }
      publishPath(result, commit_stamp);
    }
    planned_goal_x_ = goal_x_;
    planned_goal_y_ = goal_y_;
    planned_car_x_ = car_x_;
    planned_car_y_ = car_y_;
    planned_signature_ = planner::computeMapSignature(gridView());
    commitPath(result.poses, commit_stamp.seconds());
    consecutive_failures_ = 0;
    publishStatus(&result, replan_reason_);

    RCLCPP_INFO(
      get_logger(),
      "规划成功 %s：%d 点（搜索 %d）%.1f m，%.0f ms，expanded=%d，"
      "离障 %.2f m，最大曲率 %.3f，optimization=%s(%d 次, %.0f ms)，reason=%s，"
      "anchor=%s/%s bridge=%.2fm seam=%.3frad rev=%d",
      planner::toString(result.outcome), result.final_path_points,
      result.raw_path_points, result.path_length_m, result.planning_time_s * 1e3,
      result.expanded_nodes,
      std::isfinite(result.clearance_min_m) ? result.clearance_min_m : -1.0,
      result.max_curvature,
      result.optimization_stopped_reason.empty() ? "-" :
      result.optimization_stopped_reason.c_str(),
      result.optimization_iterations, result.optimization_time_s * 1e3,
      replan_reason_.c_str(),
      anchor_mode_.c_str(), anchor_reject_.empty() ? "-" : anchor_reject_.c_str(),
      anchor_bridge_m_, anchor_seam_jump_rad_, path_version_);
  }

  // 前置拒绝的原因变化时才打一条（20 Hz 下不刷屏，但转变可见）。
  void logBlocked(const std::string & reason)
  {
    if (reason == last_blocked_reason_) {return;}
    last_blocked_reason_ = reason;
    RCLCPP_WARN(
      get_logger(), "规划前置拒绝：%s（map=%d odom=%d goal=%d state=%d）—— 本拍不发布",
      reason.c_str(), have_map_tick_ ? 1 : 0, have_odom_ ? 1 : 0, have_goal_ ? 1 : 0,
      static_cast<int>(state_));
  }

  // `stamp` 必须是**真正提交**的时刻（与 `last_commit_s_` 同一个数），
  // 不是发布时刻、更不是 tick 开始时刻：消费端按 stamp 判龄，
  // 用发布时刻打戳会把一次 3 s 的搜索伪装成"刚生成的路径"。
  void publishPath(const planner::PathResult & result, const rclcpp::Time & stamp)
  {
    nav_msgs::msg::Path path;
    path.header.stamp = stamp;
    path.header.frame_id = world_frame_;
    path.poses.reserve(result.poses.size());
    for (const planner::Pose2D & p : result.poses) {
      geometry_msgs::msg::PoseStamped ps;
      ps.header = path.header;
      ps.pose.position.x = p.x;
      ps.pose.position.y = p.y;
      ps.pose.position.z = 0.0;
      ps.pose.orientation.x = 0.0;
      ps.pose.orientation.y = 0.0;
      ps.pose.orientation.z = std::sin(0.5 * p.yaw);
      ps.pose.orientation.w = std::cos(0.5 * p.yaw);
      path.poses.push_back(ps);
    }
    last_published_path_stamp_ns_ = stamp.nanoseconds();
    path_pub_->publish(path);
  }

  // 已到位：2 点同点位路径（保持「路径存在且末端==goal」，消费侧据此判完成）。
  void publishDegeneratePath(const rclcpp::Time & stamp)
  {
    nav_msgs::msg::Path path;
    path.header.stamp = stamp;
    path.header.frame_id = world_frame_;
    for (int i = 0; i < 2; ++i) {
      geometry_msgs::msg::PoseStamped ps;
      ps.header = path.header;
      ps.pose.position.x = car_x_;
      ps.pose.position.y = car_y_;
      ps.pose.position.z = 0.0;
      ps.pose.orientation.z = std::sin(0.5 * car_yaw_);
      ps.pose.orientation.w = std::cos(0.5 * car_yaw_);
      path.poses.push_back(ps);
    }
    last_published_path_stamp_ns_ = stamp.nanoseconds();
    path_pub_->publish(path);
  }

  // 诊断 JSON（非命令型；字段稳定后另立接口决策 —— ADR-0048）。
  void publishStatus(const planner::PathResult * result, const std::string & reason)
  {
    std::string json = "{";
    json += "\"algorithm\":\"" + escapeJson(planner_ ? planner_->name() : planner_algorithm_) + "\"";
    json += ",\"budget_mode\":\"" + std::string(wallBudget() ? "wall_time" : "expansions") + "\"";
    if (result != nullptr) {
      json += ",\"success\":" + std::string(result->success ? "true" : "false");
      json += ",\"failure\":\"" + std::string(planner::toString(result->failure)) + "\"";
      json += ",\"outcome\":\"" + std::string(planner::toString(result->outcome)) + "\"";
      json += ",\"frontier_detour\":" + std::string(result->frontier_detour ? "true" : "false");
      if (result->success && last_published_path_stamp_ns_ > 0) {
        json += ",\"path_stamp_ns\":" + std::to_string(last_published_path_stamp_ns_);
        json += ",\"goal_x\":" + planner::fmt(planned_goal_x_);
        json += ",\"goal_y\":" + planner::fmt(planned_goal_y_);
      }
      json += ",\"planning_time_ms\":" + std::to_string(result->planning_time_s * 1e3);
      json += ",\"expanded_nodes\":" + std::to_string(result->expanded_nodes);
      json += ",\"raw_path_points\":" + std::to_string(result->raw_path_points);
      json += ",\"final_path_points\":" + std::to_string(result->final_path_points);
      json += ",\"path_length_m\":" + std::to_string(result->path_length_m);
      // `inf` 不是合法 JSON：无阻挡时应为 null（fmt 对非有限值给 null）。
      json += ",\"clearance_min_m\":" + planner::fmt(result->clearance_min_m);
      json += ",\"max_curvature\":" + std::to_string(result->max_curvature);
      json += ",\"max_linear_accel\":" + std::to_string(result->max_linear_accel);
      json += ",\"max_linear_decel\":" + std::to_string(result->max_linear_decel);
      json += ",\"max_angular_accel\":" + std::to_string(result->max_angular_accel);
      json += ",\"max_angular_velocity\":" + std::to_string(result->max_angular_velocity);
      // 优化阶段：是否起跑、耗时、迭代数、**为什么没被采用**（回退必须可观测）。
      json += ",\"optimization_ran\":" +
        std::string(result->optimization_ran ? "true" : "false");
      json += ",\"optimization_time_ms\":" + std::to_string(result->optimization_time_s * 1e3);
      json += ",\"optimization_iterations\":" +
        std::to_string(result->optimization_iterations);
      json += ",\"optimization_stopped_reason\":\"" +
        escapeJson(result->optimization_stopped_reason) + "\"";
      json += ",\"detail\":\"" + escapeJson(result->detail) + "\"";
    } else {
      json += ",\"success\":true,\"failure\":\"none\"";
    }
    json += ",\"replan_reason\":\"" + escapeJson(reason) + "\"";
    json += ",\"start_speed_mps\":" + std::to_string(car_speed_);
    json += ",\"consecutive_failures\":" + std::to_string(consecutive_failures_);
    // 连续失败之外的**累计失败次数**与最近一次恢复请求（供恢复 FSM/回放对账）。
    json += ",\"failed_attempts\":" + std::to_string(failed_attempts_);
    json += ",\"replan_requests\":" + std::to_string(replan_requests_);
    json += ",\"last_replan_request\":\"" + escapeJson(last_replan_request_) + "\"";
    // 连续锚点：请求 / 接受 / 拒绝 + 拒绝原因 + 桥段与接缝事实（非命令型诊断）。
    json += ",\"path_revision\":" + std::to_string(path_version_);
    json += ",\"anchor_mode\":\"" + escapeJson(anchor_mode_) + "\"";
    json += ",\"anchor_reject\":\"" + escapeJson(anchor_reject_) + "\"";
    json += ",\"anchor_ahead_m\":" + planner::fmt(anchor_ahead_m_);
    json += ",\"anchor_bridge_m\":" + planner::fmt(anchor_bridge_m_);
    json += ",\"anchor_seam_jump_rad\":" + planner::fmt(anchor_seam_jump_rad_);
    json += ",\"anchor_lateral_m\":" + planner::fmt(anchor_lateral_m_);
    json += ",\"plan_wall_ms\":" + planner::fmt(last_plan_wall_ms_);
    json += ",\"start_snapshot_wait_ms\":" + planner::fmt(start_snapshot_wait_ms_);
    // 重试节拍与地图铺开度：让「为什么这么久没出路径」在诊断里可归因
    // （等待类失败用快节拍、地图仍在铺开时搜索被压缩）。
    json += ",\"retryable_failure\":" +
      std::string(last_attempt_retryable_ ? "true" : "false");
    json += ",\"map_growth_free_delta\":" + std::to_string(map_growth_delta_tick_);
    json += ",\"map_source_mode\":" + std::to_string(map_mode_tick_);
    json += ",\"planning_map_stamp_ns\":" + std::to_string(planning_map_stamp_ns_);
    json += ",\"planning_self_map_stamp_ns\":" + std::to_string(planning_self_map_stamp_ns_);
    json += ",\"planning_self_observation_stamp_ns\":" +
      std::to_string(planning_self_observation_stamp_ns_);
    json += ",\"planning_self_used\":" + std::string(planning_self_used_ ? "true" : "false");
    json += ",\"anchor_suspended\":" +
      std::string(anchor_suspend_ ? "true" : "false");
    json += ",\"map_signature\":\"" +
      planner::blockedSignature(gridView()) + "\"";
    json += "}";

    std_msgs::msg::String msg;
    msg.data = json;
    status_pub_->publish(msg);
  }

  static std::string escapeJson(const std::string & s)
  {
    std::string out;
    out.reserve(s.size());
    for (char c : s) {
      if (c == '"' || c == '\\') {
        out += '\\';
        out += c;
      } else if (static_cast<unsigned char>(c) < 0x20) {
        continue;
      } else {
        out += c;
      }
    }
    return out;
  }

  // 重规划限流：刚规划完不立即重规划（对齐 ground_baseline 的 kReplanGuardS）。
  static constexpr double kReplanGuardS = 0.2;

  // ---- 话题 ----
  std::string map_topic_;
  std::string goal_topic_, goal_info_topic_, state_topic_, path_topic_, status_topic_;
  std::string replan_request_topic_;
  std::string world_frame_;

  // ---- 时序 ----
  double rate_hz_{5.0}, map_timeout_s_{2.0}, odom_timeout_s_{0.5}, goal_timeout_s_{2.0};
  bool require_task_auth_{true};
  double replan_period_s_{4.0}, replan_displacement_m_{1.0}, max_path_age_s_{9.0};
  int signature_free_delta_cells_{200};
  int signature_blocked_delta_cells_{0};
  // 端到端硬预算（单调墙钟）；`search/optimization/commit` 是它的分配。
  double plan_budget_s_{3.6};
  double plan_budget_optimization_s_{0.35};
  double plan_budget_commit_s_{0.25};
  // 起步证据等待的独立上限；与失败快/慢节拍（ADR-0057 (a)(b)）。
  double start_evidence_wait_s_{0.6};
  double replan_retry_period_s_{0.4};
  int map_growth_free_delta_cells_{200};
  double map_growth_search_budget_s_{1.0};
  int map_growth_max_expanded_nodes_{0};
  int last_map_free_cells_{0};
  int map_growth_free_delta_{0};
  bool have_map_free_cells_{false};
  double goal_tol_m_{0.3};
  // 改选粘滞（ADR-0048 目标改选）：上一次已采用的改选点，以及是否存在。
  // 原始 goal 每拍都可能判"不可通行"，但替代点**不该**跟着每拍换。
  planner::Pose2D projected_goal_{};
  bool have_projected_goal_{false};
  // 提交期「截断对齐」允许的航向差（rad）：车偏航超过它就不能截断，交由过期门停车。
  double commit_pose_heading_tol_rad_{0.6};
  // goal 投影搜索半径（m）；0 = 关闭。见 projectGoalToPassable 的注释与 ADR-0013。
  double goal_projection_max_m_{3.0};

  // ---- 重规划连续锚点（A 节；默认开启）----
  bool replan_anchor_enabled_{true};
  double replan_anchor_ahead_m_{2.0};
  double replan_anchor_min_remaining_m_{3.0};
  double replan_anchor_max_lateral_error_m_{0.60};
  double replan_anchor_max_heading_error_rad_{1.2};
  double replan_anchor_bridge_step_m_{0.1};
  bool replan_anchor_adaptive_{true};
  double replan_anchor_commit_window_s_{0.50};
  double replan_anchor_margin_m_{0.20};
  double replan_anchor_min_m_{1.0};
  double replan_anchor_max_m_{8.0};
  double replan_anchor_react_s_{0.2341};
  double replan_anchor_brake_accel_{1.0};
  double replan_track_back_m_{1.0};
  double replan_track_fwd_m_{6.0};

  // ---- 输入缓存 ----
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr map_;
  GroundMapSnapshotView::Snapshot::ConstSharedPtr ground_snapshot_;
  // 本轮快照（ADR-0057）：节拍入口在 `input_mutex_` 下各取一次，本轮全部栅格与
  // 证据访问只读这两个。`GridView.cells` 是裸指针，直连消息成员会让 1 s 的搜索
  // 期间被 2 Hz 的地图换代换掉（UAF / 跨代别名）。
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr map_tick_;
  GroundMapSnapshotView::Snapshot::ConstSharedPtr ground_snapshot_tick_;
  rclcpp::Time map_stamp_tick_{0, 0, RCL_ROS_TIME};
  int map_growth_delta_tick_{0};
  std::mutex input_mutex_;
  GroundMapSnapshotView ground_map_view_;
  rclcpp::Time map_stamp_{0, 0, RCL_ROS_TIME};
  bool have_map_{false};
  bool have_map_tick_{false}, map_valid_tick_{false};
  bool map_valid_{false};
  int map_mode_{-1}, map_mode_tick_{-1};
  std::optional<int32_t> map_epoch_;
  int32_t reset_epoch_{-1};
  GroundOdomState::ConstSharedPtr latest_odom_;
  double car_x_{0.0}, car_y_{0.0}, car_yaw_{0.0}, car_speed_{0.0};
  std_msgs::msg::Header odom_source_header_;
  rclcpp::Time odom_stamp_{0, 0, RCL_ROS_TIME};
  bool have_odom_{false};
  bool odom_valid_{false};
  double goal_x_{0.0}, goal_y_{0.0};
  rclcpp::Time goal_stamp_{0, 0, RCL_ROS_TIME};
  bool have_goal_{false};
  bool goal_info_valid_{true}, have_goal_info_{false};
  uint8_t state_{agc_msgs::msg::AgcTaskState::IDLE};
  rclcpp::Time state_stamp_{0, 0, RCL_ROS_TIME};
  bool have_state_{false};

  struct DeferredStart
  {
    // wall_clock_ok: 规划墙钟耗时起点
    std::chrono::steady_clock::time_point started;
    rclcpp::Time wait_started;
    double request_stamp;
  };
  std::optional<DeferredStart> deferred_start_;

  struct DeferredCommit
  {
    planner::PathResult result;
    // wall_clock_ok: 规划墙钟耗时起点
    std::chrono::steady_clock::time_point started;
    rclcpp::Time wait_started;
    double request_stamp;
    rclcpp::Time observation_stamp;
    double goal_x, goal_y;
  };
  std::optional<DeferredCommit> deferred_commit_;

  // ---- 绑定 ----
  int64_t last_published_path_stamp_ns_{0};
  double planned_goal_x_{0.0}, planned_goal_y_{0.0};
  double planned_car_x_{0.0}, planned_car_y_{0.0};
  planner::MapSignature planned_signature_;
  // 提交（上一次成功发布）与尝试（每一次规划请求）分开：失败不得刷新已提交路径的寿命。
  double last_commit_s_{0.0};
  double last_attempt_s_{0.0};
  bool last_attempt_ok_{false};
  bool last_attempt_retryable_{false};   // 上一次失败是否属等待类（决定重试节拍）
  int path_version_{0};
  bool have_plan_{false};
  bool force_replan_{false};
  int consecutive_failures_{0};
  int failed_attempts_{0};          // 累计失败尝试（按 episode 清零）
  int replan_requests_{0};          // 收到的非命令型重算请求数（含过期/重复）
  bool replan_requested_{false};
  std::string last_replan_request_;
  std::string replan_reason_{"first_goal"};
  std::string last_blocked_reason_;

  // ---- 旧路径前缀与锚点状态 ----
  std::vector<planner::Pose2D> committed_path_;
  planner::ArcLengthTable committed_arcs_;
  double path_progress_s_{0.0};
  bool has_progress_{false};
  bool anchor_suspend_{false};
  std::string anchor_mode_{"off"};
  std::string anchor_reject_;
  double anchor_ahead_m_{0.0}, anchor_bridge_m_{0.0};
  double anchor_seam_jump_rad_{0.0}, anchor_lateral_m_{0.0};
  double last_plan_wall_ms_{0.0};   // 本次请求**总**墙钟（含锚点拼接与复核）
  double start_snapshot_wait_ms_{0.0};
  int64_t planning_map_stamp_ns_{0};
  int64_t planning_self_map_stamp_ns_{0}, planning_self_observation_stamp_ns_{0};
  bool planning_self_used_{false};
  uint8_t last_task_state_{agc_msgs::msg::AgcTaskState::IDLE};

  planner::PlannerParams params_;
  std::string planner_algorithm_{planner::kDefaultPlannerId};
  planner::IPlanner::Ptr planner_;

  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Subscription<Navigation>::SharedPtr map_sub_;
  rclcpp::Subscription<GroundOdomState>::SharedPtr odom_sub_;
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr reset_epoch_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
  rclcpp::Subscription<agc_msgs::msg::GroundGoalStatus>::SharedPtr goal_info_sub_;
  rclcpp::Subscription<agc_msgs::msg::AgcTaskState>::SharedPtr state_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr replan_request_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::CallbackGroup::SharedPtr input_callback_group_;
  rclcpp::CallbackGroup::SharedPtr planner_callback_group_;
  std::atomic<uint64_t> clock_reset_seq_{0};
  uint64_t seen_clock_reset_seq_{0};
  agc_control::QosEventMonitor qos_monitor_;
  agc_control::SimClockGuard clock_guard_;
};

}  // namespace agc_ground

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  // 节点必须由 main 持有：executor 只存 weak_ptr，临时 shared_ptr 会让节点当场析构。
  auto node = std::make_shared<agc_ground::HybridAstarSe2PlannerNode>();
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 4);
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
