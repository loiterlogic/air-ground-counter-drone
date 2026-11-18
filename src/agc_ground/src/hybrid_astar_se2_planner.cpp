// hybrid_astar_se2_planner —— 地面 Hybrid A* on SE(2) 全局规划。
// 失败不发布、依赖消费侧过期门；见 ADR-0048。

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"
#include "agc_msgs/msg/agc_task_state.hpp"

#include "agc_ground/planner_engine.hpp"
#include "agc_ground/planner_interface.hpp"
#include "agc_ground/planner_types.hpp"

namespace agc_ground
{

namespace planner_ros
{

// 从四元数解 yaw（只取 z/w：地面车没有 roll/pitch 自由度）。
inline double yawFromQuat(double z, double w)
{
  return std::atan2(2.0 * w * z, 1.0 - 2.0 * z * z);
}

// `goal_info` 的 `valid=` 解析（`valid=0` 表示失效）。
inline bool parseGoalInfoValid(const std::string & s)
{
  return s.find("valid=0") == std::string::npos;
}

}  // namespace planner_ros

class HybridAstarSe2PlannerNode : public rclcpp::Node
{
public:
  HybridAstarSe2PlannerNode()
  : rclcpp::Node("hybrid_astar_se2_planner")
  {
    // ---- 话题 ----
    map_topic_ = declare_parameter<std::string>("map_topic", "/agc/map");
    map_valid_topic_ = declare_parameter<std::string>("map_valid_topic", "/agc/map/valid");
    odom_topic_ = declare_parameter<std::string>("odom_topic", "/agc/ground/odom");
    odom_valid_topic_ = declare_parameter<std::string>(
      "odom_valid_topic", "/agc/ground/odom_valid");
    goal_topic_ = declare_parameter<std::string>("goal_topic", "/agc/ground/goal");
    goal_info_topic_ = declare_parameter<std::string>(
      "goal_info_topic", "/agc/ground/goal_info");
    state_topic_ = declare_parameter<std::string>("state_topic", "/agc/task/state");
    path_topic_ = declare_parameter<std::string>("path_topic", "/agc/ground/path");
    status_topic_ = declare_parameter<std::string>(
      "status_topic", "/agc/ground/planner_status");
    world_frame_ = declare_parameter<std::string>("world_frame", "world");

    // ---- 时序 ----
    rate_hz_ = declare_parameter<double>("rate_hz", 5.0);
    map_timeout_s_ = declare_parameter<double>("map_timeout_s", 2.0);
    odom_timeout_s_ = declare_parameter<double>("odom_timeout_s", 0.5);
    goal_timeout_s_ = declare_parameter<double>("goal_timeout_s", 2.0);
    require_task_auth_ = declare_parameter<bool>("require_task_auth", true);

    // ---- 重规划判据 ----
    replan_period_s_ = declare_parameter<double>("replan_period_s", 2.0);
    replan_displacement_m_ = declare_parameter<double>("replan_displacement_m", 1.0);
    max_path_age_s_ = declare_parameter<double>("max_path_age_s", 5.0);
    signature_free_delta_cells_ = declare_parameter<int>("signature_free_delta_cells", 200);

    // ---- 路径 ----
    goal_tol_m_ = declare_parameter<double>("goal_reached_tol_m", 0.3);
    // ADR-0013：目标点落在阻挡区时的**投影**搜索半径（m）。0 = 关闭投影（严格模式）。
    // 病灶：`goal_follow_target=true` 时 goal 直接取目标机 XY，而目标机在 12 m 高空飞越
    // 障碍区——它的正下方常常没有可通行地面，`kGoalCollision` 会让规划器每拍都失败，
    // 车永远不动（实测 224 s 只走了 8.8 m，终态 TIMEOUT）。
    // 投影把 goal 挪到最近的**可通行**点，语义是「到目标附近」而不是「到目标正下方」。
    goal_projection_max_m_ = declare_parameter<double>("goal_projection_max_m", 3.0);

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
    params_.resample_spacing_m = declare_parameter<double>(
      "resample_spacing_m", params_.resample_spacing_m);
    params_.signature_free_delta_cells = signature_free_delta_cells_;

    // ---- 发布 ----
    path_pub_ = create_publisher<nav_msgs::msg::Path>(path_topic_, 1);
    // 诊断：非命令型，transient_local（与 `/agc/ground/safety_status` 同款）。
    status_pub_ = create_publisher<std_msgs::msg::String>(
      status_topic_, rclcpp::QoS(1).transient_local());

    // ---- 订阅：只更新带时间戳的缓存，**不在回调里规划** ----
    const auto latched = rclcpp::QoS(1).transient_local();
    map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      map_topic_, latched,
      [this](nav_msgs::msg::OccupancyGrid::SharedPtr msg) {onMap(msg);});
    map_valid_sub_ = create_subscription<std_msgs::msg::Bool>(
      map_valid_topic_, latched,
      [this](std_msgs::msg::Bool::SharedPtr msg) {
        map_valid_ = msg->data;
        have_map_valid_ = true;
      });
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      odom_topic_, 20,
      [this](nav_msgs::msg::Odometry::SharedPtr msg) {onOdom(msg);});
    odom_valid_sub_ = create_subscription<std_msgs::msg::Bool>(
      odom_valid_topic_, 10,
      [this](std_msgs::msg::Bool::SharedPtr msg) {
        odom_valid_ = msg->data;
        have_odom_valid_ = true;
      });
    goal_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      goal_topic_, 20,
      [this](geometry_msgs::msg::PoseStamped::SharedPtr msg) {onGoal(msg);});
    goal_info_sub_ = create_subscription<std_msgs::msg::String>(
      goal_info_topic_, latched,
      [this](std_msgs::msg::String::SharedPtr msg) {
        goal_info_valid_ = planner_ros::parseGoalInfoValid(msg->data);
        have_goal_info_ = true;
      });
    state_sub_ = create_subscription<agc_msgs::msg::AgcTaskState>(
      state_topic_, 20,
      [this](agc_msgs::msg::AgcTaskState::SharedPtr msg) {
        state_ = msg->state;
        state_stamp_ = now();
        have_state_ = true;
      });

    planner_ = planner::createPlanner();

    const auto period = std::chrono::duration<double>(1.0 / std::max(rate_hz_, 1e-3));
    timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(period),
      std::bind(&HybridAstarSe2PlannerNode::tick, this));

    RCLCPP_INFO(
      get_logger(),
      "%s：map=%s odom=%s goal=%s path=%s frame=%s rate=%.1fHz "
      "corridor=%.2fm(lethal-only) footprint_margin=%.3fm —— 不发速度",
      planner_->name().c_str(), map_topic_.c_str(), odom_topic_.c_str(),
      goal_topic_.c_str(), path_topic_.c_str(), world_frame_.c_str(), rate_hz_,
      params_.corridor_clearance_m, params_.footprint_margin);
  }

private:
  // ---- 回调：只缓存 ----

  void onMap(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
  {
    // **不在回调里规划**：地图 2 Hz 发布，规划可能跑数百毫秒到数秒；
    // 在这里规划会把地图发布线程（以及同执行器里的其它回调）阻塞。
    map_data_ = msg->data;
    map_width_ = static_cast<int>(msg->info.width);
    map_height_ = static_cast<int>(msg->info.height);
    map_resolution_ = msg->info.resolution;
    map_origin_x_ = msg->info.origin.position.x;
    map_origin_y_ = msg->info.origin.position.y;
    map_frame_ = msg->header.frame_id;
    map_stamp_ = rclcpp::Time(msg->header.stamp);
    have_map_ = true;
  }

  void onOdom(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    car_x_ = msg->pose.pose.position.x;
    car_y_ = msg->pose.pose.position.y;
    car_yaw_ = planner_ros::yawFromQuat(
      msg->pose.pose.orientation.z, msg->pose.pose.orientation.w);
    // 当前车速 = 时间参数化的**起点速度**。不接它时 `a_acc_max` 在生产链上
    // 事实上永不生效（剖面凭空假设从静止起步），加速约束等于没有。
    car_speed_ = std::max(0.0, msg->twist.twist.linear.x);
    odom_stamp_ = now();
    have_odom_ = true;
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

  // 地图视图（**不拷贝**数据：单线程下 map_data_ 在本拍不会被改）。
  planner::GridView gridView() const
  {
    planner::GridView g;
    g.cells = map_data_.empty() ? nullptr : map_data_.data();
    g.width = map_width_;
    g.height = map_height_;
    g.resolution = map_resolution_;
    g.origin_x = map_origin_x_;
    g.origin_y = map_origin_y_;
    g.frame = map_frame_;
    g.stamp_s = map_stamp_.seconds();
    return g;
  }

  // 把 goal 投影到最近的**可通行**位姿（ADR-0013）。
  //
  // 为什么需要：`goal_follow_target=true` 时 goal 是目标机 XY，而目标机在 12 m 高空
  // 飞越障碍区。地面规划器看到 goal 落在障碍 footprint 里就返回 `kGoalCollision`，
  // 每拍失败、车零速（实测 224 s 只走 8.8 m → TIMEOUT）。语义上「跟到目标附近」
  // 就够了，不需要「到目标正下方」。
  //
  // 做法：以 goal 为圆心按**环形**递增半径取样（每圈 32 个方向，半径步长 = 1 格），
  // 取第一个 `footprintCollides == false` 的点。环采样保证「最近」在栅格分辨率内成立，
  // 且比逐格扫描便宜（最坏 3 m / 0.5 m = 6 圈 × 32 = 192 次判定）。
  // 半径上限 `goal_projection_max_m_`：超限说明目标周围 3 m 内都不可达，
  // 那是**真不可达**，必须如实失败（不得无限外扩到任意远处）。
  planner::Pose2D projectGoalToPassable(double gx, double gy) const
  {
    planner::Pose2D goal;
    goal.x = gx;
    goal.y = gy;
    goal.yaw = 0.0;
    if (!(goal_projection_max_m_ > 0.0)) {return goal;}   // 0 = 关闭投影
    const planner::GridView g = gridView();
    if (!planner::gridGeometryOk(g)) {return goal;}

    // goal 本身可通行 → 原样返回（绝大多数场景走这条，逐值不变）。
    if (!planner::footprintCollides(
        g, goal, params_.footprint_half_length, params_.footprint_half_width,
        params_.footprint_margin))
    {
      return goal;
    }

    const double step = std::max(g.resolution, 1e-3);
    const int kDirs = 32;
    for (double r = step; r <= goal_projection_max_m_ + 1e-9; r += step) {
      for (int k = 0; k < kDirs; ++k) {
        const double a = 2.0 * M_PI * static_cast<double>(k) / kDirs;
        planner::Pose2D cand;
        cand.x = gx + r * std::cos(a);
        cand.y = gy + r * std::sin(a);
        // 朝向取「从候选点指向原 goal」——到点后车头对着目标，与 standoff 语义一致。
        cand.yaw = std::atan2(gy - cand.y, gx - cand.x);
        if (!planner::footprintCollides(
            g, cand, params_.footprint_half_length, params_.footprint_half_width,
            params_.footprint_margin))
        {
          RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 5000,
            "goal 落在阻挡区（%.2f,%.2f）→ 投影到最近可通行点（%.2f,%.2f），偏移 %.2f m",
            gx, gy, cand.x, cand.y, r);
          return cand;
        }
      }
    }
    // 半径内无可通行点：**不**外扩，交回原 goal 让规划器如实报 kGoalCollision。
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "goal（%.2f,%.2f）周围 %.1f m 内无可通行点 → 不投影，规划将如实失败",
      gx, gy, goal_projection_max_m_);
    return goal;
  }

  bool needReplan(double now_s)
  {
    if (force_replan_) {
      force_replan_ = false;
      replan_reason_ = "first_goal";
      return true;
    }
    const double age = now_s - last_plan_s_;
    if (age < kReplanGuardS) {return false;}
    if (!have_plan_) {
      replan_reason_ = "retry";
      return age >= replan_period_s_;
    }
    // 判据顺序固定：目标变 → 地图变 → 超时 → 周期（ADR-0013 (a)）。
    const double goal_delta = std::hypot(goal_x_ - planned_goal_x_, goal_y_ - planned_goal_y_);
    if (goal_delta > replan_displacement_m_) {
      replan_reason_ = "goal_moved";
      return true;
    }
    const planner::MapSignature sig = planner::computeMapSignature(gridView());
    if (planner::signatureChanged(
        sig, planned_signature_, signature_free_delta_cells_))
    {
      // 双判据：阻挡集变 **或** 已知自由面积变（后者感知探索推进）。
      replan_reason_ = (sig.blocked_hash != planned_signature_.blocked_hash) ?
        "map_blocked_changed" : "map_explored";
      return true;
    }
    if (age > max_path_age_s_) {
      replan_reason_ = "path_age";
      return true;
    }
    if (age >= replan_period_s_) {
      replan_reason_ = "periodic";
      return true;
    }
    return false;
  }

  void tick()
  {
    const double now_s = now().seconds();

    // ---- 输入前置：任一不满足就**不发**（不重发旧路径刷新 stamp）----
    //
    // **每一次拒绝都要能归因**：早先这里是一串裸 `return`，结果整链实跑时规划器
    // 一次都没发布，日志里也看不出卡在哪一项 —— 与「失败必须显式可解释」直接冲突。
    // 现在每项拒绝都记一条**节流**诊断（原因变化时才打），既不刷屏也能定位。
    const char * blocked = nullptr;
    if (!have_map_) {blocked = "no_map";}
    else if (!have_odom_) {blocked = "no_odom";}
    else if (!have_goal_) {blocked = "no_goal";}
    else if (!fresh(odom_stamp_, odom_timeout_s_)) {blocked = "odom_stale";}
    else if (!fresh(goal_stamp_, goal_timeout_s_)) {blocked = "goal_stale";}
    else if (have_map_valid_ && !map_valid_) {blocked = "map_valid_false";}
    else if (have_odom_valid_ && !odom_valid_) {blocked = "odom_valid_false";}
    else if (have_goal_info_ && !goal_info_valid_) {blocked = "goal_info_invalid";}
    else if (!authorized()) {blocked = "not_authorized";}
    else if (!fresh(map_stamp_, map_timeout_s_)) {blocked = "map_stale";}
    if (blocked != nullptr) {
      logBlocked(blocked);
      return;
    }
    last_blocked_reason_.clear();

    if (!needReplan(now_s)) {return;}

    // ---- 已到位：发布退化但合法的 2 点同点路径 ----
    const double dist_to_goal = std::hypot(goal_x_ - car_x_, goal_y_ - car_y_);
    if (dist_to_goal <= goal_tol_m_) {
      publishDegeneratePath();
      planned_goal_x_ = goal_x_;
      planned_goal_y_ = goal_y_;
      planned_car_x_ = car_x_;
      planned_car_y_ = car_y_;
      planned_signature_ = planner::computeMapSignature(gridView());
      last_plan_s_ = now_s;
      have_plan_ = true;
      publishStatus(nullptr, "arrived");
      return;
    }

    // ---- 规划（单线程内同步；墙钟预算由参数硬约束）----
    planner::PlannerSnapshot snap;
    snap.grid = gridView();
    snap.start.x = car_x_;
    snap.start.y = car_y_;
    snap.start.yaw = car_yaw_;
    // goal 投影：目标机在高空飞越障碍，其正下方未必可通行。
    // 这里把 goal 挪到最近的**可通行**格（半径 goal_projection_max_m_ 内），
    // 使「跟随目标」在地面语义上成立（ADR-0013）。
    const planner::Pose2D projected = projectGoalToPassable(goal_x_, goal_y_);
    snap.goal.x = projected.x;
    snap.goal.y = projected.y;
    snap.goal.yaw = 0.0;   // goal 的 orientation 恒为 w=1.0（未填），不使用它
    snap.goal_valid = have_goal_info_ ? goal_info_valid_ : true;
    snap.authorized = authorized();
    snap.params = params_;
    snap.start_speed = car_speed_;
    snap.replan_reason = replan_reason_;

    const planner::PathResult result = planner_->plan(snap);
    last_plan_s_ = now_s;

    if (!result.success) {
      // 规划失败 → **不发布**（ADR-0013）。由消费侧 `path.max_age_s` 过期门零速。
      //
      // 为什么不再画"粗略直线"：那是**几何上可能穿障**的伪造路径，会把
      // "规划器失败"伪装成"有路径"，同时污染 `goal_consistency` 语义。
      // 真正该做的事在**搜索层**：`kBestApproach` 兜底会把车推到离 goal 最近的
      // **真实可通行节点**（见 kinodynamic_search.hpp），失败时才有真实路径可用。
      have_plan_ = false;
      ++consecutive_failures_;
      publishStatus(&result, replan_reason_);
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "规划失败 %s（%s）expanded=%d %.0fms 连续失败=%d",
        planner::toString(result.failure), result.detail.c_str(),
        result.expanded_nodes, result.planning_time_s * 1e3, consecutive_failures_);
      return;
    }

    publishPath(result);
    planned_goal_x_ = goal_x_;
    planned_goal_y_ = goal_y_;
    planned_car_x_ = car_x_;
    planned_car_y_ = car_y_;
    planned_signature_ = planner::computeMapSignature(gridView());
    have_plan_ = true;
    consecutive_failures_ = 0;
    publishStatus(&result, replan_reason_);

    RCLCPP_INFO(
      get_logger(),
      "规划成功 %s：%d 点（搜索 %d）%.1f m，%.0f ms，expanded=%d，"
      "离障 %.2f m，最大曲率 %.3f，optimization=%s(%d 次, %.0f ms)，reason=%s",
      planner::toString(result.outcome), result.final_path_points,
      result.raw_path_points, result.path_length_m, result.planning_time_s * 1e3,
      result.expanded_nodes,
      std::isfinite(result.clearance_min_m) ? result.clearance_min_m : -1.0,
      result.max_curvature,
      result.optimization_stopped_reason.empty() ? "-" :
      result.optimization_stopped_reason.c_str(),
      result.optimization_iterations, result.optimization_time_s * 1e3,
      replan_reason_.c_str());
  }

  // 前置拒绝的原因变化时才打一条（20 Hz 下不刷屏，但转变可见）。
  void logBlocked(const std::string & reason)
  {
    if (reason == last_blocked_reason_) {return;}
    last_blocked_reason_ = reason;
    RCLCPP_WARN(
      get_logger(), "规划前置拒绝：%s（map=%d odom=%d goal=%d state=%d）—— 本拍不发布",
      reason.c_str(), have_map_ ? 1 : 0, have_odom_ ? 1 : 0, have_goal_ ? 1 : 0,
      static_cast<int>(state_));
  }

  void publishPath(const planner::PathResult & result)
  {
    nav_msgs::msg::Path path;
    path.header.stamp = now();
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
    path_pub_->publish(path);
  }

  // 已到位：2 点同点位路径（保持「路径存在且末端==goal」，消费侧据此判完成）。
  void publishDegeneratePath()
  {
    nav_msgs::msg::Path path;
    path.header.stamp = now();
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
    path_pub_->publish(path);
  }

  // 诊断 JSON（非命令型；字段稳定后另立接口决策 —— ADR-0048）。
  void publishStatus(const planner::PathResult * result, const std::string & reason)
  {
    std::string json = "{";
    if (result != nullptr) {
      json += "\"success\":" + std::string(result->success ? "true" : "false");
      json += ",\"failure\":\"" + std::string(planner::toString(result->failure)) + "\"";
      json += ",\"outcome\":\"" + std::string(planner::toString(result->outcome)) + "\"";
      json += ",\"planning_time_ms\":" + std::to_string(result->planning_time_s * 1e3);
      json += ",\"expanded_nodes\":" + std::to_string(result->expanded_nodes);
      json += ",\"raw_path_points\":" + std::to_string(result->raw_path_points);
      json += ",\"final_path_points\":" + std::to_string(result->final_path_points);
      json += ",\"path_length_m\":" + std::to_string(result->path_length_m);
      json += ",\"clearance_min_m\":" + std::to_string(result->clearance_min_m);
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
      json += "\"success\":true,\"failure\":\"none\"";
    }
    json += ",\"replan_reason\":\"" + escapeJson(reason) + "\"";
    json += ",\"start_speed_mps\":" + std::to_string(car_speed_);
    json += ",\"consecutive_failures\":" + std::to_string(consecutive_failures_);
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
  std::string map_topic_, map_valid_topic_, odom_topic_, odom_valid_topic_;
  std::string goal_topic_, goal_info_topic_, state_topic_, path_topic_, status_topic_;
  std::string world_frame_;

  // ---- 时序 ----
  double rate_hz_{5.0}, map_timeout_s_{2.0}, odom_timeout_s_{0.5}, goal_timeout_s_{2.0};
  bool require_task_auth_{true};
  double replan_period_s_{2.0}, replan_displacement_m_{1.0}, max_path_age_s_{5.0};
  int signature_free_delta_cells_{200};
  double goal_tol_m_{0.3};
  // goal 投影搜索半径（m）；0 = 关闭。见 projectGoalToPassable 的注释与 ADR-0013。
  double goal_projection_max_m_{3.0};

  // ---- 输入缓存 ----
  std::vector<int8_t> map_data_;
  int map_width_{0}, map_height_{0};
  double map_resolution_{0.0}, map_origin_x_{0.0}, map_origin_y_{0.0};
  std::string map_frame_;
  rclcpp::Time map_stamp_{0, 0, RCL_ROS_TIME};
  bool have_map_{false};
  bool map_valid_{true}, have_map_valid_{false};
  double car_x_{0.0}, car_y_{0.0}, car_yaw_{0.0}, car_speed_{0.0};
  rclcpp::Time odom_stamp_{0, 0, RCL_ROS_TIME};
  bool have_odom_{false};
  bool odom_valid_{true}, have_odom_valid_{false};
  double goal_x_{0.0}, goal_y_{0.0};
  rclcpp::Time goal_stamp_{0, 0, RCL_ROS_TIME};
  bool have_goal_{false};
  bool goal_info_valid_{true}, have_goal_info_{false};
  uint8_t state_{agc_msgs::msg::AgcTaskState::IDLE};
  rclcpp::Time state_stamp_{0, 0, RCL_ROS_TIME};
  bool have_state_{false};

  // ---- 绑定 ----
  double planned_goal_x_{0.0}, planned_goal_y_{0.0};
  double planned_car_x_{0.0}, planned_car_y_{0.0};
  planner::MapSignature planned_signature_;
  double last_plan_s_{0.0};
  bool have_plan_{false};
  bool force_replan_{false};
  int consecutive_failures_{0};
  std::string replan_reason_{"first_goal"};
  std::string last_blocked_reason_;

  planner::PlannerParams params_;
  planner::IPlanner::Ptr planner_;

  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr map_valid_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr odom_valid_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr goal_info_sub_;
  rclcpp::Subscription<agc_msgs::msg::AgcTaskState>::SharedPtr state_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace agc_ground

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<agc_ground::HybridAstarSe2PlannerNode>());
  rclcpp::shutdown();
  return 0;
}
