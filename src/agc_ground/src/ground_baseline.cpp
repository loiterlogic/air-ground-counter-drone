// ground_baseline —— 离线对照基线。
// 输出 `TwistStamped`（车体系）至 `/agc/ground/cmd_vel_raw`，**SHALL NOT** 直接写唯一执行口。
// 见 ADR-0004、ADR-0013。

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <functional>
#include <limits>
#include <memory>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <lifecycle_msgs/msg/state.hpp>

#include <nav2_core/global_planner.hpp>
#include <nav2_costmap_2d/costmap_2d_ros.hpp>
#include <nav2_costmap_2d/costmap_layer.hpp>
#include <nav2_costmap_2d/layered_costmap.hpp>
#include <nav2_util/lifecycle_node.hpp>
#include <nav2_util/node_thread.hpp>
#include <pluginlib/class_loader.hpp>
#include <tf2_ros/buffer.h>

#include <agc_msgs/msg/agc_task_state.hpp>
#include <agc_msgs/msg/ground_goal_status.hpp>
#include <agc_msgs/msg/ground_safety_status.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <std_msgs/msg/string.hpp>

#include "agc_control/controller.hpp"
#include "agc_control/param_reader.hpp"
#include "agc_control/qos_profiles.hpp"
#include "agc_control/sim_clock_guard.hpp"
#include "agc_ground/planning_policy.hpp"
#include "agc_ground/progress_monitor.hpp"

namespace
{
constexpr double kPi = 3.14159265358979323846;
// 重规划限流：刚规划完的短窗口内不重复重规划（避免同 tick 抖动；非地图/目标变化触发）
constexpr double kReplanGuardS = 0.2;

double yawFromQuat(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y),
                    1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

}  // namespace

using agc_ground::blocksDirectLink;
using agc_ground::CellClass;
using agc_ground::classifyCell;
using agc_ground::PlanRejection;
using agc_ground::planRejectionReason;
using agc_ground::toString;

class GroundBaseline : public nav2_util::LifecycleNode
{
public:
  explicit GroundBaseline(const rclcpp::NodeOptions & options)
  : nav2_util::LifecycleNode("ground_baseline", "", options),
    planner_loader_("nav2_core", "nav2_core::GlobalPlanner"),
    ctrl_loader_("agc_control", "agc_control::Controller"),
    qos_monitor_(get_logger())
  {
    base_frame_ = declare_parameter<std::string>("base_frame_id", "car/base_link");
    global_frame_ = declare_parameter<std::string>("global_frame_id", "agc_world");
    rate_hz_ = declare_parameter<double>("rate_hz", 20.0);
    planner_plugin_ = declare_parameter<std::string>(
      "planner_plugin", "nav2_navfn_planner::NavfnPlanner");
    planner_id_ = declare_parameter<std::string>("planner_id", "GridBased");
    ctrl_plugin_ = declare_parameter<std::string>(
      "controller_plugin", "agc_control/LqrController");
    replan_period_s_ = declare_parameter<double>("replan_period_s", 2.0);
    replan_disp_m_ = declare_parameter<double>("replan_displacement_m", 1.0);
    max_path_age_s_ = declare_parameter<double>("max_path_age_s", 5.0);
    // stop_on_invalid：路径失效（规划失败 / 绑定破坏）时是否失效停车（默认 fail-stop）
    stop_on_invalid_ = declare_parameter<bool>("stop_on_invalid", true);
    // 边缘直连兜底（用户裁定）：goal 在未知区时从已知边缘直连。
    // 这是**粗糙路径**兜底，不是精细轨迹；关闭它则未知区 goal 一律判不可规划。
    direct_link_enabled_ = declare_parameter<bool>("direct_link_enabled", true);
    goal_tol_m_ = declare_parameter<double>("goal_reached_tol_m", 0.3);
    lookahead_m_ = declare_parameter<double>("lookahead_m", 1.0);
    k_yaw_ = declare_parameter<double>("k_yaw", 1.5);
    v_ref_ = declare_parameter<double>("reference_speed", 1.0);
    v_max_ = declare_parameter<double>("max_linear_velocity", 1.5);
    w_max_ = declare_parameter<double>("max_angular_velocity", 2.0);

    odom_topic_ = declare_parameter<std::string>("odom_topic", "/agc/ground/odom");
    goal_topic_ = declare_parameter<std::string>("goal_topic", "/agc/ground/goal");
    state_topic_ = declare_parameter<std::string>("state_topic", "/agc/task/state");
    // 目标有效性 / 身份 / 时刻伴随诊断话题（std_msgs/String，transient_local，非命令者）。
    // 消费其中的 valid=；valid=false → 失效安全停车（fail-safe stop，先于路径跟随）。
    goal_info_topic_ = declare_parameter<std::string>(
      "goal_info_topic", "/agc/ground/goal_info");
    cmd_raw_topic_ = declare_parameter<std::string>(
      "cmd_raw_topic", "/agc/ground/cmd_vel_raw");
    path_topic_ = declare_parameter<std::string>("path_topic", "/agc/ground/path");

    // 卡死判据（共享口径，ADR-0054）：基线**只诊断、不开放恢复动作**（动作属命令源决策）。
    // 数值与 `agc_rl/config/rl.yaml` 的 `recovery.*` 逐项同源（核查脚本强制）。
    agc_ground::progress::Params pp;
    pp.window_s = declare_parameter<double>("recovery.window_s", 4.0);
    pp.progress_translation_m = declare_parameter<double>(
      "recovery.progress_translation_m", 0.10);
    pp.progress_rotation_rad = declare_parameter<double>(
      "recovery.progress_rotation_rad", 0.15);
    pp.cmd_v_eps = declare_parameter<double>("recovery.cmd_v_eps", 0.05);
    pp.cmd_w_eps = declare_parameter<double>("recovery.cmd_w_eps", 0.10);
    pp.yaw_flip_rad = declare_parameter<double>("recovery.yaw_flip_rad", 0.05);
    progress_monitor_ = agc_ground::progress::Monitor(pp);
    recovery_status_topic_ = declare_parameter<std::string>(
      "recovery_status_topic", "/agc/ground/recovery_status");
    recovery_status_rate_hz_ = declare_parameter<double>("recovery_status_rate_hz", 5.0);
    recovery_safety_enforce_ = declare_parameter<bool>("recovery.safety_enforce", true);
    safety_status_topic_ = declare_parameter<std::string>(
      "safety_status_topic", "/agc/ground/safety_status");

    // 内建 costmap：节点名 `costmap`，参数取 `config/costmap.yaml` 的 `costmap:` 段（同一参数源）
    costmap_ros_ = std::make_shared<nav2_costmap_2d::Costmap2DROS>(
      "costmap", std::string(get_namespace()), "",
      get_parameter("use_sim_time").as_bool());

    cmd_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>(
      cmd_raw_topic_, agc_control::controlCmdQoS(), qos_monitor_.pubOptions(cmd_raw_topic_));
    path_pub_ = create_publisher<nav_msgs::msg::Path>(
      path_topic_, agc_control::controlCmdQoS(), qos_monitor_.pubOptions(path_topic_));
    // 非命令型诊断：与 RL 命令源同名字段（`arm` 标明实验臂；基线条无恢复动作）。
    recovery_status_pub_ = create_publisher<std_msgs::msg::String>(
      recovery_status_topic_, agc_control::stateLatchedQoS(),
      qos_monitor_.pubOptions(recovery_status_topic_));
    if (recovery_safety_enforce_) {
      safety_status_sub_ = create_subscription<agc_msgs::msg::GroundSafetyStatus>(
        safety_status_topic_, agc_control::stateLatchedQoS(),
        [this](agc_msgs::msg::GroundSafetyStatus::ConstSharedPtr m) {
          if (m->schema_version != m->VERSION) {return;}
          safety_state_ = m->state;
          safety_non_driving_ = !m->driving;
        },
        qos_monitor_.subOptions(safety_status_topic_));
    }

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      odom_topic_, agc_control::sensorStreamQoS(),
      [this](nav_msgs::msg::Odometry::SharedPtr m) {
        x_ = m->pose.pose.position.x; y_ = m->pose.pose.position.y;
        yaw_ = yawFromQuat(m->pose.pose.orientation);
        // odom twist 表达在 child（车体）系 → 旋转到 world（R(yaw)·v_body）
        const auto & vb = m->twist.twist.linear;
        vx_ = std::cos(yaw_) * vb.x - std::sin(yaw_) * vb.y;
        vy_ = std::sin(yaw_) * vb.x + std::cos(yaw_) * vb.y;
        have_odom_ = true;
      },
      qos_monitor_.subOptions(odom_topic_));
    goal_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      goal_topic_, agc_control::controlCmdQoS(),
      [this](geometry_msgs::msg::PoseStamped::SharedPtr m) {
        // **移除**「任意浮点变化（>1e-6）即强制重规划」——重规划改由 needReplan 的
        // 位移阈值（replan_disp_m_）/ 地图变化 / 时限 / 周期触发（对齐 Nav2 GoalUpdated 离散事件，
        // 非逐消息浮点抖动）。仅在**首次**获得 goal（合法实质绑定）时立即规划。
        goal_x_ = m->pose.position.x;
        goal_y_ = m->pose.position.y;
        if (!have_goal_) {have_goal_ = true; force_replan_ = true;}
      },
      qos_monitor_.subOptions(goal_topic_));
    // 消费目标有效性伴随诊断——valid=false → 目标失效，安全停车（见 tick）。
    goal_info_sub_ = create_subscription<agc_msgs::msg::GroundGoalStatus>(
      goal_info_topic_, agc_control::stateLatchedQoS(),
      [this](agc_msgs::msg::GroundGoalStatus::ConstSharedPtr m) {
        const bool v = m->schema_version == m->VERSION && m->valid;
        if (v != goal_valid_) {
          goal_valid_ = v;
          RCLCPP_WARN(
            get_logger(), "目标有效性 goal_valid=%s（reason=%u）；ADR-0013",
            v ? "true" : "false", static_cast<unsigned>(m->reason));
        }
      },
      qos_monitor_.subOptions(goal_info_topic_));
    state_sub_ = create_subscription<agc_msgs::msg::AgcTaskState>(
      state_topic_, agc_control::stateLatchedQoS(),
      [this](agc_msgs::msg::AgcTaskState::SharedPtr m) {
        // 进入可规划态 ＝ 新 episode：进展窗口/事件计数不跨 episode。
        if (m->state == agc_msgs::msg::AgcTaskState::GROUND_APPROACH &&
          state_ != agc_msgs::msg::AgcTaskState::GROUND_APPROACH)
        {
          progress_monitor_.reset();
        }
        state_ = m->state;
      },
      qos_monitor_.subOptions(state_topic_));

    const auto period = std::chrono::duration<double>(1.0 / std::max(rate_hz_, 1e-3));
    timer_ = create_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(period),
      std::bind(&GroundBaseline::tick, this));

    clock_guard_.attach(get_clock(), get_logger());
    clock_guard_.trackTimer(timer_);
    clock_guard_.onJump([this](const agc_control::ClockJumpEvent & ev) {
      if (!ev.backward) {return;}
      have_odom_ = false;
      have_goal_ = false;
      path_valid_ = false;
      force_replan_ = true;
      last_plan_s_ = -1.0e9;
      last_status_s_ = -1.0e9;
      progress_monitor_.reset();
    });
  }

  ~GroundBaseline() override
  {
    clock_guard_.stop();
    planner_.reset();
    costmap_thread_.reset();
  }

protected:
  nav2_util::CallbackReturn on_configure(const rclcpp_lifecycle::State &) override
  {
    RCLCPP_INFO(get_logger(), "Configuring（内建 costmap + Nav2 planner + agc_control LQR）");
    costmap_ros_->configure();
    costmap_thread_ = std::make_unique<nav2_util::NodeThread>(costmap_ros_);
    tf_ = costmap_ros_->getTfBuffer();
    clock_guard_.trackTfBuffer(tf_);
    try {
      planner_ = planner_loader_.createUniqueInstance(planner_plugin_);
      planner_->configure(shared_from_this(), planner_id_, tf_, costmap_ros_);
      agc_control::NodeParamReader ctrl_params(get_node_parameters_interface(), "lqr.");
      controller_ = ctrl_loader_.createSharedInstance(ctrl_plugin_);
      controller_->configure(ctrl_params);
    } catch (const std::exception & ex) {
      RCLCPP_FATAL(get_logger(), "插件加载失败：%s", ex.what());
      return nav2_util::CallbackReturn::FAILURE;
    }
    RCLCPP_INFO(get_logger(), "planner=%s controller=%s",
      planner_plugin_.c_str(), controller_->name().c_str());
    return nav2_util::CallbackReturn::SUCCESS;
  }

  nav2_util::CallbackReturn on_activate(const rclcpp_lifecycle::State &) override
  {
    const auto cm_state = costmap_ros_->activate();
    if (cm_state.id() != lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) {
      return nav2_util::CallbackReturn::FAILURE;
    }
    planner_->activate();
    controller_->reset();
    progress_monitor_.reset();
    active_ = true;
    createBond();
    RCLCPP_INFO(get_logger(), "Active（基线成为命令源，写 %s）", cmd_raw_topic_.c_str());
    return nav2_util::CallbackReturn::SUCCESS;
  }

  nav2_util::CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override
  {
    active_ = false;
    publish(0.0, 0.0);
    planner_->deactivate();
    costmap_ros_->deactivate();
    destroyBond();
    return nav2_util::CallbackReturn::SUCCESS;
  }

  nav2_util::CallbackReturn on_cleanup(const rclcpp_lifecycle::State &) override
  {
    active_ = false;
    if (planner_) {planner_->cleanup(); planner_.reset();}
    tf_.reset();
    costmap_ros_->cleanup();
    costmap_thread_.reset();
    return nav2_util::CallbackReturn::SUCCESS;
  }

private:
  // ---------------------------------------------------------------- 控制循环
  // costmap 内容签名（尺寸 / 原点 / **致命占据栅格**），用于检测地图变化。
  // 复用 Nav2 组件 `Costmap2DROS::getCostmap` + `Costmap2D::getCharMap`（本机 Jazzy 头文件已核验）。
  // 只计入 **LETHAL_OBSTACLE=254**（真实占据格；static/obstacle/voxel 层 marking 的落点），
  // 以屏蔽 obstacle/voxel 层逐帧 raytrace clearing（FREE/UNKNOWN 翻转）与 inflation 传播的噪声：
  // （r012 GUI）全景内容哈希在行驶中会瞬态抖动，而致命占据集在行驶中稳定、增障时即偏离。
  //
  // （ADR-0013，P2 重规划审计）：此前的判据是 `cost >= 253`，把
  // `NO_INFORMATION=255`（未知 / `track_unknown_space` 下的 -1）与
  // `INSCRIBED_INFLATED_OBSTACLE=253`（inflation 内切圆环）也计为「硬障碍」——
  // 未知格翻转与膨胀环变化都会造成**伪地图触发**。改为仅 `== 254` 后：
  // ① 真实增删占据格仍触发（回归用例）；② 未知翻转与 inflation 环不再触发。
  //
  // 诊断用：地图签名的分量（只读，不参与签名算法本身）。
  // `hash` 与 mapSignature 逐位一致；`layers` 为各 CostmapLayer 自己的栅格中硬障碍格计数
  // （inflation 层不是 CostmapLayer，无法只读其内部栅格 → 标记为不可拆）。
  struct MapSigInfo
  {
    uint64_t hash{0};
    unsigned int sx{0}, sy{0};
    double ox{0.0}, oy{0.0};
    size_t hard_cells{0};          // master costmap 全部层的 254 格数（诊断）
    size_t sig_hard_cells{0};      // 实际参与地图签名的 254 格数（ADR-0013：默认 static 层）
    bool signature_from_static{false};
    std::vector<std::pair<std::string, size_t>> layers;  // 层名 -> 硬障碍格数
    std::vector<std::string> layer_unavailable;          // 无法拆分的层（inflation）
  };

  // 地图签名（ADR-0013）：
  // 只取 **static_layer 自身栅格** 的尺寸 / 原点 / LETHAL_OBSTACLE=254 格索引做 FNV-1a；
  // obstacle / voxel 层的动态 marking 不参与「地图变化」签名（由周期重规划消费完整 costmap）。
  // static 层尚不可用时回退 master，并在日志标注 signature_from_static=false。
  MapSigInfo mapSigInfo(bool with_layers = false) const
  {
    MapSigInfo info;
    auto * cm = costmap_ros_ ? costmap_ros_->getCostmap() : nullptr;
    if (cm == nullptr) {return info;}
    const unsigned char * master_data = cm->getCharMap();
    const unsigned int master_sx = cm->getSizeInCellsX();
    const unsigned int master_sy = cm->getSizeInCellsY();
    if (master_data == nullptr || master_sx == 0 || master_sy == 0) {return info;}
    info.sx = master_sx;
    info.sy = master_sy;
    info.ox = cm->getOriginX();
    info.oy = cm->getOriginY();

    // master 全层硬障碍计数（诊断；不再是签名口径）。
    const unsigned int mn = master_sx * master_sy;
    for (unsigned int i = 0; i < mn; ++i) {
      if (master_data[i] == 254) {++info.hard_cells;}
    }

    auto * lc = costmap_ros_->getLayeredCostmap();
    const unsigned char * sig_data = nullptr;
    unsigned int sig_sx = 0, sig_sy = 0;
    double sig_ox = info.ox, sig_oy = info.oy;
    if (lc != nullptr) {
      for (auto & layer : *lc->getPlugins()) {
        if (!layer || layer->getName() != "static_layer") {continue;}
        auto * cl = dynamic_cast<nav2_costmap_2d::CostmapLayer *>(layer.get());
        if (cl == nullptr) {break;}
        const unsigned char * d = cl->getCharMap();
        const unsigned int sx = cl->getSizeInCellsX();
        const unsigned int sy = cl->getSizeInCellsY();
        if (d != nullptr && sx > 0 && sy > 0) {
          sig_data = d;
          sig_sx = sx;
          sig_sy = sy;
          sig_ox = cl->getOriginX();
          sig_oy = cl->getOriginY();
          info.signature_from_static = true;
        }
        break;
      }
    }
    if (sig_data == nullptr) {
      // static 层尚未就绪（地图未到 / 尺寸为 0）：回退 master，保持既有行为并显式标注。
      sig_data = master_data;
      sig_sx = master_sx;
      sig_sy = master_sy;
      info.signature_from_static = false;
    }

    uint64_t h = 1469598103934665603ULL;  // FNV-1a 64 位偏移基
    const auto mix = [&h](uint64_t v) {
        for (int i = 0; i < 8; ++i) {h ^= (v >> (8 * i)) & 0xFFULL; h *= 1099511628211ULL;}
      };
    mix(sig_sx); mix(sig_sy);
    uint64_t oxb = 0, oyb = 0;
    std::memcpy(&oxb, &sig_ox, sizeof(oxb)); std::memcpy(&oyb, &sig_oy, sizeof(oyb));
    mix(oxb); mix(oyb);
    const unsigned int n = sig_sx * sig_sy;
    for (unsigned int i = 0; i < n; ++i) {
      if (sig_data[i] == 254) {mix(i); ++info.sig_hard_cells;}   // 仅 LETHAL_OBSTACLE（ADR-0013）
    }
    info.hash = h;

    // 分层拆分仅在需要诊断日志时计算（每 tick 的地图比较不付这份开销）。
    if (with_layers && lc != nullptr) {
      for (auto & layer : *lc->getPlugins()) {
        if (!layer) {continue;}
        auto * cl = dynamic_cast<nav2_costmap_2d::CostmapLayer *>(layer.get());
        if (cl == nullptr) {info.layer_unavailable.push_back(layer->getName()); continue;}
        const unsigned char * ld = cl->getCharMap();
        const unsigned int ln = cl->getSizeInCellsX() * cl->getSizeInCellsY();
        size_t cnt = 0;
        if (ld != nullptr) {
          // 与签名同口径：仅 LETHAL_OBSTACLE；各层内部栅格的 NO_INFORMATION(255) 不计。
          for (unsigned int i = 0; i < ln; ++i) {if (ld[i] == 254) {++cnt;}}
        }
        info.layers.emplace_back(layer->getName(), cnt);
      }
    }
    return info;
  }

  uint64_t mapSignature() const
  {
    return mapSigInfo(false).hash;
  }

  // 地图自上次规划以来是否变化：costmap 栅格内容签名（尺寸 / 原点 / 硬障碍栅格）与规划时刻不一致。
  // （r012 GUI）：路径跟踪中签名稳定（无增障时不抖动）；增障后签名即偏离 → 触发重规划。
  bool mapChangedSincePlan()
  {
    return mapSignature() != last_plan_map_sig_;
  }

  // 诊断：把触发时的实际量写入日志（只读，不改变返回逻辑 / 阈值 / 限流）。
  void logMapTrigger(const MapSigInfo & info, double now_s) const
  {
    std::string layers;
    for (const auto & kv : info.layers) {
      if (!layers.empty()) {layers += ",";}
      layers += kv.first + ":" + std::to_string(kv.second);
    }
    for (const auto & name : info.layer_unavailable) {
      if (!layers.empty()) {layers += ",";}
      layers += name + ":n/a(不是CostmapLayer)";
    }
    RCLCPP_INFO(
      get_logger(),
      "重规划触发：地图变化（costmap 静态硬障碍签名偏离） map_sig=0x%016lx "
      "last_plan_map_sig=0x%016lx sx=%u sy=%u origin=(%.3f,%.3f) hard_cells=%zu "
      "layers=[%s] goal=(%.3f,%.3f) t=%.3f sig_hard_cells=%zu signature_from_static=%d",
      info.hash, last_plan_map_sig_, info.sx, info.sy, info.ox, info.oy, info.hard_cells,
      layers.c_str(), goal_x_, goal_y_, now_s, info.sig_hard_cells,
      info.signature_from_static ? 1 : 0);
  }

  bool needReplan(double now_s)
  {
    if (force_replan_) {force_replan_ = false; return true;}
    const double age = now_s - last_plan_s_;
    if (age < kReplanGuardS) {return false;}                 // 限流：刚规划完不立即重规划
    if (!path_valid_) {return age >= replan_period_s_;}      // 规划失败：按周期重试（期间失效停车）
    if (path_.poses.size() < 2) {return true;}
    // 绑定检查：目标身份 / 地图签名 / 有效时限，任一变化 → 立即重规划
    // 注（T2 审计）：本分支的判据是**目标位移**（L2 距离 > replan_disp_m_），不是 target_id；
    // 日志标签沿用历史名称「目标身份变」，诊断行显式给出实际位移。
    const double goal_delta_m =
      std::hypot(goal_x_ - last_plan_goal_.first, goal_y_ - last_plan_goal_.second);
    if (goal_delta_m > replan_disp_m_) {
      RCLCPP_INFO(
        get_logger(),
        "重规划触发：目标身份变 goal_delta_m=%.3f threshold=%.3f "
        "last_plan_goal=(%.3f,%.3f) goal=(%.3f,%.3f) t=%.3f",
        goal_delta_m, replan_disp_m_, last_plan_goal_.first, last_plan_goal_.second,
        goal_x_, goal_y_, now_s);
      return true;
    }
    const MapSigInfo sig = mapSigInfo(false);
    if (sig.hash != last_plan_map_sig_) {
      logMapTrigger(mapSigInfo(true), now_s);
      return true;
    }
    if (age > max_path_age_s_) {
      RCLCPP_INFO(
        get_logger(),
        "重规划触发：路径超有效时限 %.3fs > %.3fs goal=(%.3f,%.3f) t=%.3f",
        age, max_path_age_s_, goal_x_, goal_y_, now_s);
      return true;
    }
    return age >= replan_period_s_;                          // 周期性刷新
  }

  // 边缘直连兜底（用户裁定）。
  //
  // **什么时候用**：goal 落在**未知区**（地图覆盖不足）且起点在已知自由区。
  // 用户原话："如果没覆盖到目标点就从已知区域边缘直接连一条直线到目标点，
  // 这一步本来就是生成粗糙路径"。
  //
  // **做什么**（三条判据，缺一不可）：
  //   1. 从车当前位置出发，沿"车→goal"直线**走已知自由格**，走到不能再走为止
  // （边缘点）；这段由规划器正常规划，保证可通行；
  //   2. 从边缘点**直连** goal；直连段不得穿过**已知占据**格（未知不挡 ——
  // 未知正是要穿过去的部分）；
  //   3. 直连段拼在规划路径尾部，作为**粗糙路径**发布（不是精细轨迹）。
  //
  // **失败条件**：直连段穿过已知占据 → 返回 false（交给上层按"不可规划"处理，
  // 因为那时这条粗糙路径是**错的**，不是粗糙）。
  //
  // **为什么不做"沿边界绕行"**：那已经是规划器的工作，而这里的场景是
  // "目标在覆盖外、无路可循"，绕行没有依据。直连是唯一可解释的兜底。
  bool tryDirectLinkFallback()
  {
    const double step = std::max(0.1, costmap_ros_ ? costmap_ros_->getCostmap()->getResolution() : 0.25);
    // ---- 1) 找边缘点：沿 车→goal 方向走到最后一个"已知自由"格 ----
    const double dx = goal_x_ - x_, dy = goal_y_ - y_;
    const double dist = std::hypot(dx, dy);
    if (dist < 1e-6) {return false;}
    const double ux = dx / dist, uy = dy / dist;
    double edge_x = x_, edge_y = y_;
    double walked = 0.0;
    bool found_edge = false;
    for (double t = step; t <= dist; t += step) {
      const double px = x_ + ux * t, py = y_ + uy * t;
      const int v = cellValueAt(px, py);
      if (v == 0) {                      // 仍已知自由 → 继续走
        edge_x = px; edge_y = py;
        walked = t;
        found_edge = true;
      } else {
        break;                           // 进入未知/占据 → 这就是边缘
      }
    }
    if (!found_edge) {return false;}     // 起点即不可走（不该发生，上层已判过）

    // ---- 2) 直连段不得穿过已知占据 ----
    const double link_dx = goal_x_ - edge_x, link_dy = goal_y_ - edge_y;
    const double link_len = std::hypot(link_dx, link_dy);
    if (link_len < 1e-6) {return false;}
    const double lux = link_dx / link_len, luy = link_dy / link_len;
    for (double t = 0.0; t <= link_len; t += step) {
      const double px = edge_x + lux * t, py = edge_y + luy * t;
      if (blocksDirectLink(cellValueAt(px, py))) {
        RCLCPP_WARN(get_logger(),
          "直连兜底失败：线段在 (%.2f,%.2f) 穿过已知占据格 → 视为不可规划",
          px, py);
        return false;
      }
    }

    // ---- 3) 拼路径：车 → 边缘点（沿直线采样）→ goal ----
    nav_msgs::msg::Path path;
    path.header.frame_id = global_frame_;
    path.header.stamp = now();
    auto append = [&path](double px, double py) {
        geometry_msgs::msg::PoseStamped ps;
        ps.header = path.header;
        ps.pose.position.x = px;
        ps.pose.position.y = py;
        ps.pose.position.z = 0.0;
        ps.pose.orientation.w = 1.0;
        path.poses.push_back(ps);
      };
    // 已走过的部分（已知自由区内，按 step 采样）
    for (double t = 0.0; t < walked; t += step) {append(x_ + ux * t, y_ + uy * t);}
    append(edge_x, edge_y);
    // 直连段（粗糙段）：按同样 step 采样，保证下游 lookahead 有足够点
    for (double t = step; t <= link_len; t += step) {
      append(edge_x + lux * t, edge_y + luy * t);
    }
    append(goal_x_, goal_y_);

    if (path.poses.size() < 2) {return false;}

    path_ = path;
    last_plan_goal_ = {goal_x_, goal_y_};
    last_plan_map_sig_ = mapSignature();
    path_valid_ = true;
    path_pub_->publish(path_);
    RCLCPP_WARN(get_logger(),
      "边缘直连兜底：goal (%.1f,%.1f) 在未知区；从已知边缘 (%.1f,%.1f) 直连，"
      "已知段 %.1f m + 直连段 %.1f m = %zu 点（**粗糙路径**，非精细轨迹）",
      goal_x_, goal_y_, edge_x, edge_y, walked, link_len, path_.poses.size());
    return true;
  }

  // 世界坐标 → costmap 格的**原始值**（0–100 / -1），供未知空间策略判定。
  //
  // 为什么读 master costmap 而不是 static_layer：分层 costmap 的最终可通行性
  // 由所有层共同决定（obstacle/voxel 层也会 marking），端点判定应与规划器看到的
  // **同一份** master 栅格一致。越界返回 -1（未知），安全方向。
  int cellValueAt(double wx, double wy) const
  {
    auto * cm = costmap_ros_ ? costmap_ros_->getCostmap() : nullptr;
    if (cm == nullptr) {return -1;}
    unsigned int mx = 0, my = 0;
    if (!cm->worldToMap(wx, wy, mx, my)) {return -1;}
    return static_cast<int>(cm->getCost(mx, my));
  }

  void plan()
  {
    geometry_msgs::msg::PoseStamped start, goal;
    start.header.frame_id = global_frame_;
    start.header.stamp = now();
    start.pose.position.x = x_; start.pose.position.y = y_; start.pose.position.z = 0.0;
    start.pose.orientation.z = std::sin(yaw_ * 0.5);
    start.pose.orientation.w = std::cos(yaw_ * 0.5);
    goal.header.frame_id = global_frame_;
    goal.header.stamp = now();
    goal.pose.position.x = goal_x_; goal.pose.position.y = goal_y_; goal.pose.position.z = 0.0;
    goal.pose.orientation.w = 1.0;

    last_plan_s_ = now().seconds();

    // ---- 未知空间策略（用户裁定 /）----
    // **为什么在规划前自己检查**：`track_unknown_space: true` 与 Navfn 的
    // `allow_unknown`（默认 true）互相抵消，实际是"未知区随便穿"。
    // 项目正与 Nav2 解绑，故"未知不可走"由我们自己的判据表达（不依赖 Navfn 私有参数），
    // 换规划器时这条口径仍然成立。
    //
    // 检查的是**端点**而非整条路径：整条路径的可通行性由规划器在栅格上保证；
    // 我们额外守的是"不要从没看过的地方起步、也不要奔着没看过的地方去"。
    {
      const auto cls_start = classifyCell(cellValueAt(x_, y_));
      const auto cls_goal = classifyCell(cellValueAt(goal_x_, goal_y_));
      // ** 边缘直连兜底**：goal 在未知区不是"不可规划"，而是"需要直连兜底"。
      // 判据（用户裁定）：从已知区域边缘直接连一条直线到目标点 —— 这一步本来就是粗路径。
      // 起点仍必须已知自由（车不能从没看过的地方出发）；goal 未知时走兜底分支。
      if (cls_goal == CellClass::kUnknown && cls_start == CellClass::kFree &&
        direct_link_enabled_)
      {
        if (tryDirectLinkFallback()) {return;}
      }
      const auto rej = planRejectionReason(cls_start, cls_goal);
      if (rej != PlanRejection::kNone) {
        path_valid_ = false;
        // 限流：同一理由只在变化时告警，避免 20 Hz 刷屏
        if (rej != last_rejection_) {
          last_rejection_ = rej;
          RCLCPP_WARN(get_logger(),
            "拒绝规划（%s）：起点=(%.2f,%.2f) 类=%d 终点=(%.2f,%.2f) 类=%d "
            "—— 未知/占据区不可作为起终点（Q9/Q11）",
            toString(rej), x_, y_, static_cast<int>(cls_start),
            goal_x_, goal_y_, static_cast<int>(cls_goal));
        }
        return;
      }
      last_rejection_ = PlanRejection::kNone;
    }

    try {
      nav_msgs::msg::Path path = planner_->createPlan(start, goal, []() {return false;});
      if (path.poses.size() >= 2) {
        path_ = path;
        // 绑定：规划目标身份 + 地图签名（规划时刻）；仅当三者随路径一致时路径才可继续使用
        last_plan_goal_ = {goal_x_, goal_y_};
        last_plan_map_sig_ = mapSignature();
        path_valid_ = true;
        path_pub_->publish(path_);
        RCLCPP_INFO(get_logger(), "规划成功：%zu 点", path_.poses.size());
      } else {
        // 空路径 → 当前路径失效（fail-stop；不再沿旧路径 lookaheadRef）
        path_valid_ = false;
        RCLCPP_WARN(get_logger(), "规划失败：路径为空 → 路径失效");
      }
    } catch (const std::exception & ex) {
      // 规划异常 → 当前路径失效（fail-stop）
      path_valid_ = false;
      RCLCPP_WARN(get_logger(), "规划异常：%s → 路径失效", ex.what());
    }
  }

  // 取路径上距车最近投影点后 lookahead 处的参考点与切线
  bool lookaheadRef(double * rx, double * ry, double * tx, double * ty)
  {
    const auto & poses = path_.poses;
    if (poses.size() < 2) {return false;}
    // 最近点（只向前看，避免倒车）
    size_t best = 0;
    double best_d = std::numeric_limits<double>::infinity();
    for (size_t i = 0; i < poses.size(); ++i) {
      const double d = std::hypot(poses[i].pose.position.x - x_, poses[i].pose.position.y - y_);
      if (d < best_d) {best_d = d; best = i;}
    }
    double acc = 0.0;
    size_t i = best;
    for (; i + 1 < poses.size(); ++i) {
      const double segx = poses[i + 1].pose.position.x - poses[i].pose.position.x;
      const double segy = poses[i + 1].pose.position.y - poses[i].pose.position.y;
      const double seg = std::hypot(segx, segy);
      if (acc + seg >= lookahead_m_) {
        const double t = seg <= 1e-9 ? 0.0 : (lookahead_m_ - acc) / seg;
        *rx = poses[i].pose.position.x + t * segx;
        *ry = poses[i].pose.position.y + t * segy;
        const double n = seg <= 1e-9 ? 1.0 : seg;
        *tx = segx / n; *ty = segy / n;
        return true;
      }
      acc += seg;
    }
    // 路径末端
    const size_t last = poses.size() - 1;
    *rx = poses[last].pose.position.x; *ry = poses[last].pose.position.y;
    const double segx = poses[last].pose.position.x - poses[last - 1].pose.position.x;
    const double segy = poses[last].pose.position.y - poses[last - 1].pose.position.y;
    const double n = std::max(std::hypot(segx, segy), 1e-9);
    *tx = segx / n; *ty = segy / n;
    return true;
  }

  void publish(double v, double w)
  {
    geometry_msgs::msg::TwistStamped cmd;
    cmd.header.stamp = now();
    cmd.header.frame_id = base_frame_;
    cmd.twist.linear.x = v;
    cmd.twist.angular.z = w;
    cmd_pub_->publish(cmd);
    updateProgress(v, w);
  }

  // 进展诊断：喂本拍**已下发**的速度与实时位姿，发布非命令型 JSON（不改变任何控制输出）。
  void updateProgress(double v, double w)
  {
    agc_ground::progress::Sample smp;
    smp.now_s = now().seconds();
    smp.x = x_;
    smp.y = y_;
    smp.yaw = yaw_;
    smp.cmd_v = v;
    smp.cmd_w = w;
    smp.safety_non_driving = safety_non_driving_;
    const agc_ground::progress::Decision & d = progress_monitor_.step(smp);
    const bool changed = d.state != last_status_state_;
    if (!changed && smp.now_s - last_status_s_ <
      1.0 / std::max(recovery_status_rate_hz_, 1e-3))
    {
      return;
    }
    std::ostringstream os;
    os << std::fixed;
    os.precision(3);
    os << "{\"enabled\":true,\"detection\":true,\"recovery_capable\":false,"
       << "\"arm\":\"baseline\","
       << "\"state\":\"" << d.state << "\","
       << "\"classification\":\"" << d.classification << "\","
       << "\"stalled_s\":" << d.stalled_s << ","
       << "\"progress_m\":" << d.progress_m << ","
       << "\"progress_rad\":" << d.progress_rad << ","
       << "\"events_total\":" << d.events << ","
       << "\"cmd_v\":" << v << ",\"cmd_w\":" << w << ","
       << "\"safety_enforce\":" << (recovery_safety_enforce_ ? "true" : "false") << ","
       << "\"safety_state\":\"" << safety_state_ << "\","
       << "\"sim_s\":" << smp.now_s << "}";
    std_msgs::msg::String msg;
    msg.data = os.str();
    recovery_status_pub_->publish(msg);
    last_status_state_ = d.state;
    last_status_s_ = smp.now_s;
  }

  void tick()
  {
    if (!active_ || !controller_ || !planner_) {return;}
    // 目标失效（valid=false）→ 安全停车（fail-safe stop），先于路径跟随 / 重规划。
    // 地面失效动作与空中 `freeze`（冻结位姿 / 悬停）**分别定义**：地面=有期限保持后安全停车。
    if (!goal_valid_) {
      publish(0.0, 0.0);
      return;
    }
    if (state_ != agc_msgs::msg::AgcTaskState::GROUND_APPROACH || !have_odom_ || !have_goal_) {
      publish(0.0, 0.0);
      return;
    }
    if (std::hypot(goal_x_ - x_, goal_y_ - y_) <= goal_tol_m_) {
      publish(0.0, 0.0);
      return;
    }
    if (needReplan(now().seconds())) {plan();}
    // 路径失效（规划失败 / 绑定破坏且重规划未成功）：默认 fail-stop，不沿失效旧路径继续 lookaheadRef。
    // `stop_on_invalid` 为显式 opt-out（默认 True；置 False 才回落到旧路径，见 ADR-0013）。
    if (!path_valid_ && stop_on_invalid_) {
      publish(0.0, 0.0);
      return;
    }
    double rx, ry, tx, ty;
    if (!lookaheadRef(&rx, &ry, &tx, &ty)) {
      publish(0.0, 0.0);
      return;
    }

    // LQR：把车拉向 lookahead（参考速度沿路径切向）
    agc_control::State st;
    st.pos = Eigen::Vector3d(x_, y_, 0.0);
    st.vel = Eigen::Vector3d(vx_, vy_, 0.0);
    agc_control::Reference ref;
    ref.pos = Eigen::Vector3d(rx, ry, 0.0);
    ref.vel = Eigen::Vector3d(v_ref_ * tx, v_ref_ * ty, 0.0);
    ref.acc = Eigen::Vector3d::Zero();
    const Eigen::Vector3d acc = controller_->computeAcceleration(st, ref);

    // ⚠ （见 ADR-0009）**适用性标注 —— 非完整差速动力学映射**（本批**不**重写控制律）：
    // 共享 LQR 输出为**世界系加速度**（3 自由度，holonomic；与 air 同一模型），此处把世界系
    // 期望速度积分后**仅**取车体系前进分量 `bx`（`lin=clamp(bx,0,v_max)`）与航向 `atan2(by,bx)`。
    // 由此**丢弃 / 截断**以下自由度（**不**代表 air 与 ground 同等闭环）：
    // · `clamp(bx, 0, v_max)` **丢弃倒车**（bx<0 一律置 0）与超速；
    // · 侧向 `by` **只**转成偏航速率（`k_yaw·atan2(by, max(bx,0.1))`），**丢弃纯横向自由度**
    // （差速车无法直接产生车体横向速度 vy_body）；`max(bx,0.1)` 在 bx≤0 时对 by 放大 → 低速 / 原地大 yaw；
    // · 无加速度 / 轮速动力学约束（LQR 的 acc_max 不能直接映射为轮加速度）。
    // 故此为**参考滤波 + 运动学近似**，其可达速率集 ⊊ 世界系 holonomic 参考集；须**单独**做可达性 /
    // 跟踪对拍（验收脚本 analytic 对拍），**不得**据 air（无障碍、holonomic 参考）结论外推 ground 同等闭环。
    const double dt = 1.0 / std::max(rate_hz_, 1e-3);
    double vx_des = vx_ + acc.x() * dt;
    double vy_des = vy_ + acc.y() * dt;
    const double speed = std::hypot(vx_des, vy_des);
    if (speed > v_max_) {vx_des *= v_max_ / speed; vy_des *= v_max_ / speed;}

    // world → 车体系
    const double bx = std::cos(yaw_) * vx_des + std::sin(yaw_) * vy_des;
    const double by = -std::sin(yaw_) * vx_des + std::cos(yaw_) * vy_des;

    const double lin = std::clamp(bx, 0.0, v_max_);
    const double ang = std::clamp(k_yaw_ * std::atan2(by, std::max(bx, 0.1)), -w_max_, w_max_);
    publish(lin, ang);
  }

  // ---- 参数 / 输入 ----
  std::string base_frame_, global_frame_;
  std::string planner_plugin_, planner_id_, ctrl_plugin_;
  std::string odom_topic_, goal_topic_, state_topic_, cmd_raw_topic_, path_topic_;
  std::string goal_info_topic_;   // 目标有效性伴随诊断话题（ADR-0013）

  // 卡死诊断（ADR-0054）：只观测与上报，不生成恢复动作。
  agc_ground::progress::Monitor progress_monitor_;
  std::string recovery_status_topic_, safety_status_topic_;
  double recovery_status_rate_hz_{5.0};
  bool recovery_safety_enforce_{true};
  std::string safety_state_;
  bool safety_non_driving_{false};
  double last_status_s_{-1.0e9};
  std::string last_status_state_{"NORMAL"};
  double rate_hz_{20.0}, replan_period_s_{2.0}, replan_disp_m_{1.0}, goal_tol_m_{0.3};
  double max_path_age_s_{5.0};
  bool stop_on_invalid_{true};
  // 未知空间策略的诊断状态（限流告警用）
  PlanRejection last_rejection_{PlanRejection::kNone};
  // 边缘直连兜底开关（；缺省开启，0/false 用于对照）
  bool direct_link_enabled_{true};
  double lookahead_m_{1.0}, k_yaw_{1.5}, v_max_{1.5}, w_max_{2.0};
  double v_ref_{1.0};

  bool active_{false}, have_odom_{false}, have_goal_{false}, force_replan_{false};
  // 目标有效性（由伴随诊断驱动；默认 true 保持既有行为，收到 valid=0 即安全停车）
  bool goal_valid_{true};
  // 路径有效性与绑定：path_valid_ = 最近一次规划成功；绑定 = last_plan_goal_ / last_plan_map_sig_ / last_plan_s_
  bool path_valid_{false};
  uint64_t last_plan_map_sig_{0};
  double x_{0.0}, y_{0.0}, yaw_{0.0}, vx_{0.0}, vy_{0.0};
  double goal_x_{0.0}, goal_y_{0.0};
  uint8_t state_{agc_msgs::msg::AgcTaskState::IDLE};
  double last_plan_s_{-1.0e9};  // 使首帧即可触发首次规划（不受限流影响）
  std::pair<double, double> last_plan_goal_{0.0, 0.0};

  // ---- 组件 ----
  pluginlib::ClassLoader<nav2_core::GlobalPlanner> planner_loader_;
  pluginlib::ClassLoader<agc_control::Controller> ctrl_loader_;
  nav2_core::GlobalPlanner::Ptr planner_;
  agc_control::Controller::Ptr controller_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  std::unique_ptr<nav2_util::NodeThread> costmap_thread_;
  std::shared_ptr<tf2_ros::Buffer> tf_;

  nav_msgs::msg::Path path_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr recovery_status_pub_;
  rclcpp::Subscription<agc_msgs::msg::GroundSafetyStatus>::SharedPtr safety_status_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
  rclcpp::Subscription<agc_msgs::msg::GroundGoalStatus>::SharedPtr goal_info_sub_;
  rclcpp::Subscription<agc_msgs::msg::AgcTaskState>::SharedPtr state_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  agc_control::QosEventMonitor qos_monitor_;
  agc_control::SimClockGuard clock_guard_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<GroundBaseline>(rclcpp::NodeOptions());
  // lifecycle 节点：用 executor 自旋（内部 costmap 由 NodeThread 自旋）
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node->get_node_base_interface());
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
