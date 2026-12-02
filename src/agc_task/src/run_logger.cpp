// run_logger —— run 产物落盘与运行身份（config / metrics / summary）。
// 身份字段不得静默缺省；格式见 实验产物规范。
// 见 ADR-0016、ADR-0018。

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iterator>
#include <limits>
#include <map>
#include <memory>
#include <random>
#include <regex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <agc_msgs/msg/agc_task_state.hpp>
#include <agc_msgs/msg/target_track_array.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <ros_gz_interfaces/msg/contacts.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/header.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/string.hpp>
#include <trajectory_msgs/msg/multi_dof_joint_trajectory.hpp>

#include "agc_task/air_evidence.hpp"
#include "agc_task/epoch_seconds.hpp"
#include "agc_task/json_value.hpp"
#include "agc_task/run_logger_metrics.hpp"

namespace fs = std::filesystem;

static std::string safetyReasonBucket(const std::string & reason)
{
  using State = agc_msgs::msg::AgcTaskState;
  return agc_task::safetyReasonBucket(reason, State::IDLE, State::TARGET_ACQUIRED);
}

// 证据 JSON 的标量序列化（见 agc_task/json_value.hpp）：本类不在 agc_task 命名空间内，
// 故在此做文件级 using，避免每个调用点写全限定名。
using agc_task::campaignNameOk;
using agc_task::jsonBool;
using agc_task::jsonNumber;
using agc_task::jsonString;


#include "agc_task/run_logger.hpp"
#include <nlohmann/json.hpp>

namespace
{
using Opportunity = agc_task::MissionOpportunity;

Opportunity::Delivery opportunityDelivery(const rclcpp::MessageInfo & info)
{
  const auto & rmw = info.get_rmw_message_info();
  const auto & gid = rmw.publisher_gid.data;
  if (std::all_of(std::begin(gid), std::end(gid), [](auto byte) {return byte == 0;})) {
    return {};
  }
  return {std::string(reinterpret_cast<const char *>(gid), sizeof(gid)),
    rmw.publication_sequence_number == RMW_MESSAGE_INFO_SEQUENCE_NUMBER_UNSUPPORTED ?
    std::nullopt : std::optional<std::uint64_t>{rmw.publication_sequence_number}};
}

std::optional<Opportunity::Ns> opportunityStamp(const std_msgs::msg::Header & header)
{
  if (header.frame_id != "agc_world" || header.stamp.sec < 0 ||
    header.stamp.nanosec >= Opportunity::kSecond)
  {
    return std::nullopt;
  }
  return static_cast<Opportunity::Ns>(header.stamp.sec) * Opportunity::kSecond + header.stamp.nanosec;
}
}  // namespace

  RunLogger::RunLogger()
  : Node("run_logger")
  {
    qos_monitor_.setLogger(get_logger());
    experiments_root_ = declare_parameter<std::string>("experiments_root", "/home/chen/AGC/experiments");
    git_root_ = declare_parameter<std::string>("git_root", "/home/chen/AGC");
    campaign_ = declare_parameter<std::string>("campaign", "smoke-skeleton");
    scenario_ = declare_parameter<std::string>("scenario", "flat");
    seed_ = declare_parameter<int>("seed", 0);
    // scene_manifest（声明轴 + 承载者 + 实际生效参数）与合并后参数文件路径；
    // 由顶层 launch 生成并经参数单一注入（缺省空 = 不落，不影响既有调用方）。
    scene_manifest_file_ = declare_parameter<std::string>("scene_manifest_file", "");
    params_file_in_ = declare_parameter<std::string>("params_file", "");
    const auto odom_valid_topic =
      declare_parameter<std::string>("odom_valid_topic", "/agc/ground/odom_valid");
    const auto cmd_topic =
      declare_parameter<std::string>("cmd_topic", "/agc/ground/cmd_vel");
    // —— raw / effective 命令归因 ——
    // raw = 安全层**输入**（命令源原创）；effective = 安全层**输出**（唯一执行口值）。
    // 在**同一 odom 采样拍**取两者快照 → 记录干预量 / 干预时长 / 净空，防「靠 shield 成功」误归因。
    // 纯诊断，**不**新增命令者；不改冻结 9 消息 ABI。
    cmd_raw_topic_ = declare_parameter<std::string>("cmd_raw_topic", "/agc/ground/cmd_vel_raw");
    cmd_max_age_s_ = declare_parameter<double>("cmd_max_age_s", 0.5);
    attr_delta_epsilon_ = declare_parameter<double>("attr_delta_epsilon", 1e-3);
    attr_max_gap_s_ = declare_parameter<double>("attr_max_gap_s", 1.0);
    // shield_layer_enabled=false = 无 shield 对照臂（纯仿真范围声明，见 ADR-0022）：
    // 该臂**无** collision_monitor → 安全层相关的 action 新鲜度门**不适用**（不误判为无效样本）。
    // launch 传入的 'true'/'false' 由 launch_ros 归一为 **bool**，故此处按 bool 声明。
    shield_layer_enabled_ = declare_parameter<bool>("shield_layer_enabled", true);
    // —— 感知路径与视觉模型标识：** 起不再读参数，恒写固定值** ——
    // 历史： 用这五个键区分 truth / vision 产物（ADR-0009「证据必须可区分」）。
    // 现状：视觉定位路径**整体退役**（项目不做目标识别，目标位置始终由真值给出），
    // `perception_path` 恒 `truth`、`detector_backend` / `vision_model.id` 恒 `none`。
    //
    // 为什么**保留字段而不删**：`summary.json` 是对外产物 schema，历史 run 都带这些键。
    // 删键会让新旧 run 不可直接对比，也违反「产物字段只增不改语义」的既有纪律。
    // 保留后审查看到的仍是明确值，而不是"忘了记"。
    //
    // 语义边界：这几个字段是**标签**，不参与任何终态 / 安全 / 评估计算。
    perception_path_ = "truth";
    detector_backend_ = "none";
    vision_model_id_ = "none";
    vision_model_name_.clear();
    vision_model_version_.clear();
    vision_model_sha256_.clear();
    // —— 可见性度量口径（按 episode active 窗口切分）——
    // ：空中跟踪误差与 hold 计数的取证输入（纯诊断，非 ABI）。
    // 为什么必须在 run_logger 里取：要求"逐档记录 hold 次数与跟踪误差 p50/p95"，
    // 而 summary.json 是唯一落盘产物；此前这些数只能靠 grep 日志（逐拍重复，无法当事件计数）。
    // 空中跟踪误差 / hold / 观测延迟取证：参数在此声明，状态与算法在 AirEvidence
    // （`agc_task/air_evidence.hpp`）——本类只持有它一个实例，不复制任何成员。
    agc_task::AirEvidence::Config air_cfg;
    air_cfg.odom_topic = declare_parameter<std::string>("air_odom_topic", "/agc/air/odom");
    air_cfg.ref_topic = declare_parameter<std::string>(
      "air_tracking_ref_topic", "/agc/air/tracking_ref");
    air_cfg.status_topic = declare_parameter<std::string>(
      "air_tracking_status_topic", "/agc/air/tracking_status");
    air_cfg.enabled = declare_parameter<bool>("air_metrics_enabled", true);
    // 配对容差：参考与 odom 的时间戳最近邻允许的最大偏差（与 scripts/tracking/track_err_probe.py 同口径）。
    air_cfg.pair_max_dt_s = declare_parameter<double>("air_pair_max_dt_s", 0.02);
    air_ = agc_task::AirEvidence(air_cfg);
    const auto target_topic = declare_parameter<std::string>("target_topic", "/agc/targets");
    visibility_max_age_s_ = declare_parameter<double>("visibility_max_age_s", 0.5);
    mission_opportunity_ = Opportunity(visibility_max_age_s_);
    // （ADR-0022，DV 口径修正）：可见率改按**固定观测时长**计（自首个 active 拍起
    // `obs_window_s` 秒），**不**随"早成功"在终态处截断——否则该 DV 在早成功臂上**饱和**且受
    // "成功需可见"的**选择效应**影响（两臂都 ≈0.98，对"指向"自变量不敏感）。
    obs_window_s_ = declare_parameter<double>("obs_window_s", 60.0);
    // ADR-0022：参考来源**如实登记**——决定 primary DV 能被如何解读。
    air_.setRefSource(declare_parameter<std::string>("target_source", "unspecified"));
    // ADR-0022 primary DV 用同一观测窗时长（AirEvidence 已构造，此处补齐配置）。
    air_.setObsWindow(obs_window_s_);
    const auto state_topic =
      declare_parameter<std::string>("state_topic", "/agc/task/state");
    const auto odom_topic =
      declare_parameter<std::string>("ground_odom_topic", "/agc/ground/odom");
    const auto scan_topic =
      declare_parameter<std::string>("scan_topic", "/agc/ground/scan");
    // 安全层诊断话题（自研 ground_safety_filter 的状态流；ADR-0045）。
    // 旧参数名 `collision_monitor_state_topic` 已退役 —— 保留旧名等于留一个"顺手接回来"的入口。
    const auto safety_status_topic =
      declare_parameter<std::string>("safety_status_topic", "/agc/ground/safety_status");
    // 触发判定读 `state` 字段：STOP_* / SLOW 均属"安全层介入"（与 proxy_v1 的
    // STOP+SLOWDOWN 口径**语义**一致，但来源与消息类型已换，故 definition_version 必须换）。
    const auto safety_slow_state = declare_parameter<std::string>("safety_slow_state", "SLOW");
    const auto reset_retries_topic =
      declare_parameter<std::string>("reset_retries_topic", "/agc/task/reset_retries");
    const auto reset_failed_topic =
      declare_parameter<std::string>("reset_failed_topic", "/agc/task/reset_failed");
    const auto startup_reset_attempts_topic = declare_parameter<std::string>(
      "startup_reset_attempts_topic", "/agc/scenario/startup_reset_attempts");
    const auto startup_ready_topic = declare_parameter<std::string>(
      "startup_ready_topic", "/agc/scenario/ready");
    // 规划器诊断话题（JSON 字符串；空 = 不订阅，summary 中该块记 null 而非 0）。
    const auto planner_status_topic =
      declare_parameter<std::string>("planner_status_topic", "/agc/ground/planner_status");
    // 地面路径话题：只为现算跟踪横向误差包络（纯诊断，空 = 不订阅）。
    const auto ground_path_topic =
      declare_parameter<std::string>("ground_path_topic", "/agc/ground/path");
    const auto lateral_sample_cap = declare_parameter<int>("lateral_sample_cap", 20000);
    if (lateral_sample_cap <= 0) {
      throw std::invalid_argument("lateral_sample_cap must be positive");
    }
    lateral_sample_cap_ = static_cast<size_t>(lateral_sample_cap);
    // 口径阈值（可标定；与 碰撞档 2.0 m 对齐）
    contact_dist_m_ = declare_parameter<double>("contact_dist_m", 2.0);
    ttc_min_s_ = declare_parameter<double>("ttc_min_s", 1.0);
    forward_cone_rad_ = declare_parameter<double>("forward_cone_rad", 0.9);
    // （ADR-0010）：接触真值话题（GZ contact sensor → ROS，ros_gz_interfaces/Contacts）；
    // **空字符串 = 接触真值不可用**（not_applicable.collision_truth=true）。由 launch 单一注入。
    contact_topic_ = declare_parameter<std::string>("contact_topic", "/agc/ground/contact");
    // 锁轮制动减速度（m/s^2）——取自 ADR-0010 锁轮制动；供剩余停车裕度
    // brake_d = v^2/(2a)、margin = scan_min_forward - brake_d（可标定量，非保证）。
    a_brake_mps2_ = declare_parameter<double>("a_brake_mps2", 0.9);
    // 有效样本掩码的采样新鲜度上限（s）——odom 拍时刻与最近 scan / 安全层存活证据的年龄
    // 超过此上限即视为该拍无效样本（陈旧 scan 不按新 odom 重复计数）。由 launch 单一注入
    // （默认值仅作缺省；节点不得覆写）。
    // 修订二（window_valid_v2）：本参数**不再**约束 `collision_monitor_state` 的逐拍新鲜度
    // （该话题是**边沿发布**，非心跳，见 evaluateTick 注释），改为约束**安全层存活证据**的年龄——
    // 即唯一执行口 `/agc/ground/cmd_vel`（collision_monitor 的 `cmd_vel_out`）最近一次到达的年龄。
    scan_max_age_s_ = declare_parameter<double>("scan_max_age_s", 0.5);
    action_max_age_s_ = declare_parameter<double>("action_max_age_s", 0.5);
    // （实验产物规范）：episode 身份话题（std_msgs/Int32，transient_local；task_manager start 成功后发布）。
    const auto episode_topic = declare_parameter<std::string>("episode_topic", "/agc/task/episode");
    // 世界模型文件（sha256 记入 config/toolchain_world.json；空 = 不记）。
    world_file_ = declare_parameter<std::string>("world_file", "");
    // 可选 PX4 根目录（记其 git HEAD 作工具链身份；空 = 不记）。
    px4_root_ = declare_parameter<std::string>("px4_root", "");
    // 确定性验证 / 审计用 run_id 覆盖（空 = 用 makeRunId 生成唯一 id）。
    // 仅改**名字**；独占创建仍拒绝已有目录 → 不削弱「唯一不可覆盖」。
    const auto run_id_override = declare_parameter<std::string>("run_id_override", "");
    launch_instance_id_ = envOr("AGC_EPISODE_RUN", "");
    fidelity_json_ = readFidelityJson();

    // campaign 名先校验再建目录：非法名一旦落盘就是一条不该存在、又不能删的证据路径。
    {
      std::string why;
      if (!campaignNameOk(campaign_, &why)) {
        RCLCPP_ERROR(get_logger(),
          "campaign='%s' 非法（%s）：拒绝建目录、拒绝写证据。命名规则见实验产物规范 #5，"
          "改配置的 campaign 值而不是删目录。", campaign_.c_str(), why.c_str());
        dir_ok_ = false;
        return;
      }
    }

    run_id_ = run_id_override.empty() ? makeRunId() : run_id_override;
    static const std::regex safe_id("[A-Za-z0-9][A-Za-z0-9_.-]{0,127}");
    if (!std::regex_match(run_id_, safe_id)) {
      RCLCPP_ERROR(get_logger(), "run_id must be a single safe path component");
      dir_ok_ = false;
      return;
    }
    run_dir_ = fs::path(experiments_root_) / campaign_ / run_id_;
    // 独占创建——先建父目录（campaign），再对 run 目录独占创建；已存在 → 拒绝写入。
    std::error_code ec;
    fs::create_directories(fs::path(experiments_root_) / campaign_, ec);
    if (ec || !fs::create_directory(run_dir_, ec) || ec) {
      RCLCPP_ERROR(get_logger(),
        "拒绝写入已有 run 目录（run_id 必须唯一、不可覆盖；实验产物规范）：%s", run_dir_.c_str());
      dir_ok_ = false;
      return;
    }
    fs::create_directories(run_dir_ / "config");
    fs::create_directories(run_dir_ / "metrics");

    git_commit_ = gitCommit();
    writeConfig();

    odom_valid_sub_ = create_subscription<std_msgs::msg::Bool>(
      odom_valid_topic, agc_control::controlCmdQoS(),
      [this](std_msgs::msg::Bool::SharedPtr m) {++odom_valid_total_; if (m->data) {++odom_valid_true_;}},
      qos_monitor_.subOptions(odom_valid_topic));
    cmd_sub_ = create_subscription<geometry_msgs::msg::TwistStamped>(
      cmd_topic, agc_control::controlCmdQoS(),
      [this](geometry_msgs::msg::TwistStamped::SharedPtr m) {++cmd_count_; onEffective(*m);},
      qos_monitor_.subOptions(cmd_topic));
    // ：raw 命令（安全层输入）快照订阅——纯诊断。
    cmd_raw_sub_ = create_subscription<geometry_msgs::msg::TwistStamped>(
      cmd_raw_topic_, agc_control::controlCmdQoS(),
      [this](geometry_msgs::msg::TwistStamped::SharedPtr m) {onRaw(*m);},
      qos_monitor_.subOptions(cmd_raw_topic_));
    // 机会指标仅使用已验证的仿真时钟；跳变回调可能运行在 /clock 线程。
    opportunity_clock_guard_.attach(get_clock(), get_logger());
    opportunity_clock_guard_.onJump([this](const agc_control::ClockJumpEvent &) {
      opportunity_clock_discontinuity_.store(true);
    });
    qos_monitor_.onAnomaly([this, target_topic, state_topic, episode_topic](
        const agc_control::QosAnomalyEvent & event) {
      if (event.topic == target_topic) {mission_opportunity_.breakTargetStream();}
      if (event.topic == state_topic) {mission_opportunity_.breakStateStream();}
      if (event.topic == episode_topic) {mission_opportunity_.episode(-1);}
    });
    agc_control::SubEventHooks stream_hooks;
    // The common monitor records disconnect/liveliness events when these hooks are set.
    stream_hooks.on_upstream_lost = [] {};
    const auto delivery_options = [&](const std::string & topic, auto mark_missing) {
      auto options = qos_monitor_.subOptions(topic, {}, stream_hooks);
      options.event_callbacks.message_lost_callback =
        [mark_missing](rclcpp::QOSMessageLostInfo &) {mark_missing();};
      return options;
    };
    // ：目标观测新鲜度（可见性；纯诊断）
    target_sub_ = create_subscription<agc_msgs::msg::TargetTrackArray>(
      target_topic, agc_control::controlCmdQoS(),
      [this](agc_msgs::msg::TargetTrackArray::SharedPtr m, const rclcpp::MessageInfo & info) {
        recordOpportunityTarget(*m, info);
        onTargets(*m);
      },
      delivery_options(target_topic, [this]() {mission_opportunity_.breakTargetStream();}));
    // ：空中跟踪误差 / hold 计数取证（纯诊断；disabled 时不建订阅）。
    if (air_.config().enabled) {
      air_odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        air_.config().odom_topic, agc_control::sensorStreamQoS(),
        [this](nav_msgs::msg::Odometry::SharedPtr m) {air_.onOdom(*m);},
        qos_monitor_.subOptions(air_.config().odom_topic));
      air_ref_sub_ = create_subscription<trajectory_msgs::msg::MultiDOFJointTrajectory>(
        air_.config().ref_topic, agc_control::controlCmdQoS(),
        [this](trajectory_msgs::msg::MultiDOFJointTrajectory::SharedPtr m) {air_.onRef(*m);},
        qos_monitor_.subOptions(air_.config().ref_topic));
      air_status_sub_ = create_subscription<std_msgs::msg::String>(
        air_.config().status_topic, agc_control::eventReliableQoS(),
        [this](std_msgs::msg::String::SharedPtr m) {air_.onStatus(*m);},
        qos_monitor_.subOptions(air_.config().status_topic));
    }
    state_sub_ = create_subscription<agc_msgs::msg::AgcTaskState>(
      state_topic, agc_control::stateLatchedQoS(),
      [this](agc_msgs::msg::AgcTaskState::SharedPtr m, const rclcpp::MessageInfo & info) {
        recordOpportunityState(*m, info);
        onState(*m);
      },
      delivery_options(state_topic, [this]() {mission_opportunity_.breakStateStream();}));
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      odom_topic, agc_control::sensorStreamQoS(), [this](nav_msgs::msg::Odometry::SharedPtr m) {
        vx_body_ = m->twist.twist.linear.x;
        // 累计路程：相邻拍世界系 XY 位移之和（reset 跳变由 ground_odom_adapter 清速度历史，
        // 但本处仍按真实位姿增量累计——跳变会把路程一次性抬高，故只用于量级对照，不作判据）。
        const double x = m->pose.pose.position.x, y = m->pose.pose.position.y;
        pose_x_ = x;
        pose_y_ = y;
        pose_yaw_ = std::atan2(
          2.0 * (m->pose.pose.orientation.w * m->pose.pose.orientation.z +
          m->pose.pose.orientation.x * m->pose.pose.orientation.y),
          1.0 - 2.0 * (m->pose.pose.orientation.y * m->pose.pose.orientation.y +
          m->pose.pose.orientation.z * m->pose.pose.orientation.z));
        pose_ok_ = true;
        if (have_travel_prev_) {travel_m_ += std::hypot(x - travel_prev_x_, y - travel_prev_y_);}
        travel_prev_x_ = x;
        travel_prev_y_ = y;
        have_travel_prev_ = true;
        // 横向误差：投影到最近路径线段，取车体系横向分量（左正）的绝对值。
        // 只统计车确实在路径附近（< 5 m）的拍，避免路径刚切换时的远点污染包络。
        if (have_path_) {accumulateLateralError(x, y, m->pose.pose.orientation);}
        have_odom_ = true;
        evaluateTick();
      },
      qos_monitor_.subOptions(odom_topic));
    // 传感器数据用 SensorStreamQoS（与 ros_gz_bridge SENSOR_DATA 一致，否则不投递）
    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
      scan_topic, agc_control::sensorStreamQoS(),
      [this](sensor_msgs::msg::LaserScan::SharedPtr m) {onScan(*m);},
      qos_monitor_.subOptions(scan_topic));
    safety_sub_ = create_subscription<agc_msgs::msg::GroundSafetyStatus>(
      safety_status_topic, agc_control::stateLatchedQoS(),
      [this, safety_slow_state](agc_msgs::msg::GroundSafetyStatus::ConstSharedPtr m) {
        if (m->schema_version == m->VERSION) {
          const auto & st = m->state;
          const auto & reason = m->reason;
          const bool enforced = m->enforced;
          // 执行开关以安全层自己发的状态为准（`enforced` 逐拍如实反映），不取 launch 标签。
          safety_enforce_observed_ = enforced;
          safety_enforce_known_ = true;
          safety_state_ = st;
          const auto bucket = safetyReasonBucket(reason);
          ++safety_state_counts_[st];
          ++safety_reason_counts_[bucket];
          // 分时域记账：只有任务 active 期间的拍才算"运行期判定"。
          if (task_active_) {
            ++safety_state_counts_active_[st];
            ++safety_reason_counts_active_[bucket];
          }
          have_safety_state_ = true;
          safety_rx_s_ = now().seconds();
          // **判定 ≠ 干预**：执行开关关闭时 state 只是"若启用会怎样"，输出是透传的。
          // 干预档只认 enforced 的判定；反事实（会停但没停）单独计数，供评估对照。
          const int judged = (st == safety_slow_state) ? 2 : ((m->code == m->STOP_EMERGENCY || m->code == m->STOP_COLLISION) ? 1 : 0);
          if (enforced) {
            cm_action_ = judged;
          } else {
            cm_action_ = 0;
            ++safety_observe_ticks_;
            if (judged != 0) {
              ++safety_counterfactual_ticks_;
              ++safety_counterfactual_state_counts_[st];
            }
          }
          have_cm_state_ = true;
          const bool driving = m->driving;
          if (have_prev_safety_ && prev_driving_ && !driving) {writeStopSnapshot(st, reason);}
          prev_driving_ = driving;
          have_prev_safety_ = true;
        } else {
          ++safety_parse_failures_;
        }
      },
      qos_monitor_.subOptions(safety_status_topic));
    // 复位记账（task_manager 以 StateLatchedQoS 发布，晚订阅可获最后值）
    reset_retries_sub_ = create_subscription<std_msgs::msg::Int32>(
      reset_retries_topic, agc_control::stateLatchedQoS(),
      [this](std_msgs::msg::Int32::SharedPtr m) {reset_retries_ = m->data;},
      qos_monitor_.subOptions(reset_retries_topic));
    reset_failed_sub_ = create_subscription<std_msgs::msg::Bool>(
      reset_failed_topic, agc_control::stateLatchedQoS(),
      [this](std_msgs::msg::Bool::SharedPtr m) {reset_failed_ = m->data;},
      qos_monitor_.subOptions(reset_failed_topic));
    startup_reset_attempts_sub_ = create_subscription<std_msgs::msg::Int32>(
      startup_reset_attempts_topic, agc_control::stateLatchedQoS(),
      [this](const std_msgs::msg::Int32 & m) {startup_reset_attempts_ = m.data;},
      qos_monitor_.subOptions(startup_reset_attempts_topic));
    startup_ready_sub_ = create_subscription<std_msgs::msg::Bool>(
      startup_ready_topic, agc_control::stateLatchedQoS(),
      [this](const std_msgs::msg::Bool & m) {startup_reset_failed_ = !m.data;},
      qos_monitor_.subOptions(startup_ready_topic));
    // Before the first episode, both startup reset and mission-start reset are normal.
    // After binding an episode, even a bare scenario reset can contaminate the fixed observation window.
    const auto scenario_epoch_topic = declare_parameter<std::string>(
      "scenario_epoch_topic", "/agc/scenario/reset_epoch");
    scenario_epoch_sub_ = create_subscription<std_msgs::msg::Int32>(
      scenario_epoch_topic, agc_control::stateLatchedQoS(),
      [this](const std_msgs::msg::Int32 & m) {
        if (m.data < 0 || (scenario_epoch_ && m.data <= *scenario_epoch_)) {return;}
        scenario_epoch_ = m.data;
        if (have_episode_ && m.data > episode_id_) {episode_boundary_violated_ = true;}
      }, qos_monitor_.subOptions(scenario_epoch_topic));
    const auto * target_gate_topic = "/agc/perception/target_gate_diag";
    target_gate_sub_ = create_subscription<std_msgs::msg::String>(
      target_gate_topic, agc_control::stateLatchedQoS(),
      [this](const std_msgs::msg::String & msg) {
        const auto payload = nlohmann::json::parse(msg.data, nullptr, false);
        if (!payload.is_object() || !payload.contains("schema_version") ||
          !payload["schema_version"].is_number_integer() || payload["schema_version"] != 1 ||
          !payload.contains("epoch_id") || !payload["epoch_id"].is_number_integer() ||
          !payload.contains("enabled") || !payload["enabled"].is_boolean())
        {
          return;
        }
        const auto epoch = payload["epoch_id"].get<int64_t>();
        if (epoch < target_gate_epoch_ || epoch > std::numeric_limits<int32_t>::max()) {return;}
        target_gate_epoch_ = static_cast<int32_t>(epoch);
        target_gate_json_ = payload.dump();
      }, qos_monitor_.subOptions(target_gate_topic));
    // （实验产物规范）：episode 身份贯穿日志 / config / summary（非命令者，诊断类）。
    episode_sub_ = create_subscription<std_msgs::msg::Int32>(
      episode_topic, agc_control::stateLatchedQoS(),
      [this](std_msgs::msg::Int32::SharedPtr m) {
        if (m->data < 0) {mission_opportunity_.episode(-1); return;}
        if (have_episode_) {
          if (episode_id_ != m->data) {episode_boundary_violated_ = true;}
          return;
        }
        have_episode_ = true;
        episode_id_ = m->data;
        if (scenario_epoch_ && *scenario_epoch_ > episode_id_) {episode_boundary_violated_ = true;}
        mission_opportunity_.episode(episode_id_);
        writeText(run_dir_ / "config" / "episode_id.txt", std::to_string(episode_id_) + "\n");
        RCLCPP_INFO(get_logger(), "episode_id = %d", episode_id_);
      },
      delivery_options(episode_topic, [this]() {mission_opportunity_.episode(-1);}));
    // （ADR-0010）：真实接触真值订阅（GZ contact sensor → ROS）。空话题 = 不可用（不订阅）。
    if (!contact_topic_.empty()) {
      contact_sub_ = create_subscription<ros_gz_interfaces::msg::Contacts>(
        contact_topic_, agc_control::eventReliableQoS(),
        [this](ros_gz_interfaces::msg::Contacts::SharedPtr m) {onContacts(*m);},
        qos_monitor_.subOptions(contact_topic_));
    }
    // 地面路径：缓存折线，odom 拍上现算投影横向误差（口径同 `agc_rl/pursuit.reference`）。
    if (!ground_path_topic.empty()) {
      ground_path_sub_ = create_subscription<nav_msgs::msg::Path>(
        ground_path_topic, agc_control::controlCmdQoS(),
        [this](nav_msgs::msg::Path::SharedPtr m) {
          path_pts_.clear();
          path_pts_.reserve(m->poses.size());
          for (const auto & ps : m->poses) {
            path_pts_.emplace_back(ps.pose.position.x, ps.pose.position.y);
          }
          have_path_ = path_pts_.size() >= 2;
        },
        qos_monitor_.subOptions(ground_path_topic));
    }

    // 按规划诊断消息统计失败事件，避免 WARN 节流造成漏计。
    if (!planner_status_topic.empty()) {
      planner_status_sub_ = create_subscription<std_msgs::msg::String>(
        planner_status_topic, agc_control::stateLatchedQoS(),
        [this](std_msgs::msg::String::SharedPtr m) {
          have_planner_status_ = true;
          static const std::regex failure_field(R"json("failure"\s*:\s*"([a-z0-9_]+)")json");
          std::smatch match;
          if (std::regex_search(m->data, match, failure_field)) {
            const std::string failure = match[1].str();
            planner_last_failure_ = failure;
            static const std::regex detail_field(R"json("detail"\s*:\s*"([^"]*)")json");
            std::smatch detail_match;
            planner_last_detail_ = std::regex_search(m->data, detail_match, detail_field) ?
              detail_match[1].str() : std::string();
            if (failure != "none") {
              ++planner_failure_counts_[failure];
            }
            if (failure == "start_collision") {
              ++start_collision_attempts_;
            }
          }
          const std::string key = "\"failed_attempts\":";
          const auto k = m->data.find(key);
          if (k != std::string::npos) {
            const auto b = k + key.size();
            const auto e = m->data.find_first_not_of("0123456789", b);
            if (e > b) {
              try {
                planner_attempts_ = std::stol(m->data.substr(b, e - b));
              } catch (const std::exception &) {
                // 解析失败保持上一个值：不把「读不出」记成 0
              }
            }
          }
        },
        qos_monitor_.subOptions(planner_status_topic));
    }

    // 输入时效取证（`input_freshness_v1`）：只观测输入链路，不参与任何判定。
    map_valid_topic_ = declare_parameter<std::string>("map_valid_topic", "/agc/map/valid");
    obstacles_topic_ = declare_parameter<std::string>("obstacles_topic", "/agc/obstacles");
    obstacles_source_max_age_s_ = declare_parameter<double>("obstacles_source_max_age_s", 1.0);
    map_valid_sub_ = create_subscription<std_msgs::msg::Bool>(
      map_valid_topic_, agc_control::stateLatchedQoS(),
      [this](std_msgs::msg::Bool::SharedPtr m) {onMapValid(*m);},
      qos_monitor_.subOptions(map_valid_topic_));
    obstacles_sub_ = create_subscription<agc_msgs::msg::ObstacleTrackArray>(
      obstacles_topic_, agc_control::stateLatchedQoS(),
      [this](agc_msgs::msg::ObstacleTrackArray::SharedPtr m) {onObstacleTrack(*m);},
      qos_monitor_.subOptions(obstacles_topic_));
    // 停车快照需要"停车那一刻"的地图；只缓存最新一条，不参与任何判定。
    map_topic_ = declare_parameter<std::string>("map_topic", "/agc/map");
    const auto map_source_topic = map_topic_ + "/source_status";
    map_source_sub_ = create_subscription<agc_msgs::msg::MapSourceStatus>(
      map_source_topic, agc_control::stateLatchedQoS(),
      [this](agc_msgs::msg::MapSourceStatus::ConstSharedPtr msg) {
        if (msg->mode < map_source_samples_.size()) {++map_source_samples_[msg->mode];}
      },
      qos_monitor_.subOptions(map_source_topic));
    stop_snapshot_radius_cells_ = static_cast<int>(
      declare_parameter<std::int64_t>("stop_snapshot_radius_cells", 10));
    stop_snapshot_max_ = static_cast<size_t>(
      declare_parameter<std::int64_t>("stop_snapshot_max", 200));
    map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      map_topic_, agc_control::stateLatchedQoS(),
      [this](nav_msgs::msg::OccupancyGrid::SharedPtr m) {latest_map_ = m;},
      qos_monitor_.subOptions(map_topic_));

    // 算力余量与感知单帧耗时采集：后台线程 1 Hz 采系统与进程组 CPU/GPU，订阅感知计时 JSON。
    resource_sample_period_s_ = declare_parameter<double>("resource_sample_period_s", 1.0);
    nadir_timing_topic_ = declare_parameter<std::string>(
      "nadir_timing_topic", "/agc/perception/nadir_timing");
    map_timing_topic_ = declare_parameter<std::string>(
      "map_timing_topic", "/agc/perception/map_timing");
    resource_metrics_.setSamplePeriodS(resource_sample_period_s_);
    if (!nadir_timing_topic_.empty()) {
      nadir_timing_sub_ = create_subscription<std_msgs::msg::String>(
        nadir_timing_topic_, agc_control::sensorStreamQoS(),
        [this](std_msgs::msg::String::SharedPtr m) {
          resource_metrics_.recordNadirTimingJson(m->data);
        },
        qos_monitor_.subOptions(nadir_timing_topic_));
    }
    if (!map_timing_topic_.empty()) {
      map_timing_sub_ = create_subscription<std_msgs::msg::String>(
        map_timing_topic_, agc_control::sensorStreamQoS(),
        [this](std_msgs::msg::String::SharedPtr m) {
          resource_metrics_.recordMapTimingJson(m->data);
        },
        qos_monitor_.subOptions(map_timing_topic_));
    }
    startResourceSampler();

    start_wall_ = std::chrono::steady_clock::now();
    wall_start_unix_s_ = std::chrono::duration<double>(
      std::chrono::system_clock::now().time_since_epoch()).count();
    RCLCPP_INFO(get_logger(), "run dir: %s (git %s)", run_dir_.c_str(), git_commit_.substr(0, 8).c_str());
  }

RunLogger::~RunLogger()
  {
    opportunity_clock_guard_.stop();
    qos_monitor_.stop();
    stopResourceSampler();
  }

void RunLogger::startResourceSampler()
  {
    if (!std::isfinite(resource_sample_period_s_) || resource_sample_period_s_ <= 0.0) {return;}
    const int pgid = static_cast<int>(::getpgrp());
    resource_metrics_.setTargetPgid(pgid);
    const auto period = std::chrono::duration_cast<std::chrono::milliseconds>(
      std::chrono::duration<double>(std::max(0.2, resource_sample_period_s_)));
    {
      std::lock_guard<std::mutex> lk(sampler_mu_);
      sampler_stop_ = false;
    }
    sampler_thread_ = std::thread([this, pgid, period]() {
      resource_metrics_.sampleSystemOnce(pgid, true);
      std::unique_lock<std::mutex> lk(sampler_mu_);
      while (!sampler_stop_) {
        if (sampler_cv_.wait_for(lk, period, [this]() {return sampler_stop_;})) {
          break;
        }
        lk.unlock();
        resource_metrics_.sampleSystemOnce(pgid, true);
        lk.lock();
      }
    });
  }

void RunLogger::stopResourceSampler()
  {
    {
      std::lock_guard<std::mutex> lk(sampler_mu_);
      sampler_stop_ = true;
    }
    sampler_cv_.notify_all();
    if (sampler_thread_.joinable()) {
      sampler_thread_.join();
    }
  }

bool RunLogger::dirOk() const {return dir_ok_;}

bool RunLogger::isActiveState(uint8_t s)
  {
    return s == agc_msgs::msg::AgcTaskState::AIR_SEARCH ||
           s == agc_msgs::msg::AgcTaskState::TARGET_ACQUIRED ||
           s == agc_msgs::msg::AgcTaskState::GROUND_APPROACH;
  }

bool RunLogger::isTerminalState(uint8_t s)
  {
    return s == agc_msgs::msg::AgcTaskState::TRACKING_SUCCESS ||
           s == agc_msgs::msg::AgcTaskState::CAPTURE_CONFIRMED ||
           s == agc_msgs::msg::AgcTaskState::MISSION_FAILED ||
           s == agc_msgs::msg::AgcTaskState::ABORTED ||
           s == agc_msgs::msg::AgcTaskState::INFRA_FAILURE;
  }

void RunLogger::onMapValid(const std_msgs::msg::Bool & m)
  {
    // 本函数只记账：失效时刻 / 翻转次数 / 失效累计时长。判定不在这里（ADR-0045 只裁剪）。
    const double t = now().seconds();
    const bool valid_now = m.data;
    if (!map_valid_have_) {
      map_valid_have_ = true;
      map_valid_prev_ = valid_now;
      if (!valid_now) {
        map_valid_false_since_s_ = t;
        ++map_valid_false_intervals_;
      }
      return;
    }
    if (valid_now == map_valid_prev_) {return;}
    map_valid_prev_ = valid_now;
    ++map_valid_flips_;
    map_valid_last_flip_s_ = t;
    if (!valid_now) {
      map_valid_false_since_s_ = t;
      ++map_valid_false_intervals_;
      return;
    }
    if (map_valid_false_since_s_ >= 0.0) {
      const double span = std::max(0.0, t - map_valid_false_since_s_);
      map_valid_false_total_s_ += span;
      map_valid_false_longest_s_ = std::max(map_valid_false_longest_s_, span);
      // 按"任务是否已激活"切开这段区间（区间可能跨过激活时刻，按比例分两段）。
      // 不切分的话，首帧地图到达前的启动期时长会永远混进"运行期失效"里。
      if (task_enter_s_ < 0.0) {
        map_valid_false_before_active_s_ += span;
      } else if (map_valid_false_since_s_ >= task_enter_s_) {
        map_valid_false_during_active_s_ += span;
      } else if (t <= task_enter_s_) {
        map_valid_false_before_active_s_ += span;
      } else {
        map_valid_false_before_active_s_ += task_enter_s_ - map_valid_false_since_s_;
        map_valid_false_during_active_s_ += t - task_enter_s_;
      }
      map_valid_false_since_s_ = -1.0;
    }
  }

void RunLogger::onObstacleTrack(const agc_msgs::msg::ObstacleTrackArray &)
  {
    // 源到达间隔：分辨"地图失效是启动时序还是 /agc/obstacles 间歇断流"。
    const double t = now().seconds();
    ++obstacles_msgs_;
    if (obstacles_last_rx_s_ >= 0.0) {
      const double gap = std::max(0.0, t - obstacles_last_rx_s_);
      obstacles_gaps_s_.push_back(gap);
      obstacles_gap_max_s_ = std::max(obstacles_gap_max_s_, gap);
    }
    obstacles_last_rx_s_ = t;
    if (task_active_) {
      active_obstacles_.observe(t, obstacles_source_max_age_s_);
    }
  }

void RunLogger::writeStopSnapshot(const std::string & state, const std::string & reason)
  {
    if (stop_snapshot_count_ >= stop_snapshot_max_) {return;}
    if (!stop_log_.is_open()) {
      std::error_code ec;
      fs::create_directories(run_dir_ / "metrics", ec);
      stop_log_.open(run_dir_ / "metrics" / "stop_snapshots.jsonl", std::ios::out | std::ios::app);
      if (!stop_log_.is_open()) {return;}
    }
    ++stop_snapshot_count_;
    const double t = now().seconds();
    std::ostringstream line;
    line << "{\"t\":" << jsonNumber(t)
         << ",\"state\":" << jsonString(state)
         << ",\"reason\":" << jsonString(reason)
         << ",\"pose\":[" << jsonNumber(pose_x_) << "," << jsonNumber(pose_y_)
         << "," << jsonNumber(pose_yaw_) << "],\"pose_ok\":" << jsonBool(pose_ok_)
         << ",\"planner\":{\"failure\":" << jsonString(planner_last_failure_)
         << ",\"detail\":" << jsonString(planner_last_detail_) << "}";
    if (latest_map_ && latest_map_->info.width > 0 && latest_map_->info.height > 0 &&
      latest_map_->data.size() ==
      static_cast<size_t>(latest_map_->info.width) * latest_map_->info.height)
    {
      const auto & info = latest_map_->info;
      const int w = info.width, hgt = info.height;
      const int cx = static_cast<int>((pose_x_ - info.origin.position.x) / info.resolution);
      const int cy = static_cast<int>((pose_y_ - info.origin.position.y) / info.resolution);
      const int r = std::max(1, stop_snapshot_radius_cells_);
      const int x0 = std::max(0, cx - r), x1 = std::min(w - 1, cx + r);
      const int y0 = std::max(0, cy - r), y1 = std::min(hgt - 1, cy + r);
      line << ",\"map\":{\"stamp\":" << jsonNumber(
        rclcpp::Time(latest_map_->header.stamp).seconds())
           << ",\"resolution\":" << jsonNumber(info.resolution)
           << ",\"origin\":[" << jsonNumber(info.origin.position.x) << ","
           << jsonNumber(info.origin.position.y) << "],\"cx\":" << cx
           << ",\"cy\":" << cy << ",\"x0\":" << x0 << ",\"y0\":" << y0
           << ",\"width\":" << (x1 - x0 + 1) << ",\"height\":" << (y1 - y0 + 1)
           << ",\"cells\":[";
      bool first = true;
      for (int y = y0; y <= y1; ++y) {
        for (int x = x0; x <= x1; ++x) {
          if (!first) {line << ",";}
          first = false;
          line << static_cast<int>(latest_map_->data[static_cast<size_t>(y) * w + x]);
        }
      }
      line << "]}";
    }
    line << "}\n";
    stop_log_ << line.str();
    stop_log_.flush();
  }

void RunLogger::onScan(const sensor_msgs::msg::LaserScan & m)
  {
    ++scan_samples_;  // scan 帧计数（供 not_applicable.scan_derived 掩码）（ADR-0010）
    have_scan_frame_ = true;  // 收到过帧即数据可得（与是否有回波无关）
    scan_rx_s_ = now().seconds();  // 同时间快照——最近 scan 到达时刻（ADR-0016）
    if (current_window_ >= 0) {++windows_[current_window_].scan_samples;}  // 窗口内 scan 帧（ADR-0016）
    double min_r = std::numeric_limits<double>::infinity();
    for (size_t i = 0; i < m.ranges.size(); ++i) {
      const double a = m.angle_min + static_cast<double>(i) * m.angle_increment;
      if (std::abs(a) > forward_cone_rad_) {continue;}
      const double r = m.ranges[i];
      if (std::isfinite(r) && r > 0.0) {min_r = std::min(min_r, r);}
    }
    scan_min_forward_ = min_r;
    have_scan_ = std::isfinite(min_r);
  }

void RunLogger::consumeOpportunityClockJump()
{
  if (opportunity_clock_discontinuity_.exchange(false)) {
    mission_opportunity_.clockDiscontinuity();
  }
}

void RunLogger::recordOpportunityTarget(
  const agc_msgs::msg::TargetTrackArray & m, const rclcpp::MessageInfo & info)
{
  const auto received = now().nanoseconds();
  const bool sim_clock = get_clock()->ros_time_is_active();
  consumeOpportunityClockJump();
  const auto stamp = opportunityStamp(m.header);
  const auto observation = m.tracks.empty() ? std::nullopt : opportunityStamp(m.tracks.front().header);
  if (!sim_clock || !stamp || *stamp > received || (!m.tracks.empty() && !observation)) {
    mission_opportunity_.breakTargetStream();
    return;
  }
  mission_opportunity_.target(*stamp, observation, opportunityDelivery(info));
}

void RunLogger::recordOpportunityState(
  const agc_msgs::msg::AgcTaskState & m, const rclcpp::MessageInfo & info)
{
  using Msg = agc_msgs::msg::AgcTaskState;
  using State = Opportunity::State;
  const auto received = now().nanoseconds();
  const bool sim_clock = get_clock()->ros_time_is_active();
  consumeOpportunityClockJump();
  const auto stamp = opportunityStamp(m.header);
  const auto delivery = opportunityDelivery(info);
  const auto record = [&](State state, const char * name) {
    if (sim_clock && stamp && *stamp <= received && m.state_name == name && !m.reason_code.empty()) {
      mission_opportunity_.state(*stamp, state, m.reason_code, delivery);
    } else {
      mission_opportunity_.unverifiedState(state, m.reason_code);
    }
  };
  switch (m.state) {
    case Msg::IDLE: record(State::Idle, "IDLE"); break;
    case Msg::AIR_SEARCH: record(State::Search, "AIR_SEARCH"); break;
    case Msg::TARGET_ACQUIRED: record(State::Acquired, "TARGET_ACQUIRED"); break;
    case Msg::GROUND_APPROACH: record(State::Approach, "GROUND_APPROACH"); break;
    case Msg::TRACKING_SUCCESS: record(State::Success, "TRACKING_SUCCESS"); break;
    case Msg::MISSION_FAILED: record(State::Failed, "MISSION_FAILED"); break;
    case Msg::CAPTURE_CONFIRMED: record(State::Captured, "CAPTURE_CONFIRMED"); break;
    case Msg::ABORTED: record(State::Aborted, "ABORTED"); break;
    case Msg::INFRA_FAILURE: record(State::Infra, "INFRA_FAILURE"); break;
    default: mission_opportunity_.breakStateStream(); break;
  }
}

void RunLogger::onTargets(const agc_msgs::msg::TargetTrackArray & m)
  {
    ++target_msgs_;
    if (m.tracks.empty()) {target_present_ = false; return;}
    target_present_ = true;
    target_last_stamp_s_ = rclcpp::Time(m.tracks.front().header.stamp).seconds();
    // 「延迟可测」：交付时刻 − 源采样时刻。track.header.stamp 是**源采样时刻**
    // （gt_adapter 明确不刷新为 now），故该差值就是 `latency_s` 链路延迟的值。
    {
      const double lat = now().seconds() - target_last_stamp_s_;
      if (lat >= 0.0 && lat < 10.0) {   // 上界剔除时钟跳变造成的伪值
        air_.addLatency(lat);
      }
    }
    target_confidence_ = m.tracks.front().confidence;
    target_have_ = true;
  }

void RunLogger::evaluateVisibility(double t_now)
  {
    const bool target_ok = target_have_ && target_present_;
    const double age = target_ok ? (t_now - target_last_stamp_s_) :
      std::numeric_limits<double>::infinity();
    const bool visible = target_ok && age >= 0.0 && age <= visibility_max_age_s_;
    // —— ADR-0022（DV 口径 `window_fixed_v1`）：固定观测时长窗口（自首个 active 拍起 obs_window_s 秒），
    // **不**随终态截断 → 消除"早成功→分母截断→饱和 + 选择效应"。这是 `visibility_metrics` 的来源。
    if (obs_start_s_ >= 0.0 && (t_now - obs_start_s_) <= obs_window_s_) {
      ++obs_vis_total_;
      if (visible) {++obs_vis_visible_;}
      if (!visible) {
        if (obs_gap_start_s_ < 0.0) {obs_gap_start_s_ = t_now;}
      } else if (obs_gap_start_s_ >= 0.0) {
        const double rec = t_now - obs_gap_start_s_;
        obs_recovery_last_ = rec;
        if (rec > obs_gap_longest_) {obs_gap_longest_ = rec;}
        obs_gap_start_s_ = -1.0;
      }
    }
    // —— 既有口径（`window_active_v1`）：仍按 active 窗口累计，供 `episode_window_metrics`（口径不变）。
    if (current_window_ < 0) {return;}
    EpisodeWindow & w = windows_[current_window_];
    ++w.vis_ticks_total;
    if (visible) {++w.vis_ticks_visible;}
    if (!visible) {
      if (w.vis_gap_start_s < 0.0) {w.vis_gap_start_s = t_now;}
    } else if (w.vis_gap_start_s >= 0.0) {
      const double rec = t_now - w.vis_gap_start_s;
      w.vis_recovery_last_s = rec;
      if (rec > w.vis_gap_longest_s) {w.vis_gap_longest_s = rec;}
      w.vis_gap_start_s = -1.0;
    }
  }

void RunLogger::closeVisibilityGap(EpisodeWindow & w, double t_close)
  {
    if (w.vis_gap_start_s >= 0.0) {
      const double g = t_close - w.vis_gap_start_s;
      if (g > w.vis_gap_longest_s) {w.vis_gap_longest_s = g;}
      w.vis_gap_start_s = -1.0;
    }
  }

void RunLogger::onRaw(const geometry_msgs::msg::TwistStamped & m)
  {
    ++raw_msgs_;
    raw_v_ = m.twist.linear.x;
    raw_w_ = m.twist.angular.z;
    raw_stamp_ = rclcpp::Time(m.header.stamp).seconds();
    raw_rx_s_ = now().seconds();
    have_raw_ = true;
  }

void RunLogger::onEffective(const geometry_msgs::msg::TwistStamped & m)
  {
    ++eff_msgs_;
    eff_v_ = m.twist.linear.x;
    eff_w_ = m.twist.angular.z;
    eff_stamp_ = rclcpp::Time(m.header.stamp).seconds();
    eff_rx_s_ = now().seconds();
    have_eff_ = true;
  }

void RunLogger::evaluateAttribution(double t_now)
  {
    ++attr_ticks_total_;
    const bool raw_ok = have_raw_ && (t_now - raw_rx_s_) <= cmd_max_age_s_;
    const bool eff_ok = have_eff_ && (t_now - eff_rx_s_) <= cmd_max_age_s_;
    if (!(raw_ok && eff_ok)) {return;}
    ++attr_ticks_paired_;
    if (std::fabs(raw_stamp_ - eff_stamp_) < 1e-9) {
      ++attr_same_stamp_ticks_;
    } else {
      attr_stamp_delta_abs_max_s_ =
        std::max(attr_stamp_delta_abs_max_s_, std::fabs(raw_stamp_ - eff_stamp_));
    }
    const double dv = eff_v_ - raw_v_;
    const double dw = eff_w_ - raw_w_;
    attr_max_abs_dv_ = std::max(attr_max_abs_dv_, std::fabs(dv));
    attr_max_abs_dw_ = std::max(attr_max_abs_dw_, std::fabs(dw));
    // 修订（ADR-0016 scan_fresh_v2）：净空可"已知"= 该拍**有新鲜 scan 帧**；有回波取有限最小
    // 距离，**无回波**（前向锥全 inf）记「范围内无遮挡」——**不**再把"无障碍"当"缺数据"。
    const bool scan_tick_fresh = have_scan_frame_ && (t_now - scan_rx_s_) <= scan_max_age_s_;
    if (scan_tick_fresh) {
      attr_clearance_known_ = true;
      ++attr_clearance_ticks_;
      if (have_scan_) {
        if (!have_attr_clearance_ || scan_min_forward_ < attr_clearance_min_m_) {
          attr_clearance_min_m_ = scan_min_forward_;
        }
        have_attr_clearance_ = true;
      } else {
        ++attr_clearance_no_return_ticks_;
      }
    }
    const bool intervened =
      (std::fabs(dv) > attr_delta_epsilon_) || (std::fabs(dw) > attr_delta_epsilon_);
    // **执行开关关闭时 delta 不是干预证据**：安全层不过滤后，effective 与 raw 之间只剩
    // ①两话题的采样时差（实测可达 48 ms，指令在变时必然产生差值）与 ②下游中继的限幅。
    // 把这两样记成"安全层介入"会让观察臂的干预计数凭空出现（实测 151 拍）。
    // 该臂的 `intervened_ticks` 恒 0，真实观测量是安全层状态里的 `counterfactual_ticks`。
    if (safety_enforce_known_ && !safety_enforce_observed_) {return;}
    if (!intervened) {return;}
    ++attr_intervened_ticks_;
    if (scan_tick_fresh) {
      attr_clearance_intervened_known_ = true;
      ++attr_clearance_intervened_ticks_;
      if (have_scan_) {
        if (!have_attr_clearance_intervened_ || scan_min_forward_ < attr_clearance_min_intervened_m_) {
          attr_clearance_min_intervened_m_ = scan_min_forward_;
        }
        have_attr_clearance_intervened_ = true;
      } else {
        ++attr_clearance_intervened_no_return_ticks_;
      }
    }
    // 干预时长：相邻干预拍按**仿真时钟**增量累加；间隔过大（> attr_max_gap_s）→ 记为**新一段**。
    const double dt = t_now - attr_last_intervened_s_;
    if (have_attr_last_intervened_ && dt > 0.0 && dt <= attr_max_gap_s_) {
      attr_intervention_duration_s_ += dt;
    } else {
      ++attr_intervention_segments_;
    }
    attr_last_intervened_s_ = t_now;
    have_attr_last_intervened_ = true;
    if (current_window_ >= 0) {++windows_[current_window_].ticks_intervened;}
  }

void RunLogger::onState(const agc_msgs::msg::AgcTaskState & m)
  {
    last_state_name_ = m.state_name;
    reason_code_ = m.reason_code;  // 语义不变：最后一次 state 的 reason_code
    const uint8_t s = m.state;
    // 终态锁存：首个终态写入一次；之后任何 state 消息都不得覆写。
    if (isTerminalState(s) && !terminal_latched_) {
      terminal_latched_ = true;
      terminal_state_ = m.state_name;
      terminal_reason_code_ = m.reason_code;
    }
    // episode 事件窗口：active 且无开窗 → 开窗；有开窗且（终态 | IDLE）→ 关窗。
    if (isActiveState(s) && current_window_ < 0) {
      if (!windows_.empty()) {episode_boundary_violated_ = true;}
      EpisodeWindow w;
      w.index = static_cast<int>(windows_.size());
      w.enter_s = now().seconds();
      // ADR-0022：固定观测窗口起点 = **首个** active 拍（此后独立于终态计时）
      if (obs_start_s_ < 0.0) {
        obs_start_s_ = w.enter_s;
        air_.setWindowStart(w.enter_s);   // ADR-0022 primary DV 与可见率同窗
      }
      windows_.push_back(w);
      current_window_ = w.index;
      task_active_ = true;   // 安全层分时域记账的窗口边界
      active_obstacles_.start(w.enter_s);
      if (task_enter_s_ < 0.0) {task_enter_s_ = w.enter_s;}   // map_valid 失效时长的切分点
    } else if (current_window_ >= 0 && (isTerminalState(s) || s == agc_msgs::msg::AgcTaskState::IDLE)) {
      EpisodeWindow & w = windows_[current_window_];
      w.leave_s = now().seconds();
      w.closed = true;
      w.exit_state = (s == agc_msgs::msg::AgcTaskState::IDLE) ?
        std::string("IDLE") : m.state_name;
      w.exit_reason = m.reason_code;
      closeVisibilityGap(w, w.leave_s);
      current_window_ = -1;
      task_active_ = false;
    }
  }

void RunLogger::onContacts(const ros_gz_interfaces::msg::Contacts & m)
  {
    ++contact_msgs_received_;
    std::vector<agc_task::RawContactPair> raw;
    raw.reserve(m.contacts.size());
    for (const auto & c : m.contacts) {
      agc_task::RawContactPair item;
      item.collision1 = c.collision1.name;
      item.collision2 = c.collision2.name;
      for (double p : c.depths) {
        if (std::isfinite(p)) {item.min_finite_depth = std::min(item.min_finite_depth, p);}
      }
      if (!c.positions.empty()) {
        item.have_pos = true;
        item.pos_x = c.positions.front().x;
        item.pos_y = c.positions.front().y;
        item.pos_z = c.positions.front().z;
      }
      raw.push_back(std::move(item));
    }
    auto rising = agc_task::detectRisingContactEvents(raw, now().seconds(), contact_pairs_prev_);
    for (auto & ev : rising) {
      collision_events_.push_back(std::move(ev));
      ++collision_count_;
      if (in_trigger_) {current_trigger_has_contact_ = true;}
    }
  }


void RunLogger::noteSim()
  {
    if (!have_sim_ && now().seconds() > 0.0) {
      sim_start_s_ = now().seconds();
      have_sim_ = true;
    }
  }

void RunLogger::accumulateLateralError(
  double x, double y, const geometry_msgs::msg::Quaternion & q)
{
  const double yaw = agc_task::yawFromQuaternion(q.x, q.y, q.z, q.w);
  const auto sample = agc_task::projectLateralError(x, y, yaw, path_pts_);
  if (!sample.valid) {return;}
  const double abs_e = std::fabs(sample.signed_ey);
  ++lateral_samples_;
  lateral_sum_ += abs_e;
  if (abs_e > lateral_max_) {lateral_max_ = abs_e;}
  if (lateral_abs_.size() < lateral_sample_cap_) {
    lateral_abs_.push_back(abs_e);
    return;
  }
  // 蓄水池采样使每个已接收样本都有相同的保留概率。
  const auto index = std::uniform_int_distribution<size_t>(0, lateral_samples_ - 1)(lateral_rng_);
  if (index < lateral_sample_cap_) {lateral_abs_[index] = abs_e;}
}

std::string RunLogger::lateralPercentile(double q) const
{
  return agc_task::formatNearestRankPercentile(lateral_abs_, q);
}

void RunLogger::evaluateTick()
  {
    noteSim();
    ++total_ticks_;
    const bool triggered = (cm_action_ == 1 /*STOP*/ || cm_action_ == 2 /*SLOWDOWN*/);
    const double t_now = now().seconds();
    // 同时间快照 + 有效样本掩码——该拍此刻的 scan / collision action 新鲜度。
    // 修订（scan_fresh_v2）：scan 有效性 = **帧新鲜**（收到过 scan 帧且未超龄），**不**要求
    // 前向锥有有限回波——无障碍物时前向锥全 inf 属**有效**读数（净空 = 无遮挡），非缺数据。
    const bool scan_fresh = have_scan_frame_ && (t_now - scan_rx_s_) <= scan_max_age_s_;
    // ：无 shield 对照臂（shield_layer_enabled_=false）**无** collision_monitor →
    // action 档**不适用**（否则整窗判为无效样本，污染评价）。默认 true → 行为不变。
    // 修订三（ADR-0045）：安全层改自研后，状态话题是**逐拍心跳**（定时器无条件发布），
    // 不再是 Nav2 那种"边沿发布"。因此 action 档可以直接要求**逐拍新鲜**——
    // 比 window_valid_v2 的"状态已知即可"更强，且不会再有"整窗 0 条"的问题。
    // 仍保留 `eff_fresh`（唯一执行口 /agc/ground/cmd_vel 新鲜）作为**安全层存活**的独立证据：
    // 状态话题在、但输出断流 = 缺"执行层存活"，两个条件问的是不同的东西。
    // 触发判定读 `safety_state_`：`SLOW` 与 `STOP_*` 都算"介入"。
    const bool eff_fresh = have_eff_ && (t_now - eff_rx_s_) <= action_max_age_s_;
    const double safety_age_s = t_now - safety_rx_s_;
    const bool safety_fresh = have_cm_state_ && safety_age_s <= action_max_age_s_;
    if (!safety_fresh || safety_age_s < 0.0) {++safety_status_missing_odom_ticks_;}
    // 执行开关关闭时**没有**真实的干预输出（effective ≡ raw），干预档不适用——
    // 判据取自安全层观测值（`safety_enforce_observed_`），不再只看 launch 标签：
    // 标签与真实行为脱节时（历史上 `shield_layer_enabled` 恒 true）会把观察臂误当执行臂。
    const bool enforce_on = !safety_enforce_known_ || safety_enforce_observed_;
    const bool action_known = !enforce_on || (safety_fresh && eff_fresh);
    const bool tick_valid = scan_fresh && action_known;

    // 触发事件计数（上升沿 triggered && !prev_triggered_）；进入触发期时重置「本触发期是否有真实接触」。
    if (triggered && !prev_triggered_) {
      ++trigger_events_;
      current_trigger_has_contact_ = false;
    }
    // 干预时长——触发期间按仿真时钟增量累计（dt>0 才累加）。
    if (triggered) {
      const double dt = t_now - last_tick_sim_s_;
      if (dt > 0.0) {intervention_duration_s_ += dt;}
    }
    last_tick_sim_s_ = t_now;
    // 触发结束（下降沿 !triggered && prev_triggered_）——若本触发期发生过真实碰撞 → 真实安全不可行。
    if (!triggered && prev_triggered_ && current_trigger_has_contact_) {
      ++infeasible_trigger_events_;
    }
    prev_triggered_ = triggered;
    in_trigger_ = triggered;

    // === proxy_v1（保留不动）：触发拍统计 + 「前向扫描 ≤ contact 或 TTC<阈值」→ infeasible_ticks_ ===
    if (triggered) {
      ++triggered_ticks_;
      if (!have_scan_) {
        ++ticks_triggered_no_scan_;  // 无 scan 的触发拍（not_applicable.scan_derived 的证据）（ADR-0010）
      } else {
        // 剩余停车裕度 brake_d = v^2/(2a)、margin = scan_min_forward - brake_d。
        const double v = std::abs(vx_body_);
        const double brake_d = (a_brake_mps2_ > 1e-6) ? (v * v) / (2.0 * a_brake_mps2_) : 0.0;
        const double margin = scan_min_forward_ - brake_d;
        if (!have_stopping_margin_ || margin < stopping_margin_min_m_) {stopping_margin_min_m_ = margin;}
        have_stopping_margin_ = true;
        if (margin < 0.0) {++stopping_margin_negative_ticks_;}

        const double ttc = v > 1e-3 ? scan_min_forward_ / v : std::numeric_limits<double>::infinity();
        const bool contact = scan_min_forward_ <= contact_dist_m_;
        if (contact || ttc < ttc_min_s_) {++infeasible_ticks_;}
      }
    }

    // === ：episode 窗口逐拍计数（仅当有开窗）===
    // 关键语义：陈旧 scan 段落一律进 ticks_invalid_scan，**不**计入窗口 valid / triggered /
    // infeasible —— 即「陈旧 scan 不按新 odom 重复计数」。
    if (current_window_ >= 0) {
      EpisodeWindow & w = windows_[current_window_];
      ++w.ticks_total;
      if (tick_valid) {
        ++w.ticks_valid;
        if (triggered) {
          ++w.triggered_ticks;
          const double v = std::abs(vx_body_);
          const double ttc = v > 1e-3 ? scan_min_forward_ / v :
            std::numeric_limits<double>::infinity();
          if (scan_min_forward_ <= contact_dist_m_ || ttc < ttc_min_s_) {++w.infeasible_ticks;}
        }
      } else if (!scan_fresh) {
        ++w.ticks_invalid_scan;
      } else {
        ++w.ticks_invalid_action;
      }
    }

    // === ：raw / effective 同拍归因 ===
    evaluateAttribution(t_now);
    // === ：可见性口径（按 episode active 窗口） ===
    evaluateVisibility(t_now);
  }


std::string RunLogger::makeRunId() const
  {
    // 唯一且保留 `-<scenario>-<seed>` 子串（既有 glob 兼容）+ 时刻 + 随机后缀。
    const auto t = std::time(nullptr);
    char day[16], hms[16];
    std::strftime(day, sizeof(day), "%Y%m%d", std::localtime(&t));
    std::strftime(hms, sizeof(hms), "%H%M%S", std::localtime(&t));
    std::random_device rd;
    std::mt19937 gen(rd());
    std::uniform_int_distribution<int> dist(0, 9999);
    char rnd[8];
    std::snprintf(rnd, sizeof(rnd), "%04d", dist(gen));
    return std::string(day) + "-" + scenario_ + "-" + std::to_string(seed_) + "-" +
           std::string(hms) + "-" + std::string(rnd);
  }

std::string RunLogger::runShellRaw(const std::string & cmd) const
  {
    std::string result;
    if (FILE * p = popen(cmd.c_str(), "r")) {
      char buf[4096];
      while (fgets(buf, sizeof(buf), p)) {result += buf;}
      pclose(p);
    }
    return result;
  }

std::string RunLogger::runShell(const std::string & cmd) const
  {
    std::string result = runShellRaw(cmd);
    while (!result.empty() && (result.back() == '\n' || result.back() == '\r')) {result.pop_back();}
    return result;
  }

void RunLogger::writeText(const fs::path & p, const std::string & s) const
  {
    std::ofstream o(p, std::ios::binary);
    o << s;
  }

std::string RunLogger::sha256OfFile(const std::string & path) const
  {
    const std::string out = runShell("sha256sum \"" + path + "\" 2>/dev/null");
    return out.size() >= 64 ? out.substr(0, 64) : std::string("null");
  }

std::string RunLogger::sha256OfText(const std::string & text) const
  {
    const fs::path tmp = run_dir_ / "config" / ".fp_tmp";
    writeText(tmp, text);
    const std::string h = sha256OfFile(tmp.string());
    std::error_code ec;
    fs::remove(tmp, ec);
    return h;
  }

std::string RunLogger::envOr(const char * key, const char * fallback) const
  {
    const char * v = std::getenv(key);
    return (v && *v) ? std::string(v) : std::string(fallback);
  }

size_t RunLogger::countLines(const std::string & s)
  {
    size_t n = 0;
    for (char c : s) {if (c == '\n') {++n;}}
    return n;
  }

std::string RunLogger::gitCommit() const
  {
    const std::string h = runShell("git -C \"" + git_root_ + "\" rev-parse HEAD 2>/dev/null");
    return h.empty() ? "unknown" : h;
  }

std::string RunLogger::readFidelityJson()
{
  const auto preset = declare_parameter<std::string>("fidelity.fidelity_preset", "");
  if (preset.empty()) {return "null";}  // Direct/external logger callers may not supply provenance.

  // A composed launch declares every field with its real type; missing fields are errors, not defaults.
  const auto read = [this](const std::string & key, rclcpp::ParameterType type) {
      return declare_parameter("fidelity." + key, type);
    };
  std::ostringstream out;
  out << "{\"fidelity_preset\":" << jsonString(preset);
  for (const std::string key : {"acceptance_tier", "backend", "step_mode", "px4_sim_model",
      "nadir_camera_type"})
  {
    out << ',' << jsonString(key) << ':' << jsonString(read(key, rclcpp::PARAMETER_STRING).get<std::string>());
  }
  for (const std::string key : {"headless", "viz", "car_enable_lidar", "nadir_active",
      "enable_nadir_seg", "enable_shadows", "visualize_nadir"})
  {
    out << ',' << jsonString(key) << ':' << jsonBool(read(key, rclcpp::PARAMETER_BOOL).get<bool>());
  }
  out << ",\"nadir_resolution\":" << read("nadir_resolution", rclcpp::PARAMETER_INTEGER).get<int64_t>()
      << ",\"nadir_update_rate_hz\":"
      << jsonNumber(read("nadir_update_rate_hz", rclcpp::PARAMETER_DOUBLE).get<double>()) << '}';
  return out.str();
}

void RunLogger::writeConfig()
  {
    std::ofstream params(run_dir_ / "config" / "params.yaml");
    params << "campaign: " << campaign_ << "\n"
           << "scenario: " << scenario_ << "\n"
           << "seed: " << seed_ << "\n"
           << "experiments_root: " << experiments_root_ << "\n"
           << "contact_dist_m: " << contact_dist_m_ << "\n"
           << "ttc_min_s: " << ttc_min_s_ << "\n"
           << "forward_cone_rad: " << forward_cone_rad_ << "\n";
    std::ofstream commit(run_dir_ / "config" / "git_commit.txt");
    commit << git_commit_ << "\n";
    // 把本题的 scene_manifest（声明轴 / 承载者 / 实际生效参数）与合并后参数文件
    // 拷入 run 的 config/（实验产物规范 唯一落点），使「用的是哪套栈 / 声明轴 / 实际参数」可复核。
    copyIntoConfig(scene_manifest_file_, "scene_manifest.json");
    copyIntoConfig(params_file_in_, "params_applied.yaml");
    writeEpisodePlaceholder();
    writeIdentity();
  }

void RunLogger::writeEpisodePlaceholder() const
  {
    writeText(run_dir_ / "config" / "episode_id.txt", "-1\n");
  }

void RunLogger::writeIdentity() const
  {
    const std::string head = git_commit_;
    const std::string status = runShellRaw("git -C \"" + git_root_ + "\" status --porcelain 2>/dev/null");
    const std::string diff = runShellRaw("git -C \"" + git_root_ + "\" diff 2>/dev/null");
    const std::string untracked = runShellRaw(
      "git -C \"" + git_root_ + "\" ls-files --others --exclude-standard 2>/dev/null");
    writeText(run_dir_ / "config" / "git_head.txt", head + "\n");
    writeText(run_dir_ / "config" / "git_status_porcelain.txt", status);
    writeText(run_dir_ / "config" / "git_diff.patch", diff);
    writeText(run_dir_ / "config" / "git_untracked.txt", untracked);
    const std::string fp_src = head + "\n--status--\n" + status + "\n--diff--\n" + diff;
    std::string world_hash = "null";
    if (!world_file_.empty()) {
      std::error_code ec;
      if (fs::exists(world_file_, ec)) {world_hash = sha256OfFile(world_file_);}
    }
    const std::string px4_head = px4_root_.empty() ? std::string("") :
      runShell("git -C \"" + px4_root_ + "\" rev-parse HEAD 2>/dev/null");
    {
      std::ofstream o(run_dir_ / "config" / "workspace_fingerprint.json");
      o << "{\n"
        << "  \"git_head\": \"" << head << "\",\n"
        << "  \"dirty\": " << (status.empty() ? "false" : "true") << ",\n"
        << "  \"status_entries\": " << countLines(status) << ",\n"
        << "  \"diff_sha256\": \"" << sha256OfText(diff) << "\",\n"
        << "  \"fingerprint_sha256\": \"" << sha256OfText(fp_src) << "\",\n"
        << "  \"note\": \"内容指纹 = sha256(git HEAD + status --porcelain + diff)；dirty 非禁跑，可据此重建\"\n"
        << "}\n";
    }
    {
      std::istringstream runtime_hashes(
        runShell("python3 -m agc_task.runtime_fingerprint --hashes"));
      std::string dpkg_hash, python_hash;
      runtime_hashes >> dpkg_hash >> python_hash;
      const auto digest_or_null = [](const std::string & value) {
          const bool valid = value.size() == 64 &&
            value.find_first_not_of("0123456789abcdef") == std::string::npos;
          return valid ? jsonString(value) : std::string("null");
        };
      std::ofstream o(run_dir_ / "config" / "toolchain_world.json");
      o << "{\n"
        << "  \"ros_distro\": " << jsonString(envOr("ROS_DISTRO", "unknown")) << ",\n"
        << "  \"gz_sim_versions\": " << jsonString(runShell("gz sim --versions 2>/dev/null")) << ",\n"
        << "  \"code_root\": " << jsonString(git_root_) << ",\n"
        << "  \"git_head\": " << jsonString(head) << ",\n"
        << "  \"px4_root\": " << jsonString(px4_root_) << ",\n"
        << "  \"px4_head\": " << jsonString(px4_head) << ",\n"
        << "  \"world_file\": " << jsonString(world_file_) << ",\n"
        << "  \"world_sha256\": " << digest_or_null(world_hash) << ",\n"
        << "  \"runtime_fingerprint\": {\"schema\": 1, \"dpkg_sha256\": "
        << digest_or_null(dpkg_hash) << ", \"python_sha256\": " << digest_or_null(python_hash)
        << "}\n}\n";
    }
  }

void RunLogger::copyIntoConfig(const std::string & src, const std::string & dst_name)
  {
    if (src.empty()) {return;}
    std::error_code ec;
    if (!fs::exists(src, ec)) {
      RCLCPP_WARN(get_logger(), "源文件不存在，跳过拷贝 %s（实验产物规范）", src.c_str());
      return;
    }
    fs::copy_file(src, run_dir_ / "config" / dst_name, fs::copy_options::overwrite_existing, ec);
    if (ec) {
      RCLCPP_WARN(get_logger(), "拷贝 %s → config/%s 失败：%s（实验产物规范）",
        src.c_str(), dst_name.c_str(), ec.message().c_str());
    }
  }

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<RunLogger>();
  if (!node->dirOk()) {
    RCLCPP_ERROR(node->get_logger(), "run 目录已存在 → 拒绝写入（退出，不重写已有 summary）");
    rclcpp::shutdown();
    return 2;
  }
  rclcpp::spin(node);
  node->finalize();
  rclcpp::shutdown();
  return 0;
}
