// run_logger.hpp —— RunLogger 的**声明**（实现分在 run_logger.cpp / run_logger_summary.cpp）。
// `run_logger_summary.cpp` —— `finalize` 与 `summary.json` 的**唯一**写出点。

#ifndef AGC_TASK_RUN_LOGGER_HPP_
#define AGC_TASK_RUN_LOGGER_HPP_

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <random>
#include <sstream>
#include <string>
#include <thread>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <agc_msgs/msg/agc_task_state.hpp>
#include <agc_msgs/msg/ground_safety_status.hpp>
#include <agc_msgs/msg/map_source_status.hpp>
#include <agc_msgs/msg/obstacle_track_array.hpp>
#include <agc_msgs/msg/target_track_array.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <ros_gz_interfaces/msg/contacts.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/string.hpp>

#include "agc_control/qos_profiles.hpp"
#include "agc_control/sim_clock_guard.hpp"
#include <trajectory_msgs/msg/multi_dof_joint_trajectory.hpp>

#include "agc_task/air_evidence.hpp"
#include "agc_task/epoch_seconds.hpp"
#include "agc_task/json_value.hpp"
#include "agc_task/mission_opportunity.hpp"
#include "agc_task/resource_metrics.hpp"
#include "agc_task/run_logger_metrics.hpp"

namespace fs = std::filesystem;

// 证据 JSON 的标量序列化（见 agc_task/json_value.hpp）：本类不在 agc_task 命名空间内，
// 故在此做文件级 using，避免每个调用点写全限定名。
using agc_task::jsonBool;
using agc_task::jsonNumber;
using agc_task::jsonString;


class RunLogger : public rclcpp::Node
{
public:
  RunLogger();
  ~RunLogger() override;

  bool dirOk() const;

  void finalize();

private:
  // 一次**真实碰撞事件**（GZ contact 真值；独立于 proxy_v1「触发拍代理」计数）。
  using CollisionEvent = agc_task::ContactEventRecord;

  // （ADR-0016）：一次 episode 事件窗口（task 进入 active 开窗、离开 active（终态 / IDLE）关窗）。
  // 窗口内以**同时间快照 + 有效样本掩码**逐拍计数（陈旧 scan 一律进 ticks_invalid_scan）。
  struct EpisodeWindow
  {
    int index{0};
    double enter_s{0.0}, leave_s{0.0};   // 开 / 关窗时刻（now().seconds()；可能为 0，仿真未起步）
    bool closed{false};                  // false = finalize 时仍在开窗（显式标注未闭合）
    std::string exit_state, exit_reason; // 关窗时的 state_name / reason_code
    long ticks_total{0}, ticks_valid{0}, ticks_invalid_scan{0}, ticks_invalid_action{0};
    long triggered_ticks{0}, infeasible_ticks{0}, scan_samples{0};
    long ticks_intervened{0};   // 本窗口内 raw≠effective（安全层干预）的拍数
    // ：可见性（分母 = 本窗口拍数）
    long vis_ticks_total{0}, vis_ticks_visible{0};
    double vis_gap_longest_s{0.0}, vis_recovery_last_s{0.0};
    double vis_gap_start_s{-1.0};
  };

  // active / 终态判据（与 task_manager 对齐；active = AIR_SEARCH|TARGET_ACQUIRED|GROUND_APPROACH）。
  static bool isActiveState(uint8_t s);

  static bool isTerminalState(uint8_t s);

  void onScan(const sensor_msgs::msg::LaserScan & m);

  // ：目标观测新鲜度——tgt_age = now − header.stamp。
  void onTargets(const agc_msgs::msg::TargetTrackArray & m);
  void recordOpportunityTarget(
    const agc_msgs::msg::TargetTrackArray & m, const rclcpp::MessageInfo & info);
  void recordOpportunityState(
    const agc_msgs::msg::AgcTaskState & m, const rclcpp::MessageInfo & info);
  void consumeOpportunityClockJump();


  // ：按 episode active 窗口逐拍判可见，记最长失联与恢复时长。
  void evaluateVisibility(double t_now);

  static void closeVisibilityGap(EpisodeWindow & w, double t_close);

  // ：raw 命令快照——纯诊断，不新增命令者。
  void onRaw(const geometry_msgs::msg::TwistStamped & m);

  // ：effective（安全层**输出** = 唯一执行口值）命令快照。
  void onEffective(const geometry_msgs::msg::TwistStamped & m);

  // ：同一 odom 采样拍取 raw / effective 快照 → 干预归因。
  // 「同时间」= **同一采样拍**（两话题各自最近快照均在新鲜窗口内）；另**如实**统计 header.stamp
  // 是否被安全层保持（collision_monitor 可能重打 stamp）——归因**不**以 stamp 相等为前提，
  // 否则重打 stamp 时会漏记（诚实优先）。
  void evaluateAttribution(double t_now);

  // task 状态回调——① 终态锁存（首个终态，之后不得覆写）；② episode 事件窗口分段
  // （进入 active 开窗、离开 active（终态 / IDLE）关窗）。active / 终态定义见
  // [#glossary] …… 与 task_manager 对齐：active = AIR_SEARCH|TARGET_ACQUIRED|GROUND_APPROACH。
  void onState(const agc_msgs::msg::AgcTaskState & m);
  // 输入时效取证：`/agc/map/valid` 的翻转与失效时长、`/agc/obstacles` 的到达间隔。
  void onMapValid(const std_msgs::msg::Bool & m);
  void onObstacleTrack(const agc_msgs::msg::ObstacleTrackArray & m);
  // 停车拍地图快照：把「这一停是哪段地图造成的」留成可离线复核的行式证据。
  void writeStopSnapshot(const std::string & state, const std::string & reason);

  // （ADR-0010）：GZ contact 真值回调——逐帧判定**车↔非车**接触对，按**上升沿去重**计真实碰撞事件。
  // 车侧：名字含 `agc_car`；另一侧：名字非空且不含 `agc_car`（车↔车 / 非车↔非车 / 名缺失不计）。
  void onContacts(const ros_gz_interfaces::msg::Contacts & m);

  // 在 odom 回调时间轴上采到首个非零仿真时间（run 证据 sim_start_s）
  void noteSim();

  // shield_infeasible_rate【proxy_v1，保留历史口径】 + 【gz_contact_v1 真实口径】。
  void evaluateTick();

  // 地面跟踪横向误差：把 odom 位姿投影到最近路径线段并累计 |e_y|（纯诊断）。
  void accumulateLateralError(
    double x, double y, const geometry_msgs::msg::Quaternion & q);

  // 分位数（最近秩法）；样本为空时输出 JSON null。
  std::string lateralPercentile(double q) const;

  std::string makeRunId() const;

  std::string runShellRaw(const std::string & cmd) const;

  std::string runShell(const std::string & cmd) const;

  void writeText(const fs::path & p, const std::string & s) const;

  std::string sha256OfFile(const std::string & path) const;

  std::string sha256OfText(const std::string & text) const;

  std::string envOr(const char * key, const char * fallback) const;

  static size_t countLines(const std::string & s);

  std::string gitCommit() const;

  /// 跟踪误差 / hold / 观测延迟的 JSON 块。
  ///
  /// 三个指标各自的**分母与不适用条件**都显式写出，避免"没有数"被读成"误差为零"：
  /// * `hold_events` —— 来自 tracking_status 的 `frozen` 边沿；无该话题 → `applicable=false`。
  /// * `track_err_*` —— 需要配对样本；`paired_samples==0` → 分位为 null（不是 0）。
  /// * `obs_latency_*` —— 需要 `/agc/targets` 非空样本。
  void writeConfig();
  std::string readFidelityJson();

  // episode_id 初值（-1 = 未收到）；收到 /agc/task/episode 后覆写。
  void writeEpisodePlaceholder() const;

  // （实验产物规范）：代码身份 / dirty diff / 未跟踪清单 / 内容指纹 + 工具链与世界模型哈希。
  // 只落 run 的 config/（实验产物规范）；dirty 工作区非禁跑，但 run 可据此重建。
  void writeIdentity() const;

  void copyIntoConfig(const std::string & src, const std::string & dst_name);

  std::string experiments_root_, git_root_, campaign_, scenario_, run_id_, git_commit_;
  std::string scene_manifest_file_, params_file_in_;
  std::string world_file_, px4_root_;
  int episode_id_{-1};
  bool have_episode_{false};
  bool dir_ok_{true};
  bool episode_boundary_violated_{false};
  bool finalize_started_{false};
  std::string launch_instance_id_, fidelity_json_;
  std::optional<int32_t> scenario_epoch_;
  int32_t target_gate_epoch_{-1};
  std::string target_gate_json_{"null"};
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr episode_sub_, scenario_epoch_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr target_gate_sub_;
  int seed_{0};
  // （ADR-0016）：终态锁存——terminal_state_ = **首个**终态 state_name（空=未观测）；
  // last_state_name_ = 最后观测到的 state_name；terminal_latched_ 标注是否已锁存。
  std::string terminal_state_, last_state_name_, terminal_reason_code_, reason_code_;
  bool terminal_latched_{false};
  size_t odom_valid_total_{0}, odom_valid_true_{0}, cmd_count_{0};
  double contact_dist_m_{2.0}, ttc_min_s_{1.0}, forward_cone_rad_{0.9};
  // （ADR-0010）：接触真值话题（空 = 不可用）+ 锁轮制动减速度
  std::string contact_topic_;
  double a_brake_mps2_{0.9};

  //
  std::optional<int> reset_retries_, startup_reset_attempts_;
  std::optional<bool> reset_failed_, startup_reset_failed_;
  uint8_t cm_action_{0};
  // 安全层状态字符串（自研层的逐拍心跳）+ 解析失败计数（诊断；解析失败**不得**当成未触发）。
  std::string safety_state_;
  std::map<std::string, uint64_t> safety_state_counts_;
  std::map<std::string, uint64_t> safety_reason_counts_;
  uint64_t safety_status_missing_odom_ticks_{0};
  // **任务激活期**计数（`state_ticks_active` / `reason_ticks_active`）。
  //
  // 为什么必须另记一份：安全层是 20 Hz 逐拍心跳，**从节点起来就开始发**，而任务
  // 进入 active（AIR_SEARCH / TARGET_ACQUIRED / GROUND_APPROACH）要等复位与起飞。
  // 首帧有效地图到达之前它必然报 `map valid=false`、`MAP_INVALID`；任务激活前空中
  // 未接管时还有 `NO_PERMIT`。这些拍数进 `state_ticks` 后会被读成"运行期失效"——
  // 实测一轮：`MAP_INVALID` 161 拍、`STOP_EMERGENCY` 66 拍（`corridor d=0.111`，
  // 全部落在 tasks 启动前后 3.3 s 内，真值 `clearance_min_m=1.50`、`collision=0`）。
  // 分时域记账后，"任务期抖动"才是一个可判的量；全量计数保留（诊断仍需）。
  std::map<std::string, uint64_t> safety_state_counts_active_;
  std::map<std::string, uint64_t> safety_reason_counts_active_;
  bool task_active_{false};   ///< 是否处于 task active 窗口（由 `onState` 维护）
  // **判定 vs 干预**（安全层执行开关）：状态心跳里 `enforced=false` 的拍只算"判定"，
  // 不算干预。反事实 = 判定会停 / 会限速、但输出透传（观察臂的核心观测量）。
  std::map<std::string, uint64_t> safety_counterfactual_state_counts_;
  uint64_t safety_observe_ticks_{0};        ///< 收到 enforced=false 的心跳拍数
  uint64_t safety_counterfactual_ticks_{0}; ///< 其中判定会介入（STOP_* / SLOW）的拍数
  /// 执行开关的**观测值**（取自安全层状态 JSON 的 `enforce` 字段，不取 launch 标签）。
  bool safety_enforce_known_{false};
  bool safety_enforce_observed_{true};
  uint64_t safety_parse_failures_{0};
  bool have_safety_state_{false};
  double safety_rx_s_{0.0};
  double vx_body_{0.0}, scan_min_forward_{0.0};
  // 修订（ADR-0016 scan_fresh_v2）：`have_scan_frame_` = **收到过 scan 帧**（有效样本掩码只看帧新鲜度）；
  // `have_scan_` = 前向锥**有有限回波**（无障碍物时全 inf → 无回波 ≠ 无数据）。
  bool have_odom_{false}, have_scan_frame_{false}, have_scan_{false};
  size_t total_ticks_{0}, triggered_ticks_{0}, infeasible_ticks_{0};

  // 地面运动里程与规划失败计数：ADR-0063 的整链结论（`start_collision` 次数、累计路程）
  // 此前只存在于 WARN 日志，`summary.json` 无字段承载，导致数字不可复现。只增不改。
  double travel_m_{0.0};            // 相邻 odom 拍位姿增量的累计（世界系 XY）
  bool have_travel_prev_{false};
  double travel_prev_x_{0.0}, travel_prev_y_{0.0};
  long start_collision_attempts_{0};  // planner_status 中 failure=="start_collision" 的次数
  long planner_attempts_{0};          // planner_status 中 failed_attempts 的末值
  std::map<std::string, size_t> planner_failure_counts_;
  bool have_planner_status_{false};

  // 输入时效取证（`input_freshness_v1`）：此前 `/agc/map/valid` 的边沿与 `/agc/obstacles`
  // 的到达间隔只在 WARN 日志里（且被节流），无法判断"地图失效"是启动时序还是源断流。
  std::string map_valid_topic_, obstacles_topic_;
  rclcpp::Subscription<agc_msgs::msg::MapSourceStatus>::SharedPtr map_source_sub_;
  std::array<uint64_t, 4> map_source_samples_{};
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr map_valid_sub_;
  rclcpp::Subscription<agc_msgs::msg::ObstacleTrackArray>::SharedPtr obstacles_sub_;
  bool map_valid_have_{false}, map_valid_prev_{false};
  uint64_t map_valid_flips_{0}, map_valid_false_intervals_{0};
  double map_valid_false_since_s_{-1.0}, map_valid_false_total_s_{0.0};
  double map_valid_false_longest_s_{0.0}, map_valid_last_flip_s_{-1.0};
  // **失效时长按任务期切分**：`invalid_total_s` 从第一个 `/agc/map/valid` 起记，
  // 因此首帧有效地图之前的那段（启动时序）也计入，读起来永远像"运行期失效"。
  // 这里按"任务首次进入 active 的时刻"切开，两份时长都可独立判读。
  double task_enter_s_{-1.0};                    ///< 首次进 active 的仿真实时刻
  double map_valid_false_before_active_s_{0.0};  ///< 落在任务激活之前的失效时长
  double map_valid_false_during_active_s_{0.0};  ///< 落在任务激活之后的失效时长
  double map_valid_last_s_{-1.0};
  uint64_t obstacles_msgs_{0};
  double obstacles_source_max_age_s_{1.0};
  double obstacles_last_rx_s_{-1.0};
  double obstacles_gap_max_s_{0.0};
  std::vector<double> obstacles_gaps_s_;
  agc_task::ObstacleArrivalWindow active_obstacles_;

  // 停车拍地图快照：状态跳变进入非驱动档时落一行（车周窗格 + 位姿 + 触发原因）。
  // 只在状态**边沿**记录，不给每拍写盘；上限由参数封顶，避免长跑无限增长。
  std::string map_topic_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  nav_msgs::msg::OccupancyGrid::SharedPtr latest_map_;
  double pose_x_{0.0}, pose_y_{0.0}, pose_yaw_{0.0};
  bool pose_ok_{false};
  std::string planner_last_failure_, planner_last_detail_;
  bool have_prev_safety_{false}, prev_driving_{false};
  std::ofstream stop_log_;
  size_t stop_snapshot_count_{0}, stop_snapshot_max_{200};
  int stop_snapshot_radius_cells_{10};

  // 地面跟踪横向误差（|e_y|，车体系左正）：从已发布路径 + odom 现算投影。
  // 为什么不从消费端取：消费端逐拍算 e_y 供控制律，但不落盘；本节点纯诊断、不新增命令者。
  // 投影口径与 `agc_rl/pursuit.reference` 一致（线段投影 + 车体系横向分量）。
  std::vector<std::pair<double, double>> path_pts_;  // 最近一条路径的 XY 折线
  bool have_path_{false};
  size_t lateral_samples_{0};
  size_t lateral_sample_cap_{0};
  double lateral_sum_{0.0}, lateral_max_{0.0};
  std::vector<double> lateral_abs_;
  std::mt19937_64 lateral_rng_;


  // （gz_contact_v1）：真实接触事件 + 触发事件 / 干预时长 / 剩余停车裕度 / 有效样本掩码
  uint64_t collision_count_{0}, contact_msgs_received_{0}, scan_samples_{0};
  long trigger_events_{0}, infeasible_trigger_events_{0};
  long ticks_triggered_no_scan_{0}, stopping_margin_negative_ticks_{0};
  double intervention_duration_s_{0.0}, stopping_margin_min_m_{0.0};
  bool have_stopping_margin_{false};
  bool prev_triggered_{false}, in_trigger_{false}, current_trigger_has_contact_{false};
  double last_tick_sim_s_{0.0};
  std::vector<CollisionEvent> collision_events_;
  std::unordered_set<std::string> contact_pairs_prev_;

  // （ADR-0016）：有效样本掩码新鲜度阈值（scan 帧 / 安全层存活证据到达时刻）+ episode 事件窗口。
  double scan_max_age_s_{0.5}, action_max_age_s_{0.5};
  double scan_rx_s_{0.0};
  bool have_cm_state_{false};
  std::vector<EpisodeWindow> windows_;
  int current_window_{-1};

  // ：raw / effective 命令归因——同一 odom 拍快照 + 干预量 / 时长 / 净空。
  std::string cmd_raw_topic_;
  double cmd_max_age_s_{0.5}, attr_delta_epsilon_{1e-3}, attr_max_gap_s_{1.0};
  bool shield_layer_enabled_{true};
  // （ADR-0009）：感知路径与视觉模型标识（新键；默认 = truth / none，既有行为不变）
  std::string perception_path_, vision_model_id_, vision_model_name_,
    vision_model_version_, vision_model_sha256_;
  // 识别后端标签：视觉定位路径退役后恒为 none（字段保留仅为 schema 不漂移）
  std::string detector_backend_;
  double raw_v_{0.0}, raw_w_{0.0}, raw_stamp_{0.0}, raw_rx_s_{0.0};
  double eff_v_{0.0}, eff_w_{0.0}, eff_stamp_{0.0}, eff_rx_s_{0.0};
  bool have_raw_{false}, have_eff_{false};
  uint64_t raw_msgs_{0}, eff_msgs_{0};
  uint64_t attr_ticks_total_{0}, attr_ticks_paired_{0}, attr_same_stamp_ticks_{0};
  uint64_t attr_intervened_ticks_{0}, attr_intervention_segments_{0};
  double attr_stamp_delta_abs_max_s_{0.0}, attr_max_abs_dv_{0.0}, attr_max_abs_dw_{0.0};
  double attr_intervention_duration_s_{0.0}, attr_last_intervened_s_{0.0};
  bool have_attr_last_intervened_{false};
  double attr_clearance_min_m_{0.0}, attr_clearance_min_intervened_m_{0.0};
  bool have_attr_clearance_{false}, have_attr_clearance_intervened_{false};
  // 修订（scan_fresh_v2）：净空**已知**拍数（有新鲜 scan 帧）与其**无回波**（范围内无遮挡）子计数。
  uint64_t attr_clearance_ticks_{0}, attr_clearance_no_return_ticks_{0};
  uint64_t attr_clearance_intervened_ticks_{0}, attr_clearance_intervened_no_return_ticks_{0};
  bool attr_clearance_known_{false}, attr_clearance_intervened_known_{false};
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_raw_sub_;

  // ：可见性口径
  double visibility_max_age_s_{0.5};
  // （ADR-0022）：固定观测时长窗口（自首个 active 拍起）；口径版本 `window_fixed_v1`
  double obs_window_s_{60.0};
  double obs_start_s_{-1.0};            // 首个 active 拍时刻（<0 = 未开始）
  long obs_vis_total_{0}, obs_vis_visible_{0};
  double obs_gap_start_s_{-1.0}, obs_gap_longest_{0.0}, obs_recovery_last_{0.0};
  rclcpp::Subscription<agc_msgs::msg::TargetTrackArray>::SharedPtr target_sub_;
  bool target_have_{false}, target_present_{false};
  double target_last_stamp_s_{0.0};
  float target_confidence_{0.0f};
  uint64_t target_msgs_{0};

  agc_task::MissionOpportunity mission_opportunity_;
  std::atomic_bool opportunity_clock_discontinuity_{false};
  agc_control::SimClockGuard opportunity_clock_guard_;


  // ---- 空中跟踪误差 / hold / 观测延迟取证 ----
  // 空中跟踪误差 / hold / 观测延迟取证（状态与算法在 AirEvidence，不在此复制）。
  agc_task::AirEvidence air_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr air_odom_sub_;
  rclcpp::Subscription<trajectory_msgs::msg::MultiDOFJointTrajectory>::SharedPtr air_ref_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr air_status_sub_;

  std::chrono::steady_clock::time_point start_wall_;
  // 起止事件 + RTF（sim 缺省 -1.0；have_sim_ 标注是否采到仿真时间）
  double sim_start_s_{-1.0}, sim_end_s_{-1.0};
  bool have_sim_{false};
  double wall_start_unix_s_{0.0}, wall_end_unix_s_{0.0};
  fs::path run_dir_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr odom_valid_sub_, reset_failed_sub_,
    startup_ready_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_sub_;
  rclcpp::Subscription<agc_msgs::msg::AgcTaskState>::SharedPtr state_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  // 安全层状态（自研 ground_safety_filter 的 JSON 诊断话题，std_msgs/String）。
  // **不再**依赖 nav2_msgs（ADR-0045）：安全层已自研，读它的消息类型等于把 Nav2 私有
  // 接口变成持久依赖。
  rclcpp::Subscription<agc_msgs::msg::GroundSafetyStatus>::SharedPtr safety_sub_;
  // 规划器诊断话题（`/agc/ground/planner_status`，JSON 字符串）。
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr planner_status_sub_;
  // 地面路径（`nav_msgs/Path`）：只为算横向误差包络，**不**参与任何判定。
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr ground_path_sub_;
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr reset_retries_sub_, startup_reset_attempts_sub_;
  // 接触真值订阅（contact_topic 为空时不创建）
  rclcpp::Subscription<ros_gz_interfaces::msg::Contacts>::SharedPtr contact_sub_;

  // 算力余量与感知耗时采集（后台 1 Hz 采样，不阻塞 ROS 回调）
  void startResourceSampler();
  void stopResourceSampler();
  double resource_sample_period_s_{1.0};
  std::string nadir_timing_topic_, map_timing_topic_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr nadir_timing_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr map_timing_sub_;
  agc_task::ResourceMetricsCollector resource_metrics_;
  std::mutex sampler_mu_;
  std::condition_variable sampler_cv_;
  bool sampler_stop_{false};
  std::thread sampler_thread_;
  agc_control::QosEventMonitor qos_monitor_;
};

#endif  // AGC_TASK_RUN_LOGGER_HPP_
