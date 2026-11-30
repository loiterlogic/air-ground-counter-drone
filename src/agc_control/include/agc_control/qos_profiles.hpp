// agc_control/qos_profiles.hpp —— 全仓统一 QoS 策略契约与中间件活性/错配监控。
//
// 设计目标：
// 1. 按数据语义固化四档核心 Profile（SensorStream / ControlCmd / StateLatched / EventReliable）
//    及两档 PX4 uXRCE-DDS 桥接显式适配器（Px4Out / Px4In），消除业务代码散写魔法数字；
// 2. 提供零 ROS 依赖的纯核 RxO 兼容性判据（checkQosCompatibility），支持离线全图校验；
// 3. 提供 QosEventMonitor：为发布者/订阅者统一挂载 incompatible_qos / incompatible_type /
//    deadline / liveliness / matched 回调，将静默零送达转化为显式 RCLCPP_ERROR + 异常计数，
//    并在不破坏仿真时钟域（低 RTF / 暂停）的前提下，通过中间件活性事件即时感知上游离线。

#pragma once

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include <rclcpp/event_handler.hpp>
#include <rclcpp/logger.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/publisher_options.hpp>
#include <rclcpp/qos.hpp>
#include <rclcpp/subscription_options.hpp>
#include <rmw/qos_profiles.h>
#include <rmw/types.h>

namespace agc_control
{

// ============================================================================
// 1. 纯核：QoS 语义规格与 OMG DDS RxO 兼容性判据（零 ROS 运行时依赖，可独立单测）
// ============================================================================

enum class QosReliability : std::uint8_t
{
  BestEffort = 0,
  Reliable = 1,
};

enum class QosDurability : std::uint8_t
{
  Volatile = 0,
  TransientLocal = 1,
};

enum class QosLiveliness : std::uint8_t
{
  Automatic = 0,
  ManualByTopic = 1,
};

struct QosSpec
{
  std::size_t depth{1};
  QosReliability reliability{QosReliability::Reliable};
  QosDurability durability{QosDurability::Volatile};
  /// 0 表示无限（不启用 DDS Deadline；仿真时钟域下默认关闭，避免低 RTF / 暂停误触发）。
  std::int64_t deadline_ms{0};
  QosLiveliness liveliness{QosLiveliness::Automatic};
  /// 0 表示无限租约。
  std::int64_t liveliness_lease_ms{0};
};

struct QosCompatibilityResult
{
  bool compatible{true};
  std::vector<std::string> incompatible_policies;

  std::string summary() const
  {
    if (compatible) {return "COMPATIBLE";}
    std::string out;
    for (std::size_t i = 0; i < incompatible_policies.size(); ++i) {
      if (i > 0) {out += ",";}
      out += incompatible_policies[i];
    }
    return out;
  }
};

/// OMG DDS Request-vs-Offered（RxO）兼容性核查：Offered 必须「不弱于」Requested。
inline QosCompatibilityResult checkQosCompatibility(
  const QosSpec & offered,
  const QosSpec & requested) noexcept
{
  QosCompatibilityResult res;
  // Reliability: BEST_EFFORT offered 无法满足 RELIABLE requested
  if (offered.reliability == QosReliability::BestEffort &&
    requested.reliability == QosReliability::Reliable)
  {
    res.compatible = false;
    res.incompatible_policies.emplace_back("RELIABILITY");
  }
  // Durability: VOLATILE offered 无法满足 TRANSIENT_LOCAL requested
  if (offered.durability == QosDurability::Volatile &&
    requested.durability == QosDurability::TransientLocal)
  {
    res.compatible = false;
    res.incompatible_policies.emplace_back("DURABILITY");
  }
  // Deadline: offered_period <= requested_period（0 代表无限）
  if (requested.deadline_ms > 0 &&
    (offered.deadline_ms <= 0 || offered.deadline_ms > requested.deadline_ms))
  {
    res.compatible = false;
    res.incompatible_policies.emplace_back("DEADLINE");
  }
  // Liveliness kind & lease: offered_kind >= requested_kind 且 offered_lease <= requested_lease
  if (offered.liveliness == QosLiveliness::Automatic &&
    requested.liveliness == QosLiveliness::ManualByTopic)
  {
    res.compatible = false;
    res.incompatible_policies.emplace_back("LIVELINESS");
  } else if (requested.liveliness_lease_ms > 0 &&
    (offered.liveliness_lease_ms <= 0 ||
    offered.liveliness_lease_ms > requested.liveliness_lease_ms))
  {
    res.compatible = false;
    res.incompatible_policies.emplace_back("LIVELINESS");
  }
  return res;
}

/// 将 rmw_qos_policy_kind_t 译为可读策略名，用于 RCLCPP_ERROR 告警。
inline const char * qosPolicyName(std::int32_t policy_kind) noexcept
{
  switch (policy_kind) {
    case RMW_QOS_POLICY_INVALID: return "INVALID";
    case RMW_QOS_POLICY_DURABILITY: return "DURABILITY";
    case RMW_QOS_POLICY_DEADLINE: return "DEADLINE";
    case RMW_QOS_POLICY_LIVELINESS: return "LIVELINESS";
    case RMW_QOS_POLICY_RELIABILITY: return "RELIABILITY";
    case RMW_QOS_POLICY_HISTORY: return "HISTORY";
    case RMW_QOS_POLICY_LIFESPAN: return "LIFESPAN";
    case RMW_QOS_POLICY_DEPTH: return "DEPTH";
    case RMW_QOS_POLICY_LIVELINESS_LEASE_DURATION: return "LIVELINESS_LEASE_DURATION";
    case RMW_QOS_POLICY_AVOID_ROS_NAMESPACE_CONVENTIONS: return "AVOID_ROS_NAMESPACE_CONVENTIONS";
    default: return "UNKNOWN";
  }
}

/// 标准 Profile 对应的纯核规格常量，便于离线契约校验。
inline constexpr QosSpec sensorStreamSpec(std::size_t depth = 1) noexcept
{
  return QosSpec{depth, QosReliability::BestEffort, QosDurability::Volatile, 0,
    QosLiveliness::Automatic, 0};
}

inline constexpr QosSpec controlCmdSpec(std::int64_t deadline_ms = 0) noexcept
{
  return QosSpec{1, QosReliability::Reliable, QosDurability::Volatile, deadline_ms,
    QosLiveliness::Automatic, 0};
}

inline constexpr QosSpec stateLatchedSpec(std::size_t depth = 1) noexcept
{
  return QosSpec{depth, QosReliability::Reliable, QosDurability::TransientLocal, 0,
    QosLiveliness::Automatic, 0};
}

inline constexpr QosSpec eventReliableSpec(std::size_t depth = 10) noexcept
{
  return QosSpec{depth, QosReliability::Reliable, QosDurability::Volatile, 0,
    QosLiveliness::Automatic, 0};
}

inline constexpr QosSpec px4OutSpec(std::size_t depth = 1) noexcept
{
  return QosSpec{depth, QosReliability::BestEffort, QosDurability::TransientLocal, 0,
    QosLiveliness::Automatic, 0};
}

inline constexpr QosSpec px4InSpec() noexcept
{
  return controlCmdSpec(0);
}

// ============================================================================
// 2. 四档核心 rclcpp::QoS 构造器 + PX4 显式适配器 + 可选 Deadline/Liveliness 修饰器
// ============================================================================

inline rclcpp::QoS withDeadline(
  rclcpp::QoS qos,
  std::chrono::milliseconds period)
{
  if (period.count() > 0) {
    qos.deadline(period);
  }
  return qos;
}

inline rclcpp::QoS withLiveliness(
  rclcpp::QoS qos,
  rmw_qos_liveliness_policy_t policy,
  std::chrono::milliseconds lease_duration)
{
  qos.liveliness(policy);
  if (lease_duration.count() > 0) {
    qos.liveliness_lease_duration(lease_duration);
  }
  return qos;
}

/// 高频传感器流（RGBD、点云、LiDAR、CameraInfo、高频 Odom、耗时遥测、就绪探针）：
/// BEST_EFFORT + VOLATILE + KEEP_LAST(1)，宁丢旧帧绝不积压。
inline rclcpp::QoS sensorStreamQoS(std::size_t depth = 1)
{
  return rclcpp::QoS(rclcpp::KeepLast(depth == 0 ? 1 : depth))
         .best_effort()
         .durability_volatile();
}

/// 控制命令与最新值覆盖的实时参考（/agc/ground/cmd_vel*、/model/agc_car/cmd_vel、目标/路径/轨迹）：
/// RELIABLE + VOLATILE + KEEP_LAST(1) + 可选 Deadline（默认关闭，保护仿真暂停/低 RTF）。
inline rclcpp::QoS controlCmdQoS(
  std::chrono::milliseconds deadline = std::chrono::milliseconds{0})
{
  auto qos = rclcpp::QoS(rclcpp::KeepLast(1))
    .reliable()
    .durability_volatile();
  return withDeadline(qos, deadline);
}

/// 锁存状态与准静态真源（地图、任务状态、就绪标志、复位纪元、控制许可、诊断快照）：
/// RELIABLE + TRANSIENT_LOCAL + KEEP_LAST(1)，晚订阅立即可得最近一帧。
inline rclcpp::QoS stateLatchedQoS(std::size_t depth = 1)
{
  return rclcpp::QoS(rclcpp::KeepLast(depth == 0 ? 1 : depth))
         .reliable()
         .transient_local();
}

/// 离散可靠事件（停留/捕获事件、链路中断命令与确认、接触碰撞、诊断告警）：
/// RELIABLE + VOLATILE + KEEP_LAST(10)，突发事件不丢失、不相互覆盖。
inline rclcpp::QoS eventReliableQoS(std::size_t depth = 10)
{
  return rclcpp::QoS(rclcpp::KeepLast(depth == 0 ? 1 : depth))
         .reliable()
         .durability_volatile();
}

/// PX4 uXRCE-DDS `/fmu/out/*` 显式适配：PX4 侧发布 BEST_EFFORT + TRANSIENT_LOCAL。
inline rclcpp::QoS px4OutQoS(std::size_t depth = 1)
{
  return rclcpp::QoS(rclcpp::KeepLast(depth == 0 ? 1 : depth))
         .best_effort()
         .transient_local();
}

/// PX4 uXRCE-DDS `/fmu/in/*` 显式适配：RELIABLE + VOLATILE + KEEP_LAST(1)。
/// 兼容 PX4 uXRCE BEST_EFFORT reader 与本仓可靠诊断监听者。
inline rclcpp::QoS px4InQoS()
{
  return controlCmdQoS();
}

// ============================================================================
// 3. 中间件级 QoS 错配告警与活性监控器（QosEventMonitor）
// ============================================================================

enum class QosAnomalyKind : std::uint8_t
{
  IncompatibleQos = 0,
  IncompatibleType = 1,
  DeadlineMissed = 2,
  LivelinessLost = 3,
  MessageLost = 4,
};

struct QosAnomalyEvent
{
  QosAnomalyKind kind{QosAnomalyKind::IncompatibleQos};
  bool is_publisher{false};
  std::string topic;
  std::string policy_name;
  std::int32_t total_count{0};
  std::int32_t count_change{0};
};

struct QosMonitorStats
{
  std::uint64_t incompatible_qos{0};
  std::uint64_t incompatible_type{0};
  std::uint64_t deadline_missed{0};
  std::uint64_t liveliness_lost{0};
  std::uint64_t message_lost{0};

  bool hasBlockingAnomaly() const noexcept
  {
    return incompatible_qos > 0 || incompatible_type > 0;
  }
};

/// 可选的端点事件钩子（用于将中间件活性/超时事件直接接入节点安全逻辑）。
struct SubEventHooks
{
  /// 订阅端检测到所有已匹配发布者离线或活性归零（matched >0→0 或 liveliness alive==0）。
  std::function<void()> on_upstream_lost;
  /// 订阅端重新匹配到发布者（matched 0→>0）。
  std::function<void()> on_upstream_restored;
  /// 订阅端触发 DDS Deadline 违约（仅在配置了有限 Deadline 时触发）。
  std::function<void(const rclcpp::QOSDeadlineRequestedInfo &)> on_deadline_missed;
};

struct PubEventHooks
{
  /// 发布端触发 DDS Offered Deadline 违约。
  std::function<void(const rclcpp::QOSDeadlineOfferedInfo &)> on_deadline_missed;
  /// 发布端失去自身 Liveliness。
  std::function<void(const rclcpp::QOSLivelinessLostInfo &)> on_liveliness_lost;
};

/// 节点级中间件事件监控器：统一装配 incompatible_qos / incompatible_type /
/// deadline / liveliness / matched 回调并统计异常。
/// 线程安全；作为节点成员时请声明在依赖其状态的字段之后或析构前清除异常钩子。
class QosEventMonitor
{
public:
  using AnomalyCallback = std::function<void(const QosAnomalyEvent &)>;

  explicit QosEventMonitor(rclcpp::Logger logger = rclcpp::get_logger("qos_monitor"))
  : state_(std::make_shared<SharedState>(logger))
  {}

  ~QosEventMonitor() {stop();}

  QosEventMonitor(const QosEventMonitor &) = delete;
  QosEventMonitor & operator=(const QosEventMonitor &) = delete;

  /// 析构或停机前调用：屏蔽后续用户回调，避免节点析构阶段触发悬垂捕获。
  void stop() noexcept
  {
    if (!state_) {return;}
    state_->active.store(false, std::memory_order_release);
    std::lock_guard<std::mutex> lk(state_->mtx);
    state_->anomaly_cb = nullptr;
  }

  void setLogger(rclcpp::Logger logger)
  {
    std::lock_guard<std::mutex> lk(state_->mtx);
    state_->logger = logger;
  }

  /// 注册节点级异常回调（例如计入启动/运行异常诊断）。
  void onAnomaly(AnomalyCallback cb)
  {
    std::lock_guard<std::mutex> lk(state_->mtx);
    state_->anomaly_cb = std::move(cb);
  }

  /// 构造带统一中间件监控的 PublisherOptions（保留调用方已有选项，如 callback_group）。
  rclcpp::PublisherOptions pubOptions(
    const std::string & topic,
    rclcpp::PublisherOptions base = rclcpp::PublisherOptions{},
    PubEventHooks hooks = {}) const
  {
    auto st = state_;
    base.event_callbacks.incompatible_qos_callback =
      [st, topic](rclcpp::QOSOfferedIncompatibleQoSInfo & info) {
        st->incompatible_qos.fetch_add(1, std::memory_order_relaxed);
        const char * policy = qosPolicyName(info.last_policy_kind);
        st->record(QosAnomalyEvent{
          QosAnomalyKind::IncompatibleQos, true, topic, policy,
          info.total_count, info.total_count_change});
        RCLCPP_ERROR(
          st->loggerSnapshot(),
          "[QOS_INCOMPATIBLE] pub topic='%s' policy=%s total=%d delta=%d",
          topic.c_str(), policy, info.total_count, info.total_count_change);
      };

    base.event_callbacks.incompatible_type_callback =
      [st, topic](rclcpp::IncompatibleTypeInfo & info) {
        st->incompatible_type.fetch_add(1, std::memory_order_relaxed);
        st->record(QosAnomalyEvent{
          QosAnomalyKind::IncompatibleType, true, topic, "TYPE",
          info.total_count, info.total_count_change});
        RCLCPP_ERROR(
          st->loggerSnapshot(),
          "[TYPE_INCOMPATIBLE] pub topic='%s' total=%d delta=%d",
          topic.c_str(), info.total_count, info.total_count_change);
      };

    if (hooks.on_deadline_missed) {
      auto user_cb = std::move(hooks.on_deadline_missed);
      base.event_callbacks.deadline_callback =
        [st, topic, cb = std::move(user_cb)](rclcpp::QOSDeadlineOfferedInfo & info) {
          if (!st->active.load(std::memory_order_acquire)) {return;}
          st->deadline_missed.fetch_add(1, std::memory_order_relaxed);
          st->record(QosAnomalyEvent{
            QosAnomalyKind::DeadlineMissed, true, topic, "DEADLINE",
            info.total_count, info.total_count_change});
          RCLCPP_WARN(
            st->loggerSnapshot(),
            "[QOS_DEADLINE_MISSED] pub topic='%s' total=%d delta=%d",
            topic.c_str(), info.total_count, info.total_count_change);
          cb(info);
        };
    }

    if (hooks.on_liveliness_lost) {
      auto user_cb = std::move(hooks.on_liveliness_lost);
      base.event_callbacks.liveliness_callback =
        [st, topic, cb = std::move(user_cb)](rclcpp::QOSLivelinessLostInfo & info) {
          if (!st->active.load(std::memory_order_acquire)) {return;}
          st->liveliness_lost.fetch_add(1, std::memory_order_relaxed);
          st->record(QosAnomalyEvent{
            QosAnomalyKind::LivelinessLost, true, topic, "LIVELINESS",
            info.total_count, info.total_count_change});
          RCLCPP_WARN(
            st->loggerSnapshot(),
            "[QOS_LIVELINESS_LOST] pub topic='%s' total=%d delta=%d",
            topic.c_str(), info.total_count, info.total_count_change);
          cb(info);
        };
    }

    return base;
  }

  /// 构造带统一中间件监控的 SubscriptionOptions（保留调用方已有 callback_group 等选项）。
  rclcpp::SubscriptionOptions subOptions(
    const std::string & topic,
    rclcpp::SubscriptionOptions base = rclcpp::SubscriptionOptions{},
    SubEventHooks hooks = {}) const
  {
    auto st = state_;
    base.event_callbacks.incompatible_qos_callback =
      [st, topic](rclcpp::QOSRequestedIncompatibleQoSInfo & info) {
        st->incompatible_qos.fetch_add(1, std::memory_order_relaxed);
        const char * policy = qosPolicyName(info.last_policy_kind);
        st->record(QosAnomalyEvent{
          QosAnomalyKind::IncompatibleQos, false, topic, policy,
          info.total_count, info.total_count_change});
        RCLCPP_ERROR(
          st->loggerSnapshot(),
          "[QOS_INCOMPATIBLE] sub topic='%s' policy=%s total=%d delta=%d",
          topic.c_str(), policy, info.total_count, info.total_count_change);
      };

    base.event_callbacks.incompatible_type_callback =
      [st, topic](rclcpp::IncompatibleTypeInfo & info) {
        st->incompatible_type.fetch_add(1, std::memory_order_relaxed);
        st->record(QosAnomalyEvent{
          QosAnomalyKind::IncompatibleType, false, topic, "TYPE",
          info.total_count, info.total_count_change});
        RCLCPP_ERROR(
          st->loggerSnapshot(),
          "[TYPE_INCOMPATIBLE] sub topic='%s' total=%d delta=%d",
          topic.c_str(), info.total_count, info.total_count_change);
      };

    if (hooks.on_deadline_missed) {
      auto user_cb = std::move(hooks.on_deadline_missed);
      base.event_callbacks.deadline_callback =
        [st, topic, cb = std::move(user_cb)](rclcpp::QOSDeadlineRequestedInfo & info) {
          if (!st->active.load(std::memory_order_acquire)) {return;}
          st->deadline_missed.fetch_add(1, std::memory_order_relaxed);
          st->record(QosAnomalyEvent{
            QosAnomalyKind::DeadlineMissed, false, topic, "DEADLINE",
            info.total_count, info.total_count_change});
          RCLCPP_WARN(
            st->loggerSnapshot(),
            "[QOS_DEADLINE_MISSED] sub topic='%s' total=%d delta=%d",
            topic.c_str(), info.total_count, info.total_count_change);
          cb(info);
        };
    }

    if (hooks.on_upstream_lost || hooks.on_upstream_restored) {
      auto lost_cb = std::make_shared<std::function<void()>>(std::move(hooks.on_upstream_lost));
      auto restored_cb =
        std::make_shared<std::function<void()>>(std::move(hooks.on_upstream_restored));
      auto had_upstream = std::make_shared<std::atomic<bool>>(false);

      base.event_callbacks.liveliness_callback =
        [st, topic, lost_cb, restored_cb, had_upstream](rclcpp::QOSLivelinessChangedInfo & info) {
          if (!st->active.load(std::memory_order_acquire)) {return;}
          if (info.alive_count > 0) {
            const bool prev = had_upstream->exchange(true, std::memory_order_acq_rel);
            if (!prev && *restored_cb) {(*restored_cb)();}
          } else if (info.alive_count == 0 && info.alive_count_change < 0) {
            st->liveliness_lost.fetch_add(1, std::memory_order_relaxed);
            st->record(QosAnomalyEvent{
              QosAnomalyKind::LivelinessLost, false, topic, "LIVELINESS",
              info.not_alive_count, info.not_alive_count_change});
            RCLCPP_WARN(
              st->loggerSnapshot(),
              "[QOS_LIVELINESS_LOST] sub topic='%s' alive=%d not_alive=%d",
              topic.c_str(), info.alive_count, info.not_alive_count);
            if (had_upstream->exchange(false, std::memory_order_acq_rel) && *lost_cb) {
              (*lost_cb)();
            }
          }
        };

      base.event_callbacks.matched_callback =
        [st, topic, lost_cb, restored_cb, had_upstream](rclcpp::MatchedInfo & info) {
          if (!st->active.load(std::memory_order_acquire)) {return;}
          if (info.current_count > 0) {
            const bool prev = had_upstream->exchange(true, std::memory_order_acq_rel);
            if (!prev && *restored_cb) {(*restored_cb)();}
          } else if (info.current_count == 0 && info.current_count_change < 0) {
            st->liveliness_lost.fetch_add(1, std::memory_order_relaxed);
            st->record(QosAnomalyEvent{
              QosAnomalyKind::LivelinessLost, false, topic, "MATCHED",
              static_cast<std::int32_t>(info.total_count), info.current_count_change});
            RCLCPP_WARN(
              st->loggerSnapshot(),
              "[QOS_UPSTREAM_DISCONNECTED] sub topic='%s' current_matched=%zu",
              topic.c_str(), info.current_count);
            if (had_upstream->exchange(false, std::memory_order_acq_rel) && *lost_cb) {
              (*lost_cb)();
            }
          }
        };
    }

    return base;
  }

  std::uint64_t incompatibleQosCount() const noexcept
  {
    return state_->incompatible_qos.load(std::memory_order_relaxed);
  }

  std::uint64_t incompatibleTypeCount() const noexcept
  {
    return state_->incompatible_type.load(std::memory_order_relaxed);
  }

  std::uint64_t deadlineMissedCount() const noexcept
  {
    return state_->deadline_missed.load(std::memory_order_relaxed);
  }

  std::uint64_t livelinessLostCount() const noexcept
  {
    return state_->liveliness_lost.load(std::memory_order_relaxed);
  }

  QosMonitorStats stats() const noexcept
  {
    QosMonitorStats s;
    s.incompatible_qos = state_->incompatible_qos.load(std::memory_order_relaxed);
    s.incompatible_type = state_->incompatible_type.load(std::memory_order_relaxed);
    s.deadline_missed = state_->deadline_missed.load(std::memory_order_relaxed);
    s.liveliness_lost = state_->liveliness_lost.load(std::memory_order_relaxed);
    s.message_lost = state_->message_lost.load(std::memory_order_relaxed);
    return s;
  }

  bool hasBlockingAnomaly() const noexcept
  {
    return stats().hasBlockingAnomaly();
  }

  std::vector<QosAnomalyEvent> recentAnomalies() const
  {
    std::lock_guard<std::mutex> lk(state_->mtx);
    return state_->recent;
  }

private:
  struct SharedState
  {
    explicit SharedState(rclcpp::Logger l) : logger(l) {}

    rclcpp::Logger loggerSnapshot() const
    {
      std::lock_guard<std::mutex> lk(mtx);
      return logger;
    }

    void record(QosAnomalyEvent ev)
    {
      AnomalyCallback cb;
      {
        std::lock_guard<std::mutex> lk(mtx);
        if (recent.size() < 64) {
          recent.push_back(ev);
        }
        if (active.load(std::memory_order_acquire)) {
          cb = anomaly_cb;
        }
      }
      if (cb) {
        cb(ev);
      }
    }

    mutable std::mutex mtx;
    rclcpp::Logger logger;
    AnomalyCallback anomaly_cb;
    std::vector<QosAnomalyEvent> recent;
    std::atomic<bool> active{true};
    std::atomic<std::uint64_t> incompatible_qos{0};
    std::atomic<std::uint64_t> incompatible_type{0};
    std::atomic<std::uint64_t> deadline_missed{0};
    std::atomic<std::uint64_t> liveliness_lost{0};
    std::atomic<std::uint64_t> message_lost{0};
  };

  std::shared_ptr<SharedState> state_;
};

}  // namespace agc_control
