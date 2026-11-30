// test_qos_profiles.cpp —— 验证全仓 QoS Profile 规格、纯核 RxO 兼容性判据与中间件异常/活性回调。

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <memory>
#include <string>
#include <thread>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/string.hpp>

#include "agc_control/qos_profiles.hpp"

using namespace std::chrono_literals;

namespace
{

class RclcppEnv : public ::testing::Environment
{
public:
  void SetUp() override
  {
    if (!rclcpp::ok()) {
      int argc = 0;
      rclcpp::init(argc, nullptr);
    }
  }

  void TearDown() override
  {
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
  }
};

template<typename Pred>
bool spinUntil(
  rclcpp::executors::SingleThreadedExecutor & exec,
  Pred && pred,
  std::chrono::milliseconds timeout = 3000ms)
{
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (std::chrono::steady_clock::now() < deadline) {
    exec.spin_some(10ms);
    if (pred()) {
      return true;
    }
    std::this_thread::sleep_for(5ms);
  }
  return pred();
}

}  // namespace

TEST(QosProfilesPureCore, RxOCompatibilityMatrix)
{
  using agc_control::checkQosCompatibility;
  using agc_control::controlCmdSpec;
  using agc_control::eventReliableSpec;
  using agc_control::px4InSpec;
  using agc_control::px4OutSpec;
  using agc_control::sensorStreamSpec;
  using agc_control::stateLatchedSpec;

  // 同档匹配全部兼容
  EXPECT_TRUE(checkQosCompatibility(sensorStreamSpec(), sensorStreamSpec()).compatible);
  EXPECT_TRUE(checkQosCompatibility(controlCmdSpec(), controlCmdSpec()).compatible);
  EXPECT_TRUE(checkQosCompatibility(stateLatchedSpec(), stateLatchedSpec()).compatible);
  EXPECT_TRUE(checkQosCompatibility(eventReliableSpec(), eventReliableSpec()).compatible);

  // PX4 /fmu/out/*（BEST_EFFORT + TRANSIENT_LOCAL）：px4Out 与 sensorStream 均可订阅，默认 RELIABLE 不可订阅
  EXPECT_TRUE(checkQosCompatibility(px4OutSpec(), px4OutSpec()).compatible);
  EXPECT_TRUE(checkQosCompatibility(px4OutSpec(), sensorStreamSpec()).compatible);
  const auto px4_bad = checkQosCompatibility(px4OutSpec(), controlCmdSpec());
  EXPECT_FALSE(px4_bad.compatible);
  EXPECT_EQ(px4_bad.summary(), "RELIABILITY");

  // VOLATILE 发布者无法满足 TRANSIENT_LOCAL 订阅者
  const auto dur_bad = checkQosCompatibility(controlCmdSpec(), stateLatchedSpec());
  EXPECT_FALSE(dur_bad.compatible);
  EXPECT_EQ(dur_bad.summary(), "DURABILITY");

  // TRANSIENT_LOCAL 发布者向后兼容 VOLATILE 订阅者
  EXPECT_TRUE(checkQosCompatibility(stateLatchedSpec(), controlCmdSpec()).compatible);

  // Deadline：发布端周期必须 <= 订阅端周期；无限发布端不满足有限订阅端
  EXPECT_TRUE(checkQosCompatibility(controlCmdSpec(100), controlCmdSpec(200)).compatible);
  EXPECT_TRUE(checkQosCompatibility(controlCmdSpec(100), controlCmdSpec(0)).compatible);
  const auto dl_bad = checkQosCompatibility(controlCmdSpec(0), controlCmdSpec(100));
  EXPECT_FALSE(dl_bad.compatible);
  EXPECT_EQ(dl_bad.summary(), "DEADLINE");
  EXPECT_FALSE(checkQosCompatibility(controlCmdSpec(300), controlCmdSpec(100)).compatible);

  // PX4 /fmu/in/*：RELIABLE+VOLATILE 兼容 PX4 的 BEST_EFFORT+VOLATILE reader
  EXPECT_TRUE(checkQosCompatibility(px4InSpec(), sensorStreamSpec()).compatible);
}

TEST(QosProfilesSpec, ProfilePropertiesMatchContract)
{
  const auto sensor = agc_control::sensorStreamQoS();
  EXPECT_EQ(sensor.reliability(), rclcpp::ReliabilityPolicy::BestEffort);
  EXPECT_EQ(sensor.durability(), rclcpp::DurabilityPolicy::Volatile);
  EXPECT_EQ(sensor.depth(), 1u);

  const auto cmd = agc_control::controlCmdQoS();
  EXPECT_EQ(cmd.reliability(), rclcpp::ReliabilityPolicy::Reliable);
  EXPECT_EQ(cmd.durability(), rclcpp::DurabilityPolicy::Volatile);
  EXPECT_EQ(cmd.depth(), 1u);

  const auto cmd_dl = agc_control::controlCmdQoS(250ms);
  EXPECT_EQ(cmd_dl.deadline(), rclcpp::Duration(250ms));

  const auto latched = agc_control::stateLatchedQoS();
  EXPECT_EQ(latched.reliability(), rclcpp::ReliabilityPolicy::Reliable);
  EXPECT_EQ(latched.durability(), rclcpp::DurabilityPolicy::TransientLocal);
  EXPECT_EQ(latched.depth(), 1u);

  const auto ev = agc_control::eventReliableQoS();
  EXPECT_EQ(ev.reliability(), rclcpp::ReliabilityPolicy::Reliable);
  EXPECT_EQ(ev.durability(), rclcpp::DurabilityPolicy::Volatile);
  EXPECT_EQ(ev.depth(), 10u);

  const auto px4_out = agc_control::px4OutQoS();
  EXPECT_EQ(px4_out.reliability(), rclcpp::ReliabilityPolicy::BestEffort);
  EXPECT_EQ(px4_out.durability(), rclcpp::DurabilityPolicy::TransientLocal);
  EXPECT_EQ(px4_out.depth(), 1u);
}

TEST(QosEventMonitorLive, DetectsIncompatibleQosAndReportsPolicy)
{
  auto node = std::make_shared<rclcpp::Node>("test_qos_incompat_node");
  agc_control::QosEventMonitor monitor(node->get_logger());

  std::atomic<int> anomaly_events{0};
  std::string observed_policy;
  monitor.onAnomaly([&](const agc_control::QosAnomalyEvent & ev) {
    if (ev.kind == agc_control::QosAnomalyKind::IncompatibleQos) {
      observed_policy = ev.policy_name;
      anomaly_events.fetch_add(1);
    }
  });

  const std::string topic = "/test_qos_incompat_reliability";
  auto pub = node->create_publisher<std_msgs::msg::String>(
    topic, agc_control::sensorStreamQoS(), monitor.pubOptions(topic));
  auto sub = node->create_subscription<std_msgs::msg::String>(
    topic, agc_control::controlCmdQoS(),
    [](std_msgs::msg::String::ConstSharedPtr) {},
    monitor.subOptions(topic));

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node);

  ASSERT_TRUE(spinUntil(exec, [&]() {
    return monitor.incompatibleQosCount() > 0 && anomaly_events.load() > 0;
  }));
  EXPECT_TRUE(monitor.hasBlockingAnomaly());
  EXPECT_EQ(observed_policy, "RELIABILITY");
}

TEST(QosEventMonitorLive, DetectsDeadlineMissAndUpstreamDisconnect)
{
  auto node = std::make_shared<rclcpp::Node>("test_qos_liveness_node");
  agc_control::QosEventMonitor monitor(node->get_logger());

  std::atomic<int> deadline_hits{0};
  std::atomic<int> upstream_restored{0};
  std::atomic<int> upstream_lost{0};

  const std::string topic = "/test_qos_deadline_liveness";
  auto pub = node->create_publisher<std_msgs::msg::Int32>(
    topic, agc_control::controlCmdQoS(80ms), monitor.pubOptions(topic));

  agc_control::SubEventHooks hooks;
  hooks.on_deadline_missed = [&](const rclcpp::QOSDeadlineRequestedInfo &) {
    deadline_hits.fetch_add(1);
  };
  hooks.on_upstream_restored = [&]() {
    upstream_restored.fetch_add(1);
  };
  hooks.on_upstream_lost = [&]() {
    upstream_lost.fetch_add(1);
  };

  auto sub = node->create_subscription<std_msgs::msg::Int32>(
    topic, agc_control::controlCmdQoS(100ms),
    [](std_msgs::msg::Int32::ConstSharedPtr) {},
    monitor.subOptions(topic, rclcpp::SubscriptionOptions{}, std::move(hooks)));

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node);

  // 先建立匹配并发布一帧，随后静默触发 Deadline 违约
  ASSERT_TRUE(spinUntil(exec, [&]() {return upstream_restored.load() > 0;}));
  std_msgs::msg::Int32 msg;
  msg.data = 42;
  pub->publish(msg);

  ASSERT_TRUE(spinUntil(exec, [&]() {
    return deadline_hits.load() > 0 && monitor.deadlineMissedCount() > 0;
  }));

  // 销毁上游发布者，立即触发上游离线回调
  pub.reset();
  ASSERT_TRUE(spinUntil(exec, [&]() {
    return upstream_lost.load() > 0 && monitor.livelinessLostCount() > 0;
  }));

  monitor.stop();
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  ::testing::AddGlobalTestEnvironment(new RclcppEnv());
  return RUN_ALL_TESTS();
}
