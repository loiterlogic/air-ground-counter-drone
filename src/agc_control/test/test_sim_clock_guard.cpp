// test_sim_clock_guard.cpp —— 验证仿真时钟跳变守卫（定时器防挂起、TF 清空、回调隔离与取消态保持）。

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <memory>

#include <rcl/time.h>
#include <rclcpp/executors/single_threaded_executor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>

#include "agc_control/sim_clock_guard.hpp"

namespace
{

struct FakeTfBuffer
{
  int clear_count{0};
  void clear() {++clear_count;}
};

void setSimTimeNs(rclcpp::Clock & clock, std::int64_t ns)
{
  rcl_clock_t * handle = clock.get_clock_handle();
  ASSERT_EQ(rcl_enable_ros_time_override(handle), RCL_RET_OK);
  ASSERT_EQ(rcl_set_ros_time_override(handle, ns), RCL_RET_OK);
}

class SimClockGuardTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    int argc = 0;
    rclcpp::init(argc, nullptr);
  }

  static void TearDownTestSuite()
  {
    if (rclcpp::ok()) {rclcpp::shutdown();}
  }
};

TEST_F(SimClockGuardTest, BackwardJumpResetsRunningTimerAndClearsTfWithoutRevivingCanceledTimer)
{
  auto node = std::make_shared<rclcpp::Node>("test_sim_clock_guard_node");
  auto clock = node->get_clock();
  auto tf_buf = std::make_shared<FakeTfBuffer>();

  int active_ticks = 0;
  int canceled_ticks = 0;
  auto active_timer = node->create_timer(
    std::chrono::milliseconds(100), [&]() {++active_ticks;});
  auto canceled_timer = node->create_timer(
    std::chrono::milliseconds(100), [&]() {++canceled_ticks;});
  canceled_timer->cancel();

  agc_control::SimClockGuard guard(clock, node->get_logger());
  guard.trackTimer(active_timer);
  guard.trackTimer(canceled_timer);
  guard.trackTfBuffer(tf_buf);

  int callback_backward_count = 0;
  int callback_activation_count = 0;
  guard.onJump([&](const agc_control::ClockJumpEvent & ev) {
    if (ev.ros_time_activated) {++callback_activation_count;}
    if (ev.backward) {++callback_backward_count;}
  });

  // 1. 激活 ROS 仿真时钟并推进到 10.0 s → 定时器正常触发。
  setSimTimeNs(*clock, 10'000'000'000LL);
  EXPECT_EQ(callback_activation_count, 1);
  EXPECT_EQ(tf_buf->clear_count, 1);

  setSimTimeNs(*clock, 10'150'000'000LL);
  ASSERT_TRUE(active_timer->is_ready());
  active_timer->execute_callback(active_timer->call());
  EXPECT_EQ(active_ticks, 1);
  EXPECT_TRUE(canceled_timer->is_canceled());

  // 2. 模拟世界复位导致时钟回退（10.15 s → 1.00 s）：
  //    若未 reset，active_timer 下次触发会锁死在 10.25 s；经 guard 自动 reset 后应在 1.10 s 恢复触发。
  setSimTimeNs(*clock, 1'000'000'000LL);
  EXPECT_EQ(callback_backward_count, 1);
  EXPECT_EQ(guard.backwardJumpCount(), 1u);
  EXPECT_EQ(tf_buf->clear_count, 2);
  EXPECT_TRUE(canceled_timer->is_canceled());
  EXPECT_FALSE(active_timer->is_ready());

  setSimTimeNs(*clock, 1'120'000'000LL);
  ASSERT_TRUE(active_timer->is_ready());
  active_timer->execute_callback(active_timer->call());
  EXPECT_EQ(active_ticks, 2);
  EXPECT_EQ(canceled_ticks, 0);
  EXPECT_TRUE(canceled_timer->is_canceled());
}

TEST_F(SimClockGuardTest, FreshAgeHelperRejectsNegativeAndNonFiniteAges)
{
  EXPECT_TRUE(agc_control::isFreshAge(0.0, 0.5));
  EXPECT_TRUE(agc_control::isFreshAge(0.25, 0.5));
  EXPECT_TRUE(agc_control::isFreshAge(0.5, 0.5));
  EXPECT_FALSE(agc_control::isFreshAge(-0.001, 0.5));
  EXPECT_FALSE(agc_control::isFreshAge(0.501, 0.5));
  EXPECT_FALSE(agc_control::isFreshAge(std::numeric_limits<double>::quiet_NaN(), 0.5));
  EXPECT_FALSE(agc_control::isFreshAge(std::numeric_limits<double>::infinity(), 0.5));
}

TEST_F(SimClockGuardTest, RepeatedBackwardJumpsViaClockTopicNeverHangExecutorTimer)
{
  rclcpp::NodeOptions opts;
  opts.append_parameter_override("use_sim_time", true);
  auto sub_node = std::make_shared<rclcpp::Node>("test_sim_clock_sub_node", opts);
  auto pub_node = std::make_shared<rclcpp::Node>("test_sim_clock_pub_node");
  auto clock_pub = pub_node->create_publisher<rosgraph_msgs::msg::Clock>("/clock", 10);

  int ticks = 0;
  auto timer = sub_node->create_timer(std::chrono::milliseconds(50), [&]() {++ticks;});
  agc_control::SimClockGuard guard(sub_node->get_clock(), sub_node->get_logger());
  guard.trackTimer(timer);

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(pub_node);
  exec.add_node(sub_node);

  auto publish_and_spin = [&](int64_t ms) {
      rosgraph_msgs::msg::Clock msg;
      msg.clock.sec = static_cast<int32_t>(ms / 1000);
      msg.clock.nanosec = static_cast<uint32_t>((ms % 1000) * 1'000'000);
      clock_pub->publish(msg);
      for (int i = 0; i < 6; ++i) {
        exec.spin_some();
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
      }
    };

  // 连续 5 轮「推进到 10 s → 回退到 1 s → 再推进」：每轮都必须正常触发，0 定时器挂起。
  for (int round = 0; round < 5; ++round) {
    publish_and_spin(10'000);
    const int before = ticks;
    publish_and_spin(10'060);
    publish_and_spin(10'120);
    EXPECT_GT(ticks, before) << "round " << round << " forward tick stalled";

    publish_and_spin(1'000);
    const int after_reset = ticks;
    publish_and_spin(1'060);
    publish_and_spin(1'120);
    EXPECT_GT(ticks, after_reset) << "round " << round << " post-reset tick hung";
  }
  EXPECT_GE(guard.backwardJumpCount(), 5u);
}

}  // namespace
