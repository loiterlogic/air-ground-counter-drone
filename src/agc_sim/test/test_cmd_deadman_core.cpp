// test_cmd_deadman_core.cpp —— 验证 GZ 侧死人开关纯核的仿真时钟域语义、暂停冻结与回退复位。

#include <gtest/gtest.h>

#include <chrono>

#include "agc_sim/cmd_deadman_core.hpp"

namespace
{

struct SimpleTwist
{
  double v{0.0};
  double w{0.0};
};

using ms = std::chrono::milliseconds;

TEST(CmdDeadmanCoreTest, ForwardsFreshIntentAndZerosOnSimTimeout)
{
  agc_sim::CmdDeadmanCore<SimpleTwist> core(ms(300));

  // 未收到意图前发布零速。
  auto r0 = core.step(ms(1000), false);
  EXPECT_TRUE(r0.should_publish);
  EXPECT_FALSE(r0.forwarded);
  EXPECT_DOUBLE_EQ(r0.cmd.v, 0.0);

  // 收到意图后在 PreUpdate 中按仿真时间盖章并转发。
  core.onIntent(SimpleTwist{1.2, -0.4});
  auto r1 = core.step(ms(1050), false);
  EXPECT_TRUE(r1.should_publish);
  EXPECT_TRUE(r1.forwarded);
  EXPECT_DOUBLE_EQ(r1.cmd.v, 1.2);
  EXPECT_DOUBLE_EQ(r1.cmd.w, -0.4);

  // 距上次接收 299 ms（仿真时）仍有效；到达 300 ms 归零。
  auto r2 = core.step(ms(1349), false);
  EXPECT_TRUE(r2.forwarded);
  EXPECT_DOUBLE_EQ(r2.cmd.v, 1.2);

  auto r3 = core.step(ms(1350), false);
  EXPECT_TRUE(r3.should_publish);
  EXPECT_FALSE(r3.forwarded);
  EXPECT_TRUE(r3.expired);
  EXPECT_EQ(r3.intent_age, ms(300));
  EXPECT_DOUBLE_EQ(r3.cmd.v, 0.0);
  EXPECT_DOUBLE_EQ(r3.cmd.w, 0.0);
}

TEST(CmdDeadmanCoreTest, PauseFreezesWatchdogWithoutSpuriousZero)
{
  agc_sim::CmdDeadmanCore<SimpleTwist> core(ms(300));
  core.onIntent(SimpleTwist{0.9, 0.2});
  auto r1 = core.step(ms(5000), false);
  EXPECT_TRUE(r1.forwarded);

  // 仿真暂停期间不发命令、不推进看门狗（无论宿主机墙钟暂停多久）。
  auto rp = core.step(ms(5000), true);
  EXPECT_FALSE(rp.should_publish);

  // 恢复后仿真时间仅推进 50 ms，应继续转发。
  auto r2 = core.step(ms(5050), false);
  EXPECT_TRUE(r2.should_publish);
  EXPECT_TRUE(r2.forwarded);
  EXPECT_DOUBLE_EQ(r2.cmd.v, 0.9);
}

TEST(CmdDeadmanCoreTest, BackwardSimTimeResetDropsStaleIntent)
{
  agc_sim::CmdDeadmanCore<SimpleTwist> core(ms(300));
  core.onIntent(SimpleTwist{1.0, 0.5});
  auto r1 = core.step(ms(10000), false);
  EXPECT_TRUE(r1.forwarded);

  // 仿真重置导致 simTime 从 10.0 s 回退到 0.1 s：旧指令必须归零而非继续执行。
  auto r2 = core.step(ms(100), false);
  EXPECT_TRUE(r2.should_publish);
  EXPECT_TRUE(r2.sim_time_reset);
  EXPECT_FALSE(r2.forwarded);
  EXPECT_DOUBLE_EQ(r2.cmd.v, 0.0);

  // 复位后收到新指令，立即在新的仿真时钟域恢复转发。
  core.onIntent(SimpleTwist{0.6, 0.0});
  auto r3 = core.step(ms(120), false);
  EXPECT_TRUE(r3.forwarded);
  EXPECT_DOUBLE_EQ(r3.cmd.v, 0.6);
}

TEST(CmdDeadmanCoreTest, ActuatorDelayFifoRunsInSimTimeAndClearsOnReset)
{
  agc_sim::CmdDeadmanCore<SimpleTwist> core(ms(300), ms(100));

  // t=1000 ms 收到 1.5 m/s：未满 100 ms 延迟前输出 0。
  core.onIntent(SimpleTwist{1.5, 0.0});
  auto r0 = core.step(ms(1000), false);
  EXPECT_TRUE(r0.should_publish);
  EXPECT_FALSE(r0.forwarded);
  EXPECT_DOUBLE_EQ(r0.cmd.v, 0.0);

  auto r1 = core.step(ms(1099), false);
  EXPECT_FALSE(r1.forwarded);
  EXPECT_DOUBLE_EQ(r1.cmd.v, 0.0);

  // t=1100 ms 到点放行 1.5 m/s。
  auto r2 = core.step(ms(1100), false);
  EXPECT_TRUE(r2.forwarded);
  EXPECT_DOUBLE_EQ(r2.cmd.v, 1.5);

  // t=1150 ms 安全层急停发 0.0：在 [1150, 1250) 期间车体仍继续执行旧命令 1.5 m/s。
  core.onIntent(SimpleTwist{0.0, 0.0});
  auto r3 = core.step(ms(1150), false);
  EXPECT_TRUE(r3.forwarded);
  EXPECT_DOUBLE_EQ(r3.cmd.v, 1.5);

  auto r4 = core.step(ms(1249), false);
  EXPECT_TRUE(r4.forwarded);
  EXPECT_DOUBLE_EQ(r4.cmd.v, 1.5);

  // t=1250 ms 延迟到期，零速送达。
  auto r5 = core.step(ms(1250), false);
  EXPECT_TRUE(r5.forwarded);
  EXPECT_DOUBLE_EQ(r5.cmd.v, 0.0);

  // 世界复位（simTime 回退）：延迟队列必须清空，不得残留旧指令。
  core.onIntent(SimpleTwist{1.2, 0.3});
  (void)core.step(ms(1300), false);
  auto rr = core.step(ms(100), false);
  EXPECT_TRUE(rr.sim_time_reset);
  EXPECT_FALSE(rr.forwarded);
  EXPECT_DOUBLE_EQ(rr.cmd.v, 0.0);

  // 即使时间推进 200 ms，旧指令也不得重放。
  auto rr2 = core.step(ms(300), false);
  EXPECT_FALSE(rr2.forwarded);
  EXPECT_DOUBLE_EQ(rr2.cmd.v, 0.0);
}

TEST(CmdDeadmanCoreTest, WatchdogTimeoutOverridesPendingDelayedCommand)
{
  agc_sim::CmdDeadmanCore<SimpleTwist> core(ms(300), ms(100));
  core.onIntent(SimpleTwist{1.0, 0.0});
  (void)core.step(ms(1000), false);
  auto r1 = core.step(ms(1100), false);
  EXPECT_TRUE(r1.forwarded);
  EXPECT_DOUBLE_EQ(r1.cmd.v, 1.0);

  // 超过看门狗 300 ms 无新意图，必须归零并标记 expired。
  auto r2 = core.step(ms(1300), false);
  EXPECT_TRUE(r2.expired);
  EXPECT_FALSE(r2.forwarded);
  EXPECT_DOUBLE_EQ(r2.cmd.v, 0.0);
}

}  // namespace
