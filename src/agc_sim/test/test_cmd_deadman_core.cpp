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

}  // namespace
