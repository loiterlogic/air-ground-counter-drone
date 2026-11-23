// test_safety_shield_vertical_gate.cpp —— ADR-0010「垂直门控」行为验证。
// 圆盘集一律经生产函数 `SafetyShield::deriveRings` 取得，测试只断言"生效 / 移除 / 归因"。

#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>

#include "agc_air/safety_shield.hpp"

using agc_air::RingSet;
using agc_air::SafetyShield;

namespace
{
// 塔：位于原点，安全半径 5 m，顶高 10 m。
constexpr double kTowerRadius = 5.0;
constexpr double kTowerTop = 10.0;
// 与地图同源的垂直净空 c_clear（yard / open_field / minimal 均为 0.5 m）。
constexpr double kClearance = 0.5;

}  // namespace

class VerticalGateTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
      owned_ = true;
    }
    node_ = std::make_shared<rclcpp::Node>("test_safety_shield_vertical_gate");
  }
  void TearDown() override
  {
    node_.reset();
    if (owned_ && rclcpp::ok()) {rclcpp::shutdown();}
  }

  /// 声明一整套参数（`z_tops` 为空 = 整体缺省，模拟 standalone / 旧配置）。
  void declare(const std::vector<double> & z_tops, bool with_target_params = true)
  {
    node_->declare_parameter("safety.obstacle_names", std::vector<std::string>{"tower"});
    node_->declare_parameter("safety.obstacle_x", std::vector<double>{0.0});
    node_->declare_parameter("safety.obstacle_y", std::vector<double>{0.0});
    node_->declare_parameter("safety.obstacle_safety_radius", std::vector<double>{kTowerRadius});
    node_->declare_parameter("safety.obstacle_z_top", z_tops);
    if (with_target_params) {
      node_->declare_parameter("safety.vertical_clearance_m", kClearance);
    }
  }

  /// 显式声明并写 `safety.enabled`（执行开关）。`set_parameter` 要求参数已声明，
  /// 而 `NodeParamReader` 对缺省键只返回值不声明——所以这里必须先 declare。
  void set_enforce(bool v)
  {
    if (!node_->has_parameter("safety.enabled")) {
      node_->declare_parameter("safety.enabled", true);
    }
    node_->set_parameter(rclcpp::Parameter("safety.enabled", v));
  }

  SafetyShield shield() const
  {
    SafetyShield s;
    s.configure_parameters(node_->get_node_parameters_interface(), "safety");
    return s;
  }

  static agc_control::Vector3 vec(double x, double y, double z)
  {
    agc_control::Vector3 v;
    v << x, y, z;
    return v;
  }

  rclcpp::Node::SharedPtr node_;
  bool owned_{false};
};

// ① 高于「顶面 + 净空」→ 该障碍圆盘被移除
TEST_F(VerticalGateTest, AboveTopGatesObstacleOff)
{
  declare({kTowerTop});
  const SafetyShield s = shield();
  const RingSet rs = s.deriveRings(vec(0.0, 0.0, kTowerTop + kClearance + 1.0),
      agc_control::Vector3::Zero(), vec(0.0, 0.0, 0.0), false);
  EXPECT_EQ(rs.rings.size(), 0u);
  EXPECT_EQ(rs.gated_off, 1);
  EXPECT_EQ(rs.obstacles, 0);
}

// ② 低于「顶面 + 净空」→ 圆盘仍生效（无限高语义只在顶高未知时保留）
TEST_F(VerticalGateTest, BelowTopKeepsObstacle)
{
  declare({kTowerTop});
  const SafetyShield s = shield();
  const RingSet rs = s.deriveRings(vec(0.0, 0.0, kTowerTop + kClearance - 0.01),
      agc_control::Vector3::Zero(), vec(0.0, 0.0, 0.0), false);
  ASSERT_EQ(rs.rings.size(), 1u);
  EXPECT_EQ(rs.gated_off, 0);
  EXPECT_EQ(rs.rings[0].r, kTowerRadius + s.obstacleMargin() + s.dynamicMargin());
}

// ②边界：恰好等于「顶面 + 净空」→ 判据 `z_gate >= z_top + c` 成立 ⇒ **移除**
// （语义上正当：净空恰好达到 c_clear 即算"已在障碍之上"）
TEST_F(VerticalGateTest, ExactlyAtTopPlusClearanceGatesOff)
{
  declare({kTowerTop});
  const SafetyShield s = shield();
  const RingSet rs = s.deriveRings(vec(0.0, 0.0, kTowerTop + kClearance),
      agc_control::Vector3::Zero(), vec(0.0, 0.0, 0.0), false);
  EXPECT_EQ(rs.rings.size(), 0u);
  EXPECT_EQ(rs.gated_off, 1);
}

// ③ 下降穿越：恰在顶面之上、但正在以 |v_z| 下降 → 前视后低于门限 → 圆盘**已复活**
TEST_F(VerticalGateTest, DescendingRevivesRingBeforeReachingTop)
{
  declare({kTowerTop});
  const SafetyShield s = shield();
  // 高度：顶面 + 净空 + 0.02 m（静止时会被移除）
  const double z = kTowerTop + kClearance + 0.02;
  ASSERT_EQ(s.deriveRings(vec(0.0, 0.0, z), agc_control::Vector3::Zero(),
      vec(0.0, 0.0, 0.0), false).rings.size(), 0u);
  // 下降 2.0 m/s：0.2 s 后掉 0.4 m → 判定高度 = z − 0.4 < 顶面 + 净空 → 复活
  const RingSet falling = s.deriveRings(vec(0.0, 0.0, z), vec(0.0, 0.0, -2.0),
      vec(0.0, 0.0, 0.0), false);
  ASSERT_EQ(falling.rings.size(), 1u);
  EXPECT_EQ(falling.gated_off, 0);
  EXPECT_NEAR(falling.gate_height_m, z - 2.0 * s.reactionTime(), 1e-12);
  // 上升不改变判定高度（v_z 只取正分量）：同一高度上升时仍被移除。
  const RingSet rising = s.deriveRings(vec(0.0, 0.0, z), vec(0.0, 0.0, 2.0),
      vec(0.0, 0.0, 0.0), false);
  EXPECT_EQ(rising.rings.size(), 0u);
}

// ③补充：下降速度足够大时，**在顶面之上很远**就已复活（前视余量 = reaction_time × |v_z|）
TEST_F(VerticalGateTest, DescendingLookaheadCoversReactionTime)
{
  declare({kTowerTop});
  const SafetyShield s = shield();
  const double z = kTowerTop + kClearance + 0.3;   // 静止时仍被移除
  ASSERT_EQ(s.deriveRings(vec(0.0, 0.0, z), agc_control::Vector3::Zero(),
      vec(0.0, 0.0, 0.0), false).rings.size(), 0u);
  // −2.0 m/s × 0.2 s = −0.4 m > 0.3 m → 判定高度已低于门限
  EXPECT_EQ(s.deriveRings(vec(0.0, 0.0, z), vec(0.0, 0.0, -2.0),
      vec(0.0, 0.0, 0.0), false).rings.size(), 1u);
}

// ④ 顶高数组逐项坏值 → 拒绝启动（0 / NaN / +Inf 一律拒绝：逐项无"未知"语义）
TEST_F(VerticalGateTest, RejectsInvalidZTopValues)
{
  for (double bad : {0.0, -1.0, std::numeric_limits<double>::quiet_NaN(),
      std::numeric_limits<double>::infinity()})
  {
    static int bad_idx = 0;
    rclcpp::Node::SharedPtr n = std::make_shared<rclcpp::Node>(
      "test_gate_bad_" + std::to_string(bad_idx++));
    n->declare_parameter("safety.obstacle_names", std::vector<std::string>{"tower"});
    n->declare_parameter("safety.obstacle_x", std::vector<double>{0.0});
    n->declare_parameter("safety.obstacle_y", std::vector<double>{0.0});
    n->declare_parameter("safety.obstacle_safety_radius", std::vector<double>{kTowerRadius});
    n->declare_parameter("safety.obstacle_z_top", std::vector<double>{bad});
    SafetyShield s;
    EXPECT_THROW(s.configure_parameters(n->get_node_parameters_interface(), "safety"),
      std::runtime_error) << "z_top=" << bad << " 应被拒绝";
  }
}

// ④ 顶高数组长度与其余四个不一致 → 拒绝启动（五数组等长）
TEST_F(VerticalGateTest, RejectsMismatchedZTopLength)
{
  node_->declare_parameter("safety.obstacle_names", std::vector<std::string>{"a", "b"});
  node_->declare_parameter("safety.obstacle_x", std::vector<double>{0.0, 6.0});
  node_->declare_parameter("safety.obstacle_y", std::vector<double>{0.0, 6.0});
  node_->declare_parameter("safety.obstacle_safety_radius", std::vector<double>{2.0, 2.0});
  node_->declare_parameter("safety.obstacle_z_top", std::vector<double>{5.0});   // 1 ≠ 2
  SafetyShield s;
  EXPECT_THROW(s.configure_parameters(node_->get_node_parameters_interface(), "safety"),
    std::runtime_error);
}

// ④补充：**整体缺省**顶高数组 → 合法（门控不生效，退化为无限高圆柱 = 旧行为）
TEST_F(VerticalGateTest, AbsentZTopArrayMeansNoGating)
{
  declare({});
  const SafetyShield s = shield();
  const RingSet rs = s.deriveRings(vec(0.0, 0.0, 999.0), agc_control::Vector3::Zero(),
      vec(0.0, 0.0, 0.0), false);
  ASSERT_EQ(rs.rings.size(), 1u);
  EXPECT_EQ(rs.gated_off, 0);
}

// ⑤ 目标间距圆盘**不参与**门控：再高也生效，且不计入障碍盘数
TEST_F(VerticalGateTest, TargetRingIsNeverGated)
{
  declare({kTowerTop});
  const SafetyShield s = shield();
  const RingSet rs = s.deriveRings(vec(0.0, 0.0, 999.0), agc_control::Vector3::Zero(),
      vec(30.0, 30.0, 0.0), true);
  ASSERT_EQ(rs.rings.size(), 1u);
  EXPECT_TRUE(rs.rings[0].is_target);
  EXPECT_EQ(rs.target, 1);
  EXPECT_EQ(rs.obstacles, 0);
  EXPECT_EQ(rs.gated_off, 1);
  EXPECT_NEAR(rs.rings[0].r, s.targetMinDist() + s.targetMargin() + s.dynamicMargin(), 1e-12);
}

// ⑥ 归因：门控后"期望端点在障碍盘内"→ adjusted_obstacle；"在目标盘内"→ adjusted_target。
// 这里用 apply 端到端断言 reason 字段（不复制投影逻辑）。
TEST_F(VerticalGateTest, ReasonAttributesObstacleVsTarget)
{
  declare({kTowerTop});
  const SafetyShield s = shield();
  agc_control::Reference desired;
  desired.pos = vec(0.0, 0.0, 12.0);          // 直接在塔心正上方（塔盘被门控移除）
  // 高度 12 > 10 + 0.5 ⇒ 塔盘不生效 ⇒ 无障碍介入
  const agc_air::SafetyResult high =
    s.apply(desired, vec(0.0, 0.0, 12.0), agc_control::Vector3::Zero(),
    vec(0.0, 0.0, 0.0), false);
  EXPECT_FALSE(high.modified);
  EXPECT_EQ(high.reason, "clear");
  EXPECT_EQ(high.rings_gated_off, 1);

  // 同一期望端点，但高度 5 m（低于顶面 + 净空）⇒ 塔盘生效 ⇒ 必须被推开
  const agc_air::SafetyResult low =
    s.apply(desired, vec(0.0, 0.0, 5.0), agc_control::Vector3::Zero(),
    vec(0.0, 0.0, 0.0), false);
  EXPECT_TRUE(low.modified);
  EXPECT_EQ(low.reason, "adjusted_obstacle");
  EXPECT_EQ(low.rings_gated_off, 0);

  // 目标盘：期望端点**穿入**目标圆盘（而当前位置在其外边界上）⇒ 可投影到边界 → 归因
  // adjusted_target。用目标盘半径作参考，避免"两端都在盘内 → 不可行"。
  const double tr = s.targetMinDist() + s.targetMargin() + s.dynamicMargin();
  agc_control::Reference near_target;
  near_target.pos = vec(30.0 - tr * 0.5, 30.0, 12.0);   // 盘中（距目标 0.5·tr）
  const agc_air::SafetyResult tgt =
    s.apply(near_target, vec(30.0 - tr, 30.0, 12.0),   // 恰在盘边界外（起点不在盘内）
    agc_control::Vector3::Zero(), vec(30.0, 30.0, 0.0), true);
  EXPECT_TRUE(tgt.modified);
  EXPECT_EQ(tgt.reason, "adjusted_target");
  EXPECT_EQ(tgt.rings_target, 1);
}

// ② 执行开关（`safety.enabled=false`）：判定全跑、参考不动。
// 观察臂的价值就是"能看见风险但不干预"，所以圆盘集 / 不可行 / 归因必须与执行臂**逐字段相同**。
TEST_F(VerticalGateTest, ObserveArmKeepsJudgementButNotTheCorrection)
{
  declare({kTowerTop});
  SafetyShield s_enforce = shield();   // 默认 enabled=true
  set_enforce(false);
  SafetyShield s_observe = shield();

  agc_control::Reference desired;
  desired.pos = vec(0.0, 0.0, 12.0);
  desired.vel = vec(0.5, 0.0, 0.0);
  const auto pos = vec(0.0, 0.0, 5.0);   // 低于顶面 + 净空 ⇒ 塔盘生效
  const auto zero = agc_control::Vector3::Zero();

  const agc_air::SafetyResult a =
    s_enforce.apply(desired, pos, zero, vec(0.0, 0.0, 0.0), false);
  const agc_air::SafetyResult b =
    s_observe.apply(desired, pos, zero, vec(0.0, 0.0, 0.0), false);

  // 判定同：归因 / 不可行 / 圆盘诊断逐字段一致。
  EXPECT_EQ(a.reason, b.reason);
  EXPECT_EQ(a.action, b.action);
  EXPECT_EQ(a.infeasible, b.infeasible);
  EXPECT_EQ(a.rings_obstacles, b.rings_obstacles);
  EXPECT_EQ(a.rings_gated_off, b.rings_gated_off);
  EXPECT_EQ(a.rings_target, b.rings_target);
  EXPECT_DOUBLE_EQ(a.gate_height_m, b.gate_height_m);

  // 执行不同：执行臂改写参考；观察臂原样返回（含 vel/acc）。
  EXPECT_TRUE(a.enforced);
  EXPECT_TRUE(a.modified);
  EXPECT_FALSE(b.enforced);
  EXPECT_FALSE(b.modified);
  EXPECT_DOUBLE_EQ(b.ref.pos.x(), desired.pos.x());
  EXPECT_DOUBLE_EQ(b.ref.pos.y(), desired.pos.y());
  EXPECT_DOUBLE_EQ(b.ref.vel.x(), desired.vel.x());
}

// 关闭时**不得**因为判定不可行而清零速度前馈——那仍是干预。
TEST_F(VerticalGateTest, ObserveArmKeepsFeedforwardWhenJudgementInfeasible)
{
  declare({kTowerTop});
  set_enforce(false);
  const SafetyShield s = shield();

  agc_control::Reference desired;
  // 起点与终点都在塔盘**外**、但连线穿过塔盘 ⇒ 扫掠复检失败 ⇒ 显式不可行。
  // （两端不成立时走的是"投影修正"分支，那里本来就不清前馈，测不出差异。）
  desired.pos = vec(-10.0, 0.0, 5.0);
  desired.vel = vec(0.8, 0.2, 0.0);
  const auto r = s.apply(desired, vec(10.0, 0.0, 5.0),
      agc_control::Vector3::Zero(), vec(0.0, 0.0, 0.0), false);
  EXPECT_TRUE(r.infeasible) << "构造前提：应判定为不可行";
  EXPECT_FALSE(r.enforced);
  EXPECT_DOUBLE_EQ(r.ref.vel.x(), 0.8) << "观察臂不得清零速度前馈";
  EXPECT_DOUBLE_EQ(r.ref.vel.y(), 0.2);
}

// 无生效约束时也要如实标 enforced（否则消费方分不清"没介入"和"没执行"）。
TEST_F(VerticalGateTest, ObserveArmMarksEnforcedFalseEvenWhenClear)
{
  declare({kTowerTop});
  set_enforce(false);
  const SafetyShield s = shield();
  agc_control::Reference desired;
  desired.pos = vec(0.0, 0.0, 12.0);
  const auto r = s.apply(desired, vec(0.0, 0.0, 12.0),
      agc_control::Vector3::Zero(), vec(0.0, 0.0, 0.0), false);
  EXPECT_EQ(r.reason, "clear");
  EXPECT_FALSE(r.modified);
  EXPECT_FALSE(r.enforced);
}
