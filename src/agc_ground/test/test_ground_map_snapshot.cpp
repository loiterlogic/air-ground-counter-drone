#include <gtest/gtest.h>

#include <string_view>

#include "agc_ground/ground_map_snapshot.hpp"
#include "agc_ground/planner_engine.hpp"
#include "agc_ground/safety_policy.hpp"

namespace agc_ground
{
namespace
{

struct SnapshotFixture : testing::Test
{
  static constexpr int kSize = 40;
  static constexpr int kStart = 20 * kSize + 20;
  static constexpr int64_t kNow = 10100000000;
  GroundMapSnapshotView view;
  GroundMapSnapshotView::Snapshot snapshot;
  GroundMapFootprint body{
    0.25, 0.25, 0.0, 0.5037, 0.28545, builtin_interfaces::msg::Time(), "agc_world"};
  nav_msgs::msg::OccupancyGrid raw;

  SnapshotFixture()
  {
    body.stamp.sec = 10;
    raw.header.frame_id = "agc_world";
    raw.header.stamp.sec = 10;
    raw.info.width = kSize;
    raw.info.height = kSize;
    raw.info.resolution = 0.5F;
    raw.info.origin.position.x = -10.0;
    raw.info.origin.position.y = -10.0;
    raw.info.origin.orientation.w = 1.0;
    raw.data.assign(kSize * kSize, 0);
    raw.data[kStart] = -1;
    snapshot.map = raw;
    snapshot.odom_stamp = body.stamp;
    snapshot.observation_stamp = body.stamp;
    snapshot.half_length_m = body.half_length;
    snapshot.half_width_m = body.half_width;
    snapshot.margin_m = 0.0;
    snapshot.fine_factor = 2;
    snapshot.coarse_indices = {kStart};
    snapshot.self_masks = {0xF};
  }

  planner::PlannerSnapshot planInput(const int8_t * cells) const
  {
    planner::PlannerSnapshot in;
    in.grid.cells = cells;
    in.grid.width = kSize;
    in.grid.height = kSize;
    in.grid.resolution = 0.5;
    in.grid.origin_x = -10.0;
    in.grid.origin_y = -10.0;
    in.grid.frame = "agc_world";
    in.grid.stamp_s = 10.0;
    in.start = {body.x, body.y, body.yaw};
    in.goal = {4.25, 0.25, 0.0};
    in.goal_valid = true;
    in.authorized = true;
    return in;
  }

  SafetyDecision speed(const int8_t * cells) const
  {
    SafetyPolicy safety;
    auto params = safety.params();
    params.recover_ticks = 1;
    safety.setParams(params);
    SafetyInputs in;
    in.now_s = 10.1;
    in.has_body = true;
    in.body = {body.x, body.y, body.yaw, true, true, 10.0};
    in.has_command = true;
    in.command = {0.3, 0.0, true, true, true, 10.0};
    in.has_map = true;
    in.map.data = cells;
    in.map.width = kSize;
    in.map.height = kSize;
    in.map.resolution = 0.5;
    in.map.origin_x = -10.0;
    in.map.origin_y = -10.0;
    in.map.frame_ok = true;
    in.map.stamp_s = 10.0;
    in.map_valid_flag = true;
    in.has_permit = true;
    in.permit = {3, 10.0};
    safety.step(in);
    return safety.step(in);
  }
};

TEST_F(SnapshotFixture, VerifiedSelfOcclusionAllowsStartingWithoutChangingRawMap)
{
  auto planner = planner::createPlanner();
  EXPECT_EQ(
    planner->plan(planInput(raw.data.data())).failure, planner::PlanFailure::kStartNotFree);
  EXPECT_DOUBLE_EQ(speed(raw.data.data()).out_v, 0.0);
  const auto * local = view.cells(raw, &snapshot, body, kNow);
  ASSERT_EQ(local[kStart], 0);
  EXPECT_TRUE(planner->plan(planInput(local)).success);
  EXPECT_GT(speed(local).out_v, 0.0);
  EXPECT_EQ(raw.data[kStart], -1);
}

TEST_F(SnapshotFixture, UnknownOrObstacleOutsideBodyStillStopsSafety)
{
  for (const auto value : {-1, 100}) {
    raw.data[kStart + 1] = static_cast<int8_t>(value);
    snapshot.map = raw;
    const auto * local = view.cells(raw, &snapshot, body, kNow);
    ASSERT_EQ(local[kStart], 0);
    EXPECT_EQ(local[kStart + 1], value);
    EXPECT_DOUBLE_EQ(speed(local).out_v, 0.0);
  }
  raw.data[kStart] = 100;
  snapshot.map = raw;
  EXPECT_EQ(view.cells(raw, &snapshot, body, kNow)[kStart], 100);
}

TEST_F(SnapshotFixture, DepartedBodyStalePoseAndUnpairedMapPreserveUnknown)
{
  EXPECT_EQ(view.cells(raw, &snapshot, body, kNow + 500000000), raw.data.data());
  auto departed = body;
  departed.x += 0.5;
  EXPECT_EQ(view.cells(raw, &snapshot, departed, kNow), raw.data.data());
  auto outdated = body;
  --outdated.stamp.sec;
  EXPECT_EQ(view.cells(raw, &snapshot, outdated, kNow), raw.data.data());
  snapshot.map.data[kStart + 1] = 100;
  EXPECT_EQ(view.cells(raw, &snapshot, body, kNow), raw.data.data());
}

TEST_F(SnapshotFixture, RevalidationUsesFreshPoseAndBlocksNewObstacle)
{
  auto planner = planner::createPlanner();
  const auto result = planner->plan(planInput(view.cells(raw, &snapshot, body, kNow)));
  ASSERT_TRUE(result.success);
  const int64_t recheck = kNow + 500000000;
  EXPECT_EQ(view.cells(raw, &snapshot, body, recheck), raw.data.data());

  body.stamp.nanosec = 550000000;
  raw.header.stamp = body.stamp;
  snapshot.odom_stamp = body.stamp;
  snapshot.observation_stamp = body.stamp;
  snapshot.map = raw;
  auto verify = planInput(view.cells(raw, &snapshot, body, recheck));
  EXPECT_TRUE(planner::HybridAstarSe2Planner::validatePath(verify, result.poses).ok);

  raw.data[kStart + 4] = 100;
  snapshot.map = raw;
  verify = planInput(view.cells(raw, &snapshot, body, recheck));
  EXPECT_FALSE(planner::HybridAstarSe2Planner::validatePath(verify, result.poses).ok);
}

TEST_F(SnapshotFixture, FreshObservationCanRefreshTheSameRawMap)
{
  body.stamp.nanosec = 550000000;
  const int64_t stamp = kNow + 500000000;
  EXPECT_EQ(view.cells(raw, &snapshot, body, stamp)[kStart], -1);
  snapshot.observation_stamp = snapshot.odom_stamp = body.stamp;
  EXPECT_EQ(view.cells(raw, &snapshot, body, stamp)[kStart], 0);
  EXPECT_TRUE(planner::createPlanner()->plan(planInput(
    view.cells(raw, &snapshot, body, stamp))).success);
  snapshot.observation_stamp.nanosec = 650000000;
  EXPECT_EQ(view.cells(raw, &snapshot, body, stamp)[kStart], -1);
  snapshot.observation_stamp = body.stamp;
  raw.header.stamp.nanosec = 500000000;
  EXPECT_EQ(view.cells(raw, &snapshot, body, stamp)[kStart], -1);
}

TEST_F(SnapshotFixture, PartiallyCoveredCenterCellIsCleared)
{
  // ADR-0063 修订：车体压在粗格交界上时，**部分覆盖**也必须清空。
  // 早先要求格内每个自车细格都完整落在车体内，于是交界处的两个粗格都不满足 →
  // 车心旁留一格 -1，起步门与提交门每拍都拒绝（实测 sparse_map 连拒 4 次 × 4.6 s）。
  auto partial = body;
  // 车心移到粗格 kStart 的右下角附近：只有部分细格落在车体内。
  partial.x = 0.25 + 0.24;
  partial.y = 0.25 + 0.24;
  const int8_t * cells = view.cells(raw, &snapshot, partial, kNow);
  ASSERT_NE(cells, raw.data.data()) << "部分覆盖必须触发清空";
  EXPECT_EQ(cells[kStart], 0);
}

TEST_F(SnapshotFixture, DepartedCenterCellStaysUnknown)
{
  // 车心已不在该粗格内 → **不**清（保留「驶离后恢复原图判定」的语义）。
  // 只按「任一细格触碰」会误清：车尾与旧格重叠时车其实已经开走了。
  auto departed = body;
  departed.x += 0.5;
  EXPECT_EQ(view.cells(raw, &snapshot, departed, kNow), raw.data.data());
}

TEST_F(SnapshotFixture, MarginBandClearsUnknownRingAroundBody)
{
  // ADR-0063 决策 2：车体外的 `margin` 误差带内未知格归属自车，带外仍保留未知。
  // 病灶 `20261125-custom-0-172227-5781`：起步门按「车体 + footprint_margin」判
  // footprint，证据侧只覆盖车体，环上未知永远清不掉 → 81 次 start_evidence_missing、
  // 0 次搜索、路程 0 m。
  //
  // 车心 (0.25,0.25)、半长 0.5037：右侧粗格（kStart+1，x∈[0.5,1.0)）的子格
  // (0.875,0.125) 在车体外 0.37 m —— 正好落在 0.3536 的误差带内。
  const int ring = kStart + 1;
  auto ring_raw = raw;
  ring_raw.data[ring] = -1;
  auto ring_snapshot = snapshot;
  ring_snapshot.map = ring_raw;
  ring_snapshot.coarse_indices = {ring};
  ring_snapshot.self_masks = {0xF};

  // margin=0：车体不覆盖该格 → 保留未知（旧行为）。
  ring_snapshot.margin_m = 0.0;
  EXPECT_EQ(view.cells(ring_raw, &ring_snapshot, body, kNow), ring_raw.data.data())
    << "无误差带时车体外未知必须保留";

  // margin=0.3536：带内未知被自车证据清空。
  ring_snapshot.margin_m = 0.3536;
  const int8_t * cells = view.cells(ring_raw, &ring_snapshot, body, kNow);
  ASSERT_NE(cells, ring_raw.data.data()) << "带内未知必须被自车证据清空";
  EXPECT_EQ(cells[ring], 0);

  // 消费者只认「两边都声称覆盖」的部分：生产端 margin 大于消费者侧 body 时，
  // 取生产端快照里的 margin；生产端为 0 则不通融。
  auto big_band = ring_snapshot;
  big_band.margin_m = 0.0;
  EXPECT_EQ(view.cells(ring_raw, &big_band, body, kNow), ring_raw.data.data());
}

TEST_F(SnapshotFixture, SmallOdomDeliverySkewStillVerifiesButLargeSkewRejects)
{
  // 两订阅方间 ≤ 100 ms 的异步里程计投递偏斜不应误拒快照；超过容差仍拒绝（ADR-0063）。
  snapshot.odom_stamp.sec = 10;
  snapshot.odom_stamp.nanosec = 50000000;
  EXPECT_EQ(view.cells(raw, &snapshot, body, kNow)[kStart], 0);

  snapshot.odom_stamp.nanosec = 150000000;
  EXPECT_EQ(view.cells(raw, &snapshot, body, kNow + 100000000), raw.data.data());
}

TEST(GroundMapSnapshot, StationaryPathReacquisitionKeepsTheSafetyGates)
{
  // sparse_map 仿真 124.0 s 风险图的局部窗口，含车心自车位图和对应走廊风险格。
  constexpr std::string_view rows[] = {
    "......4+++4........55..", "5......555.............", "5......................",
    "..............55.......", ".............4++4......", "............5+XX+5.....",
    "............5+XX+5.....", ".............4++4......", "..............55.......",
    ".......................", "..........?............", ".555...................",
    "4+++4........55........", "+XXX+5......4++4.......", "+XXX+5.....5+XX+5......",
    "4+XX+5.....5+XX+5......", ".4++4.......4++4......4", "..55.........55......5+",
    ".....................5+", ".....................5+",
  };
  nav_msgs::msg::OccupancyGrid raw;
  raw.header.frame_id = "agc_world";
  raw.header.stamp.sec = 123;
  raw.header.stamp.nanosec = 768000000;
  raw.info.width = rows[0].size();
  raw.info.height = std::size(rows);
  raw.info.resolution = 0.5;
  raw.info.origin.position.x = -15.5;
  raw.info.origin.position.y = -3.0;
  raw.info.origin.orientation.w = 1.0;
  for (const auto row : rows) {
    for (const char cell : row) {
      switch (cell) {
        case '4': raw.data.push_back(44); break;
        case '5': raw.data.push_back(5); break;
        case '+': raw.data.push_back(99); break;
        case 'X': raw.data.push_back(100); break;
        case '?': raw.data.push_back(-1); break;
        default: raw.data.push_back(0); break;
      }
    }
  }
  constexpr int64_t now_ns = 124024000000;
  GroundMapFootprint body{-10.274116973, 2.191879268, 0.4519064517, 0.5037, 0.28545,
    builtin_interfaces::msg::Time(), "agc_world"};
  body.stamp.sec = 124;
  GroundMapSnapshotView::Snapshot snapshot;
  snapshot.map = raw;
  snapshot.odom_stamp.sec = 123;
  snapshot.odom_stamp.nanosec = 988000000;
  snapshot.observation_stamp = body.stamp;
  snapshot.half_length_m = body.half_length;
  snapshot.half_width_m = body.half_width;
  snapshot.margin_m = 0.0;
  snapshot.fine_factor = 2;
  const auto center_index = 10 * raw.info.width + 10;
  snapshot.coarse_indices = {center_index};
  snapshot.self_masks = {9};

  GroundMapSnapshotView view;
  SafetyPolicy policy;
  const auto step = [&](double v, double w, const GroundMapSnapshotView::Snapshot * evidence) {
      SafetyInputs in;
      in.now_s = 124.024;
      in.has_command = in.has_body = in.has_map = in.has_permit = true;
      in.command = {v, w, true, true, true, 124.0};
      in.body = {body.x, body.y, body.yaw, true, true, 124.0};
      in.map = {view.cells(raw, evidence, body, now_ns), static_cast<int>(raw.info.width),
        static_cast<int>(raw.info.height), raw.info.resolution, -15.5, -3.0, true, 123.768};
      in.permit = {3, 124.0};
      return policy.step(in);
    };
  const auto rejected = step(1.146, -0.732, &snapshot);
  EXPECT_EQ(rejected.state, SafetyState::kStopCollision);
  EXPECT_NEAR(rejected.diag.d_corridor_m, 1.644, 0.001);
  EXPECT_DOUBLE_EQ(rejected.out_v, 0.0);

  const auto rotation = step(0.0, -0.653, &snapshot);
  EXPECT_DOUBLE_EQ(rotation.out_v, 0.0);
  EXPECT_LT(rotation.out_w, 0.0);
  body.yaw = 0.36;
  EXPECT_GT(step(1.19, -0.516, &snapshot).out_v, 0.0);
  EXPECT_DOUBLE_EQ(step(1.19, -0.516, nullptr).out_v, 0.0);

  raw.data[center_index] = 100;
  snapshot.map = raw;
  EXPECT_DOUBLE_EQ(step(0.0, -0.653, &snapshot).out_w, 0.0);
}

TEST(GroundMapSnapshot, TiltedMarginBandVerifiesStraddledRearCoarseCell)
{
  nav_msgs::msg::OccupancyGrid raw;
  raw.header.frame_id = "agc_world";
  raw.header.stamp.sec = 70;
  raw.info.width = 4;
  raw.info.height = 4;
  raw.info.resolution = 0.5;
  raw.info.origin.position.x = 20.0;
  raw.info.origin.position.y = -13.5;
  raw.info.origin.orientation.w = 1.0;
  raw.data.assign(16, 0);
  raw.data[1] = -1;  // x∈[20.5,21.0), y∈[-13.5,-13.0)

  GroundMapFootprint body{20.141749, -13.335785, 2.890490, 0.5037, 0.28545,
    raw.header.stamp, "agc_world"};
  GroundMapSnapshotView::Snapshot snapshot;
  snapshot.map = raw;
  snapshot.odom_stamp = raw.header.stamp;
  snapshot.observation_stamp = raw.header.stamp;
  snapshot.half_length_m = body.half_length;
  snapshot.half_width_m = body.half_width;
  snapshot.margin_m = 0.3536;
  snapshot.fine_factor = 2;
  snapshot.coarse_indices = {1};
  snapshot.self_masks = {0xF};

  GroundMapSnapshotView view;
  const int64_t now_ns = 70LL * 1000000000LL;
  const int8_t * cleared = view.cells(raw, &snapshot, body, now_ns);
  ASSERT_NE(cleared, raw.data.data());
  EXPECT_EQ(cleared[1], 0);

  // margin=0 时仍严格保持原值 -1
  snapshot.margin_m = 0.0;
  EXPECT_EQ(view.cells(raw, &snapshot, body, now_ns), raw.data.data());
}

}  // namespace
}  // namespace agc_ground
