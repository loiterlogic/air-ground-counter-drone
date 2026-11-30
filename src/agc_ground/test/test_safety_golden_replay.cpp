// P0-2: Deterministic offline golden replay suite for agc_ground safety_policy +
// dual-source LiDAR overlay + fixed-seed Hybrid A* SE(2) planner baseline.
// Zero ROS dependency; runs in milliseconds.

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <random>
#include <sstream>
#include <string>
#include <vector>

#include "agc_ground/planner_engine.hpp"
#include "safety_replay_lib.hpp"

namespace
{

std::string goldenPath(const std::string & name)
{
  return std::string(AGC_GROUND_GOLDEN_DIR) + "/" + name;
}

std::string readWholeFile(const std::string & path)
{
  std::ifstream in(path);
  if (!in) {return "";}
  return std::string((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
}

std::string plannerDigest(const agc_ground::planner::PathResult & res)
{
  uint64_t h = 1469598103934665603ULL;
  auto feed = [&](const std::string & s) {
    agc_ground::replay::hashFeed(h, s);
  };
  char buf[128];
  std::snprintf(
    buf, sizeof(buf), "ok=%d|out=%d|n=%zu|clr=%.3f|kmax=%.3f",
    res.success ? 1 : 0, static_cast<int>(res.outcome), res.poses.size(),
    res.clearance_min_m, res.max_curvature);
  feed(buf);
  for (const auto & p : res.poses) {
    std::snprintf(buf, sizeof(buf), "%.3f,%.3f,%.3f", p.x, p.y, p.yaw);
    feed(buf);
  }
  char hex[17];
  std::snprintf(hex, sizeof(hex), "%016llx", static_cast<unsigned long long>(h));
  return hex;
}

agc_ground::planner::PathResult runFixedSeedPlannerBaseline()
{
  constexpr int kW = 32;
  constexpr int kH = 32;
  constexpr double kRes = 0.5;
  constexpr double kOx = -8.0;
  constexpr double kOy = -8.0;

  std::vector<int8_t> cells(static_cast<size_t>(kW) * kH, 0);
  // Fixed-seed deterministic obstacle placement avoiding start (-5, 0) and goal (5, 0).
  std::mt19937 rng(20261129u);
  std::uniform_int_distribution<int> dx(6, kW - 7);
  std::uniform_int_distribution<int> dy(4, kH - 5);
  for (int k = 0; k < 14; ++k) {
    const int cx = dx(rng);
    const int cy = dy(rng);
    const double wx = kOx + (cx + 0.5) * kRes;
    const double wy = kOy + (cy + 0.5) * kRes;
    if (std::hypot(wx - (-5.0), wy - 0.0) < 2.5 || std::hypot(wx - 5.0, wy - 0.0) < 2.5) {
      continue;
    }
    cells[static_cast<size_t>(cy) * kW + cx] = 100;
    if (cx + 1 < kW) {cells[static_cast<size_t>(cy) * kW + (cx + 1)] = 100;}
  }

  agc_ground::planner::PlannerSnapshot snap;
  snap.grid.cells = cells.data();
  snap.grid.width = kW;
  snap.grid.height = kH;
  snap.grid.resolution = kRes;
  snap.grid.origin_x = kOx;
  snap.grid.origin_y = kOy;
  snap.grid.frame = "agc_world";
  snap.start = {-5.0, 0.0, 0.0};
  snap.goal = {5.0, 0.0, 0.0};
  snap.goal_valid = true;
  snap.authorized = true;
  snap.replan_reason = "golden_baseline";

  agc_ground::planner::HybridAstarSe2Planner engine;
  return engine.plan(snap);
}

void assertGoldenTrace(const std::string & filename, long expected_samples, const std::string & expected_digest)
{
  const auto rep = agc_ground::replay::runTraceFile(goldenPath(filename), true);
  ASSERT_TRUE(rep.io_ok) << rep.error;
  EXPECT_TRUE(rep.error.empty()) << rep.error;
  EXPECT_EQ(rep.total, expected_samples) << filename;
  EXPECT_EQ(rep.matched, expected_samples) << filename;
  EXPECT_EQ(rep.state_mismatch, 0) << filename;
  EXPECT_EQ(rep.reason_mismatch, 0) << filename;
  EXPECT_EQ(rep.speed_mismatch, 0) << filename;
  EXPECT_EQ(rep.flag_mismatch, 0) << filename;
  for (const auto & m : rep.mismatches) {
    ADD_FAILURE() << filename << ": " << m;
  }
  EXPECT_EQ(rep.digest_hex, expected_digest) << filename << " digest drifted";
}

}  // namespace

TEST(SafetyGoldenReplay, NormalAvoidance)
{
  assertGoldenTrace("normal_avoidance.jsonl", 8, "448fba67e497261a");
}

TEST(SafetyGoldenReplay, DenseObstacles)
{
  assertGoldenTrace("dense_obstacles.jsonl", 10, "de70b54f15c56075");
}

TEST(SafetyGoldenReplay, LidarDropout)
{
  assertGoldenTrace("lidar_dropout.jsonl", 6, "41c5b967c4cd8ed8");
}

TEST(SafetyGoldenReplay, DualSourceSwitch)
{
  assertGoldenTrace("dual_source_switch.jsonl", 6, "e1aacd2d2278071d");
}

TEST(SafetyGoldenReplay, BoundaryEstop)
{
  assertGoldenTrace("boundary_estop.jsonl", 7, "f16dd413edfc65ee");
}

TEST(ControlGoldenBaseline, FixedSeedPlannerDeterministicAndMatchesManifest)
{
  const auto r1 = runFixedSeedPlannerBaseline();
  const auto r2 = runFixedSeedPlannerBaseline();
  ASSERT_TRUE(r1.success) << r1.detail;
  ASSERT_TRUE(r2.success) << r2.detail;
  ASSERT_EQ(r1.poses.size(), r2.poses.size());
  const std::string d1 = plannerDigest(r1);
  const std::string d2 = plannerDigest(r2);
  EXPECT_EQ(d1, d2) << "fixed-seed planner must be bit-deterministic across runs";

  const std::string manifest = readWholeFile(goldenPath("control_baseline_manifest.json"));
  ASSERT_FALSE(manifest.empty()) << "missing control_baseline_manifest.json";
  std::string expected_planner_digest;
  ASSERT_TRUE(agc_ground::replay::findKey(manifest, "planner_digest", &expected_planner_digest));
  EXPECT_EQ(d1, expected_planner_digest)
    << "planner golden baseline drifted (poses=" << r1.poses.size()
    << ", clearance=" << r1.clearance_min_m << ")";
}

TEST(LidarSpatialSweep, MatchesExactReferenceWithoutFalseNegatives)
{
  std::mt19937 rng(424242u);
  std::uniform_real_distribution<double> coord(-4.5, 4.5);
  std::uniform_real_distribution<double> vel(-1.2, 1.2);
  std::uniform_real_distribution<double> yaw_dist(-3.14159, 3.14159);

  agc_ground::LidarSweepWorkspace ws;
  agc_ground::LidarVoxelDedupWorkspace dedup_ws;
  constexpr double kHalfL = 0.5037;
  constexpr double kHalfW = 0.28545;
  constexpr double kMargin = 0.10;
  constexpr int kSteps = 24;

  for (int trial = 0; trial < 120; ++trial) {
    const double bx = coord(rng) * 0.2;
    const double by = coord(rng) * 0.2;
    const double yaw = yaw_dist(rng);
    const double v = vel(rng);
    const double w = vel(rng);
    const double dist = 0.25 + std::abs(v) * 0.9;
    const double stop_t = 0.35 + std::abs(v) / 2.0;

    std::deque<agc_ground::LidarWorldFrame> raw_frames;
    std::deque<agc_ground::LidarWorldFrame> dedup_frames;
    const int n_pts = (trial % 2 == 0) ? 40 : 600;
    agc_ground::LidarWorldFrame f;
    f.stamp = 10.0;
    f.points.reserve(static_cast<size_t>(n_pts));
    for (int i = 0; i < n_pts; ++i) {
      f.points.push_back({bx + coord(rng), by + coord(rng)});
    }
    raw_frames.push_back(f);
    agc_ground::deduplicateLidarWorldFrame(f, 0.05, dedup_ws);
    dedup_frames.push_back(std::move(f));

    // Exact unindexed reference
    const double c = std::cos(yaw), sn = std::sin(yaw);
    bool ref_hit = false;
    for (const auto & q : raw_frames.front().points) {
      const double dx = q[0] - bx, dy = q[1] - by;
      if (agc_ground::lidarSweptPoint(
          c * dx + sn * dy, -sn * dx + c * dy, v, w, dist, stop_t,
          kHalfL, kHalfW, kMargin, kSteps))
      {
        ref_hit = true;
        break;
      }
    }

    const bool fast_raw_hit = agc_ground::lidarFramesSweepBlocked(
      raw_frames, bx, by, yaw, v, w, dist, stop_t, kHalfL, kHalfW, kMargin, kSteps, 0.05, ws);
    const bool fast_dedup_hit = agc_ground::lidarFramesSweepBlocked(
      dedup_frames, bx, by, yaw, v, w, dist, stop_t, kHalfL, kHalfW, kMargin, kSteps, 0.05, ws);

    if (ref_hit) {
      EXPECT_TRUE(fast_raw_hit) << "raw indexed sweep missed reference hit on trial " << trial;
      EXPECT_TRUE(fast_dedup_hit) << "voxel-dedup sweep missed reference hit on trial " << trial;
    }
  }
}

TEST(LidarSpatialSweep, HighDensity24FramesMeetsRealTimeBudget)
{
  // Stress test 1: 24 frames x 15,840 points (380,160 raw points) from 44 vertical beams
  // hitting dense vertical obstacle surfaces around ego (outside forward corridor).
  agc_ground::LidarVoxelDedupWorkspace dedup_ws;
  agc_ground::LidarSweepWorkspace ws;
  std::deque<agc_ground::LidarWorldFrame> frames;
  constexpr int kFrames = 24;
  constexpr int kAzimuths = 360;
  constexpr int kRings = 44;
  for (int fi = 0; fi < kFrames; ++fi) {
    agc_ground::LidarWorldFrame frame;
    frame.stamp = 10.0 + fi * 0.08;
    frame.points.reserve(kAzimuths * kRings);
    for (int az = 0; az < kAzimuths; ++az) {
      const double theta = (static_cast<double>(az) / kAzimuths) * 2.0 * 3.14159265358979323846;
      const double r_wall = 2.4 + 0.6 * std::sin(4.0 * theta);
      for (int ring = 0; ring < kRings; ++ring) {
        // 44 vertical beams on a vertical obstacle surface jitter within +-0.015 m (ADR-0064).
        const double r = r_wall + 0.0006 * (ring - 22) + 0.001 * fi;
        frame.points.push_back({r * std::cos(theta), r * std::sin(theta)});
      }
    }
    ASSERT_EQ(frame.points.size(), static_cast<size_t>(kAzimuths * kRings));
    agc_ground::deduplicateLidarWorldFrame(frame, 0.05, dedup_ws);
    ASSERT_LT(frame.points.size(), 1500u) << "voxel deduplication should collapse vertical wall rings";
    frames.push_back(std::move(frame));
  }

  std::vector<double> wall_ms;
  wall_ms.reserve(80);
  for (int tick = 0; tick < 80; ++tick) {
    const double t0_v = 1.0;
    const double t0_w = (tick % 2 == 0) ? 0.35 : -0.35;
    const auto t0 = std::chrono::steady_clock::now();
    const bool hit = agc_ground::lidarFramesSweepBlocked(
      frames, 0.0, 0.0, 0.0, t0_v, t0_w, 0.85, 0.75, 0.5037, 0.28545, 0.10, 24, 0.05, ws);
    const double dt_ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - t0).count();
    EXPECT_FALSE(hit);
    wall_ms.push_back(dt_ms);
  }
  std::sort(wall_ms.begin(), wall_ms.end());
  const double p95 = wall_ms[static_cast<size_t>(0.95 * (wall_ms.size() - 1))];
  const double p99 = wall_ms[static_cast<size_t>(0.99 * (wall_ms.size() - 1))];
  EXPECT_LE(p95, 3.0) << "P95=" << p95 << " ms exceeded 3.0 ms gate";
  EXPECT_LE(p99, 5.0) << "P99=" << p99 << " ms exceeded 5.0 ms gate";

  // Stress test 2: worst-case un-deduplicated 24 x 5,760 = 138,240 raw points within 5 m.
  std::deque<agc_ground::LidarWorldFrame> raw_dense_frames;
  for (int fi = 0; fi < kFrames; ++fi) {
    agc_ground::LidarWorldFrame frame;
    frame.stamp = 10.0 + fi * 0.08;
    frame.points.reserve(5760);
    for (int i = 0; i < 5760; ++i) {
      const double theta = (static_cast<double>(i % 360) / 360.0) * 2.0 * 3.14159265358979323846;
      const double r = 2.4 + 0.15 * static_cast<double>(i / 360);
      frame.points.push_back({r * std::cos(theta), r * std::sin(theta)});
    }
    raw_dense_frames.push_back(std::move(frame));
  }
  std::vector<double> raw_wall_ms;
  raw_wall_ms.reserve(40);
  for (int tick = 0; tick < 40; ++tick) {
    const auto t0 = std::chrono::steady_clock::now();
    const bool hit = agc_ground::lidarFramesSweepBlocked(
      raw_dense_frames, 0.0, 0.0, 0.0, 1.0, 0.3, 0.85, 0.75, 0.5037, 0.28545, 0.10, 24, 0.05, ws);
    const double dt_ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - t0).count();
    EXPECT_FALSE(hit);
    raw_wall_ms.push_back(dt_ms);
  }
  std::sort(raw_wall_ms.begin(), raw_wall_ms.end());
  const double raw_p95 = raw_wall_ms[static_cast<size_t>(0.95 * (raw_wall_ms.size() - 1))];
  const double raw_p99 = raw_wall_ms[static_cast<size_t>(0.99 * (raw_wall_ms.size() - 1))];
  EXPECT_LE(raw_p95, 3.0) << "Raw 138k P95=" << raw_p95 << " ms exceeded 3.0 ms gate";
  EXPECT_LE(raw_p99, 5.0) << "Raw 138k P99=" << raw_p99 << " ms exceeded 5.0 ms gate";
}
