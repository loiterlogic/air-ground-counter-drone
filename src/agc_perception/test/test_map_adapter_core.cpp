// P0-2: Deterministic offline frame-sequence replay tests & fixed-seed golden baseline
// for agc_perception::MapAdapterCore (zero ROS dependency, millisecond execution).

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <random>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "agc_perception/ground_odom_freshness.hpp"
#include "agc_perception/map_adapter_core.hpp"
#include "agc_ground/ground_costmap.hpp"

namespace
{

using namespace agc_perception;

MapAdapterConfig makeTestConfig()
{
  MapAdapterConfig cfg;
  cfg.world_frame = "agc_world";
  cfg.obstacle_source = "config";
  cfg.scenario_version = "p0_2_test";
  cfg.resolution = 0.5;
  cfg.perception_resolution = 0.25;
  cfg.size_x = 16.0;
  cfg.size_y = 16.0;
  cfg.origin_x = -8.0;
  cfg.origin_y = -8.0;
  cfg.min_hits_for_occupied = 2;
  cfg.lidar_min_hits_for_occupied = 2;
  return cfg;
}

void feedStandardSensorSetup(MapAdapterCore & core, double t_s, double car_x = 0.0, double car_y = 0.0)
{
  // Camera info: 640x640, fx=fy=320 (90 deg FOV)
  core.onCameraInfo({320.0, 320.0, 320.0, 320.0}, 640, 640);
  // Ground car at (car_x, car_y, 0.0), yaw=0
  core.onSelfOdom(
    t_s, static_cast<int64_t>(std::llround(t_s * 1e9)),
    car_x, car_y, 0.0, {0.0, 0.0, 0.0, 1.0}, true);
}

FootprintFrameInput makeFootprints()
{
  FootprintFrameInput frame;
  frame.camera_pose.body_pos = {0.0, 0.0, 11.758};
  return frame;
}

// Create a small 3x3 cluster of obstacle points around (cx, cy, z)
void appendCluster(
  FootprintFrameInput & frame, double cx, double cy, double z,
  const std::string & inst_id, uint8_t cls = 1)
{
  for (int dy = -1; dy <= 1; ++dy) {
    for (int dx = -1; dx <= 1; ++dx) {
      frame.points.push_back({cx + dx * 0.06, cy + dy * 0.06, z});
      if (frame.is_depth) {
        frame.point_class.push_back(cls);
      }
      frame.point_instance_id.push_back(inst_id);
    }
  }
}

LidarScanInput makeLidarScan(double t_s, double obs_x, double obs_y, bool include_ground = true)
{
  LidarScanInput scan;
  scan.stamp_s = t_s;
  scan.world_from_lidar.body_pos.z = 0.48;
  scan.body_from_lidar.body_pos.z = 0.48;
  // Obstacle return in height band [0.15, 0.623]: lidar_mount_z=0.48, pt.z=-0.10 -> endpoint_h=0.38
  scan.points.push_back({obs_x, obs_y, -0.10});
  scan.points.push_back({obs_x + 0.05, obs_y, -0.05});
  if (include_ground) {
    // Ground returns around +x and -y: lidar_origin.z=0.48, endpoint_h=0.0 -> pt.z=-0.48
    for (double gx : {2.5, 3.5, 4.5}) {
      scan.points.push_back({gx, 0.0, -0.48});
    }
    for (double gy : {-2.5, -3.5}) {
      scan.points.push_back({0.0, gy, -0.48});
    }
  }
  return scan;
}

size_t fineIdx(const MapAdapterCore & core, double wx, double wy)
{
  const auto & g = core.perceptionGeo();
  const int ix = worldToGrid(wx, g.fine_origin_x, g.fine_resolution);
  const int iy = worldToGrid(wy, g.fine_origin_y, g.fine_resolution);
  return static_cast<size_t>(iy) * g.fine_width + ix;
}

void hashFeed(uint64_t & h, const std::string & s)
{
  for (unsigned char c : s) {
    h ^= c;
    h *= 1099511628211ULL;
  }
  h ^= 0xff;
  h *= 1099511628211ULL;
}

std::string goldenPath(const std::string & name)
{
  return std::string(AGC_PERCEPTION_GOLDEN_DIR) + "/" + name;
}

std::string runFixedSeedPerceptionSequence(std::vector<std::string> * rows_out = nullptr)
{
  auto cfg = makeTestConfig();
  cfg.scenario_version = "p0_2_golden_v1";
  MapAdapterCore core(cfg);
  agc_ground::GroundCostmap costmap({0.6, 1.0}, 3.0);
  std::vector<int8_t> previous_risk;
  std::mt19937 rng(20261129u);
  std::uniform_real_distribution<double> jitter(-0.02, 0.02);

  uint64_t digest = 1469598103934665603ULL;
  auto recordTick = [&](const char * label, double t_s) {
    const auto out = core.tick(t_s, static_cast<int64_t>(std::llround(t_s * 1e9)), true);
    const auto & g = core.planningGrid();
    costmap.update(g.width, g.height, g.resolution, g.data);
    const auto & risk = costmap.risk();
    const bool changed = risk != previous_risk;
    previous_risk = risk;
    const auto & snapshot = core.groundSnapshot();
    const auto self_count = std::count_if(
      snapshot.coarse_indices.begin(), snapshot.coarse_indices.end(), [&](uint32_t index) {
        return costmap.permitsSelfOcclusion(index, snapshot.external_candidates);
      });
    const long free_n = std::count(risk.begin(), risk.end(), static_cast<int8_t>(0));
    const long unk_n = std::count(risk.begin(), risk.end(), static_cast<int8_t>(-1));
    const std::string risk_hash = contentIdentityHash(
      cfg.world_frame, cfg.obstacle_source, cfg.scenario_version,
      g.resolution, g.width, g.height, g.origin_x, g.origin_y, risk);
    const std::string ev_hash = hashBytes(core.evidenceData());
    char buf[256];
    std::snprintf(
      buf, sizeof(buf),
      "%s|t=%.2f|mode=%u|valid=%d|chg=%d|bwd=%d|occ=%ld|free=%ld|unk=%ld|gs=%zu|inst=%zu|gh=%s|eh=%s",
      label, t_s, static_cast<unsigned>(out.source_status.mode),
      out.valid ? 1 : 0, changed ? 1 : 0, out.clock_moved_backward ? 1 : 0,
      g.occupied, free_n, unk_n,
      static_cast<size_t>(self_count),
      core.instanceTracker().confirmedCount(),
      risk_hash.c_str(), ev_hash.c_str());
    hashFeed(digest, buf);
    if (rows_out != nullptr) {rows_out->push_back(buf);}
    return out;
  };

  // Phase 1: Startup tick (no sensors yet)
  recordTick("startup", 10.0);

  // Phase 2: Dual-source FULL with obstacle + self-occlusion
  for (int k = 0; k < 3; ++k) {
    const double t = 10.1 + 0.1 * k;
    feedStandardSensorSetup(core, t, 0.0, 0.0);
    auto fp = makeFootprints();
    fp.stamp_s = t;
    fp.stamp_ns = static_cast<int64_t>(std::llround(t * 1e9));
    appendCluster(fp, 2.5 + jitter(rng), 2.5 + jitter(rng), 1.2, "obs_a");
    fp.self_occlusion_points.push_back({0.1, 0.0, 0.3});
    fp.self_occlusion_points.push_back({-0.1, 0.05, 0.3});
    core.onFootprints(fp, t + 0.01);
    core.onLidar(makeLidarScan(t, -3.0, 0.0, true), t + 0.01);
  }
  recordTick("dual_full_1", 10.5);
  feedStandardSensorSetup(core, 11.2, 0.0, 0.0);
  {
    auto fp = makeFootprints();
    fp.stamp_s = 11.2;
    fp.stamp_ns = 11200000000LL;
    appendCluster(fp, 2.5, 2.5, 1.2, "obs_a");
    fp.self_occlusion_points.push_back({0.0, 0.0, 0.3});
    core.onFootprints(fp, 11.21);
    core.onLidar(makeLidarScan(11.2, -3.0, 0.0, true), 11.21);
  }
  recordTick("dual_full_2", 11.5);

  // Phase 3: Camera dropout -> LIDAR_ONLY
  feedStandardSensorSetup(core, 12.8, 0.0, 0.0);
  core.onLidar(makeLidarScan(12.8, -3.0, 0.0, true), 12.81);
  recordTick("cam_drop_lidar_only", 13.0);

  // Phase 4: Camera recovers < 1.0s -> stays LIDAR_ONLY
  feedStandardSensorSetup(core, 13.4, 0.0, 0.0);
  {
    auto fp = makeFootprints();
    fp.stamp_s = 13.4;
    fp.stamp_ns = 13400000000LL;
    appendCluster(fp, 2.5, 2.5, 1.2, "obs_a");
    core.onFootprints(fp, 13.41);
    core.onLidar(makeLidarScan(13.4, -3.0, 0.0, true), 13.41);
  }
  recordTick("cam_recover_hold", 13.5);

  // Phase 5: Camera contiguous >= 1.0s -> promotes to FULL
  feedStandardSensorSetup(core, 14.3, 0.0, 0.0);
  {
    auto fp = makeFootprints();
    fp.stamp_s = 14.3;
    fp.stamp_ns = 14300000000LL;
    appendCluster(fp, 2.5, 2.5, 1.2, "obs_a");
    core.onFootprints(fp, 14.31);
    core.onLidar(makeLidarScan(14.3, -3.0, 0.0, true), 14.31);
  }
  recordTick("cam_recover_full", 14.6);

  // Phase 6: LiDAR dropout -> CAM_ONLY
  feedStandardSensorSetup(core, 15.2, 0.0, 0.0);
  {
    auto fp = makeFootprints();
    fp.stamp_s = 15.2;
    fp.stamp_ns = 15200000000LL;
    appendCluster(fp, 2.5, 2.5, 1.2, "obs_a");
    core.onFootprints(fp, 15.21);
  }
  recordTick("lidar_drop_cam_only", 15.5);

  // Phase 7: Clock jump backward -> reset
  recordTick("clock_jump_reset", 5.0);

  // Phase 8: Depth-source mode with obstacle + ground carving
  for (int k = 0; k < 2; ++k) {
    const double t = 5.5 + 0.5 * k;
    feedStandardSensorSetup(core, t, 0.0, 0.0);
    auto dfp = makeFootprints();
    dfp.stamp_s = t;
    dfp.stamp_ns = static_cast<int64_t>(std::llround(t * 1e9));
    dfp.is_depth = true;
    dfp.observer_origin = {0.0, 0.0, 11.758};
    appendCluster(dfp, -2.0, 2.0, 1.0, "depth_obs", 1);
    // Ground measurements (class == 5)
    for (int gx = 0; gx < 4; ++gx) {
      for (int r = 0; r < 2; ++r) {
        dfp.points.push_back({1.0 + 0.25 * gx, -1.0, 0.0});
        dfp.point_class.push_back(5);
        dfp.point_instance_id.emplace_back();
      }
    }
    core.onFootprints(dfp, t + 0.01);
    recordTick(k == 0 ? "depth_1" : "depth_2", t + 0.2);
  }

  char hex[17];
  std::snprintf(hex, sizeof(hex), "%016llx", static_cast<unsigned long long>(digest));
  return hex;
}

}  // namespace

TEST(MapAdapterCoreConfig, InvalidParametersRejected)
{
  {
    auto cfg = makeTestConfig();
    cfg.resolution = 0.5;
    cfg.perception_resolution = 0.2;  // non-integer ratio 2.5
    EXPECT_THROW((void)MapAdapterCore(cfg), std::runtime_error);
  }
  {
    auto cfg = makeTestConfig();
    cfg.lidar_min_hits_for_occupied = 1;  // must be >= 2
    EXPECT_THROW((void)MapAdapterCore(cfg), std::invalid_argument);
  }
}

TEST(GroundOdomFreshness, SignedAgeBoundariesDoNotTurnStaleOrFutureIntoFresh)
{
  constexpr double now = 10.0, limit = 0.5, lead = 0.02;
  EXPECT_EQ(groundOdomFreshness(now, now, limit, lead), GroundOdomFreshness::kFresh);
  EXPECT_EQ(groundOdomFreshness(now, now + lead, limit, lead),
    GroundOdomFreshness::kMinorNegativeSkew);
  EXPECT_EQ(groundOdomFreshness(now, now + lead + 1e-9, limit, lead),
    GroundOdomFreshness::kClockAnomaly);
  EXPECT_EQ(groundOdomFreshness(now, now - limit, limit, lead), GroundOdomFreshness::kFresh);
  EXPECT_EQ(groundOdomFreshness(now, now - limit - 1e-9, limit, lead), GroundOdomFreshness::kStale);
  EXPECT_EQ(groundOdomFreshness(now, 0.0, limit, lead), GroundOdomFreshness::kClockAnomaly);
  EXPECT_EQ(groundOdomFreshness(now, NAN, limit, lead), GroundOdomFreshness::kClockAnomaly);
}

TEST(MapAdapterCoreConfig, SelectedSourceIsTheOnlyMapEvidenceWriter)
{
  for (const auto * enabled : {kOverheadSourceId, kGroundNearfieldSourceId}) {
    auto cfg = makeTestConfig();
    cfg.obstacle_sources = {enabled};
    cfg.obstacle_source = "nadir_depth_car_lidar";
    const bool expect_cam = std::string(enabled) == kOverheadSourceId;
    EXPECT_EQ(cfg.resolvedObstacleSourceTag(), expect_cam ? "nadir_depth_only" : "car_lidar_only");
    cfg.obstacle_source = cfg.resolvedObstacleSourceTag();
    MapAdapterCore core(cfg);
    feedStandardSensorSetup(core, 10.0);
    auto fp = makeFootprints();
    fp.stamp_s = 10.0;
    fp.stamp_ns = 10000000000LL;
    fp.is_depth = true;
    appendCluster(fp, 2.5, 2.5, 1.0, "obs");
    core.onFootprints(fp, 10.01);
    core.onLidar(makeLidarScan(10.0, -3.0, 0.0), 10.01);
    const auto out = core.tick(10.05, 10050000000LL);
    const bool camera = cfg.sourceEnabled(kOverheadSourceId);
    const auto mode = camera ? MapSourceMode::kCamOnly : MapSourceMode::kLidarOnly;
    EXPECT_EQ(out.source_status.mode, static_cast<uint8_t>(mode));
    EXPECT_EQ(out.source_status.cam_valid, camera);
    EXPECT_EQ(out.source_status.lidar_valid, !camera);
    for (const uint8_t sources : core.evidenceSources()) {
      EXPECT_EQ(sources & (camera ? 2u : 1u), 0u);
    }
  }
  auto cfg = makeTestConfig();
  for (const auto & selection : std::vector<std::vector<std::string>>{
      {}, {kOverheadSourceId, kOverheadSourceId}, {"unregistered_source"}})
  {
    cfg.obstacle_sources = selection;
    EXPECT_THROW((void)MapAdapterCore(cfg), std::invalid_argument);
  }
}

TEST(MapAdapterCoreConfig, OversizeOrFutureFramesCannotRefreshEitherSource)
{
  auto cfg = makeTestConfig();
  cfg.camera_max_points = 1;
  cfg.lidar_max_points = 1;
  MapAdapterCore core(cfg);
  feedStandardSensorSetup(core, 10.0);
  auto fp = makeFootprints();
  fp.stamp_s = 10.0;
  fp.stamp_ns = 10000000000LL;
  fp.points = {{1.0, 1.0, 0.5}};
  fp.self_occlusion_points = {{0.1, 0.0, 0.0}};
  EXPECT_FALSE(core.onFootprints(fp, 10.01));
  EXPECT_FALSE(core.onLidar(makeLidarScan(10.0, -3.0, 0.0), 10.01));
  fp.self_occlusion_points.clear();
  EXPECT_FALSE(core.onFootprints(fp, 9.99));
  auto scan = makeLidarScan(10.0, -3.0, 0.0, false);
  scan.points.resize(1);
  EXPECT_FALSE(core.onLidar(scan, 9.99));
  const auto out = core.tick(10.05, 10050000000LL);
  EXPECT_FALSE(out.valid);
  EXPECT_EQ(out.source_status.mode, static_cast<uint8_t>(MapSourceMode::kInvalid));
}

TEST(MapAdapterCoreArbitration, LidarOnlyToFullRequiresContiguousCameraRecovery)
{
  MapAdapterCore core(makeTestConfig());

  // Establish LIDAR_ONLY first
  feedStandardSensorSetup(core, 20.0);
  core.onLidar(makeLidarScan(20.0, -3.0, 0.0, true), 20.01);
  auto out = core.tick(20.2, 20200000000LL);
  EXPECT_TRUE(out.valid);
  EXPECT_FALSE(out.source_status.cam_valid);
  EXPECT_TRUE(out.source_status.lidar_valid);
  EXPECT_EQ(out.source_status.mode, static_cast<uint8_t>(MapSourceMode::kLidarOnly));

  // Camera arrives at t=20.4; at t=20.9 (0.5s < 1.0s contiguous) must stay LIDAR_ONLY
  feedStandardSensorSetup(core, 20.4);
  {
    auto fp = makeFootprints();
    fp.stamp_s = 20.4;
    fp.stamp_ns = 20400000000LL;
    appendCluster(fp, 2.5, 2.5, 1.0, "obs1");
    core.onFootprints(fp, 20.41);
    core.onLidar(makeLidarScan(20.4, -3.0, 0.0, true), 20.41);
  }
  feedStandardSensorSetup(core, 20.8);
  core.onLidar(makeLidarScan(20.8, -3.0, 0.0, true), 20.81);
  out = core.tick(20.9, 20900000000LL);
  EXPECT_TRUE(out.source_status.cam_valid);
  EXPECT_TRUE(out.source_status.lidar_valid);
  EXPECT_EQ(out.source_status.mode, static_cast<uint8_t>(MapSourceMode::kLidarOnly));

  // Camera stays fresh past 1.0s contiguous (20.41 -> 21.5) -> promotes to FULL
  feedStandardSensorSetup(core, 21.3);
  {
    auto fp = makeFootprints();
    fp.stamp_s = 21.3;
    fp.stamp_ns = 21300000000LL;
    appendCluster(fp, 2.5, 2.5, 1.0, "obs1");
    core.onFootprints(fp, 21.31);
    core.onLidar(makeLidarScan(21.3, -3.0, 0.0, true), 21.31);
  }
  out = core.tick(21.5, 21500000000LL);
  EXPECT_EQ(out.source_status.mode, static_cast<uint8_t>(MapSourceMode::kFull));

  // Both drop -> INVALID and valid=false
  out = core.tick(23.0, 23000000000LL);
  EXPECT_EQ(out.source_status.mode, static_cast<uint8_t>(MapSourceMode::kInvalid));
  EXPECT_FALSE(out.valid);
}

TEST(MapAdapterCoreDropout, LidarFreeCellPausedOnTimeoutAndRestoredWithinHoldWindow)
{
  MapAdapterCore core(makeTestConfig());

  // Feed LiDAR scan with ground returns along +x (clearing cells around (2.0, 0.0))
  feedStandardSensorSetup(core, 10.0);
  core.onLidar(makeLidarScan(10.0, -4.0, 0.0, true), 10.01);
  auto out = core.tick(10.2, 10200000000LL);
  EXPECT_EQ(out.source_status.mode, static_cast<uint8_t>(MapSourceMode::kLidarOnly));
  const size_t free_probe = fineIdx(core, 2.1, 0.0);
  ASSERT_LT(free_probe, core.evidenceData().size());
  EXPECT_EQ(core.evidenceData()[free_probe], 0) << "LiDAR ground ray should carve free cell";

  // LiDAR times out (> 0.5s): free cell paused from fusion (-> -1 unknown)
  out = core.tick(11.0, 11000000000LL);
  EXPECT_FALSE(out.source_status.lidar_valid);
  EXPECT_EQ(core.evidenceData()[free_probe], -1) << "Stale LiDAR must pause free-cell fusion";

  // LiDAR resumes within 15s hold window with a scan that does NOT re-clear (2.1, 0.0)
  feedStandardSensorSetup(core, 15.0);
  core.onLidar(makeLidarScan(15.0, -4.0, 0.0, false), 15.01);
  out = core.tick(15.2, 15200000000LL);
  EXPECT_TRUE(out.source_status.lidar_valid);
  EXPECT_EQ(core.evidenceData()[free_probe], 0) << "Held LiDAR free cell should restore within 15s";

  // After > 15s from original clear at t=10.0 (t=26.0), held free cell expires
  feedStandardSensorSetup(core, 25.8);
  core.onLidar(makeLidarScan(25.8, -4.0, 0.0, false), 25.81);
  out = core.tick(26.0, 26000000000LL);
  EXPECT_EQ(core.evidenceData()[free_probe], -1) << "LiDAR free cell must expire after 15s";
}

TEST(MapAdapterCoreOcclusion, SelfFootprintRejectsOutOfBodyAndPendingExternalVetoesRefresh)
{
  MapAdapterCore core(makeTestConfig());
  // Establish initial evidence & ground_base_fine_ via one footprint + tick
  feedStandardSensorSetup(core, 10.0, 0.0, 0.0);
  {
    auto init_fp = makeFootprints();
    init_fp.stamp_s = 10.0;
    init_fp.stamp_ns = 10000000000LL;
    init_fp.self_occlusion_points.push_back({0.0, 0.0, 0.3});
    core.onFootprints(init_fp, 10.01);
  }
  core.tick(10.1, 10100000000LL);

  // Feed self-occlusion points: one inside car footprint (0.1, 0.0), one outside (2.0, 2.0)
  feedStandardSensorSetup(core, 10.2, 0.0, 0.0);
  auto fp = makeFootprints();
  fp.stamp_s = 10.2;
  fp.stamp_ns = 10200000000LL;
  fp.self_occlusion_points.push_back({0.1, 0.0, 0.3});
  fp.self_occlusion_points.push_back({2.0, 2.0, 0.3});  // outside car body -> rejected
  const bool refreshed = core.onFootprints(fp, 10.21);
  EXPECT_TRUE(refreshed);
  EXPECT_GE(core.selfRejected(), 1) << "Out-of-body self point must be rejected";
  const size_t before_veto = core.groundSnapshot().coarse_indices.size();
  EXPECT_GT(before_veto, 0u);

  // Between-tick external obstacle candidate right at car body vetoes ground_snapshot cells
  feedStandardSensorSetup(core, 10.4, 0.0, 0.0);
  auto fp_ext = makeFootprints();
  fp_ext.stamp_s = 10.4;
  fp_ext.stamp_ns = 10400000000LL;
  appendCluster(fp_ext, 0.0, 0.0, 1.0, "intruder");
  core.onFootprints(fp_ext, 10.41);
  const auto & snapshot = core.groundSnapshot();
  ASSERT_FALSE(snapshot.external_candidates.empty());
  const auto & g = core.planningGrid();
  agc_ground::GroundCostmap costmap({0.6, 1.0}, 3.0);
  costmap.update(g.width, g.height, g.resolution, g.data);
  EXPECT_LT(static_cast<size_t>(std::count_if(
      snapshot.coarse_indices.begin(), snapshot.coarse_indices.end(), [&](uint32_t index) {
        return costmap.permitsSelfOcclusion(index, snapshot.external_candidates);
      })), before_veto);
}

TEST(MapAdapterCoreDepthMode, GroundCarvingAndMeasuredInstanceAnnotation)
{
  MapAdapterCore core(makeTestConfig());
  // Center obstacle cluster directly on fine cell center (-1.875, 2.125)
  const double ox = -1.875;
  const double oy = 2.125;
  for (int k = 0; k < 3; ++k) {
    const double t = 10.0 + 0.5 * k;
    feedStandardSensorSetup(core, t, 0.0, 0.0);
    auto dfp = makeFootprints();
    dfp.stamp_s = t;
    dfp.stamp_ns = static_cast<int64_t>(std::llround(t * 1e9));
    dfp.is_depth = true;
    dfp.observer_origin = {0.0, 0.0, 11.758};
    appendCluster(dfp, ox, oy, 1.0, "depth_obs", 1);
    for (int r = 0; r < 3; ++r) {
      dfp.points.push_back({1.5, -1.5, 0.0});
      dfp.point_class.push_back(5);
      dfp.point_instance_id.emplace_back();
    }
    core.onFootprints(dfp, t + 0.01);
    core.tick(t + 0.2, static_cast<int64_t>(std::llround((t + 0.2) * 1e9)));
  }
  const size_t ground_cell = fineIdx(core, 1.5, -1.5);
  const size_t obs_cell = fineIdx(core, ox, oy);
  ASSERT_LT(ground_cell, core.evidenceData().size());
  ASSERT_LT(obs_cell, core.evidenceData().size());
  EXPECT_EQ(core.evidenceData()[ground_cell], 0) << "Depth ground measurements must carve free";
  EXPECT_EQ(core.evidenceData()[obs_cell], 100) << "Depth obstacle must confirm occupied";
  EXPECT_GE(core.instanceTracker().confirmedCount(), 1u);
  EXPECT_GE(core.cellMeta().source_instance_id[obs_cell], 0);
  EXPECT_EQ(core.cellMeta().source_instance_id[ground_cell], -1);
}

TEST(MapAdapterCoreClockJump, BackwardClockJumpClearsEvidenceAndInstances)
{
  MapAdapterCore core(makeTestConfig());
  for (int k = 0; k < 2; ++k) {
    const double t = 10.0 + 0.5 * k;
    feedStandardSensorSetup(core, t);
    auto fp = makeFootprints();
    fp.stamp_s = t;
    fp.stamp_ns = static_cast<int64_t>(std::llround(t * 1e9));
    appendCluster(fp, 2.0, 2.0, 1.0, "obs_reset");
    core.onFootprints(fp, t + 0.01);
    core.tick(t + 0.2, static_cast<int64_t>(std::llround((t + 0.2) * 1e9)));
  }
  EXPECT_GT(core.planningGrid().occupied, 0);

  // Clock jumps backward to 5.0
  const auto out = core.tick(5.0, 5000000000LL);
  EXPECT_TRUE(out.clock_moved_backward);
  EXPECT_FALSE(out.valid);
  EXPECT_EQ(core.planningGrid().occupied, 0);
  EXPECT_TRUE(core.evidenceData().empty());
  EXPECT_TRUE(core.instanceTracker().instances().empty());
}

TEST(PerceptionGoldenBaseline, FixedSeedSequenceDeterministicAndMatchesManifest)
{
  std::vector<std::string> rows1, rows2;
  const std::string d1 = runFixedSeedPerceptionSequence(&rows1);
  const std::string d2 = runFixedSeedPerceptionSequence(&rows2);
  ASSERT_EQ(rows1.size(), rows2.size());
  EXPECT_EQ(d1, d2) << "MapAdapterCore fixed-seed replay must be bit-deterministic";

  std::ifstream in(goldenPath("map_adapter_golden_baseline.json"));
  ASSERT_TRUE(in.good()) << "missing map_adapter_golden_baseline.json";
  const std::string manifest((std::istreambuf_iterator<char>(in)),
                             std::istreambuf_iterator<char>());
  const std::string key = "\"sequence_digest\": \"";
  const auto p = manifest.find(key);
  ASSERT_NE(p, std::string::npos);
  const auto e = manifest.find('"', p + key.size());
  ASSERT_NE(e, std::string::npos);
  const std::string expected_digest = manifest.substr(p + key.size(), e - (p + key.size()));
  if (d1 != expected_digest) {
    std::ostringstream oss;
    for (const auto & r : rows1) {oss << "\n  " << r;}
    EXPECT_EQ(d1, expected_digest) << "Perception golden baseline drifted:" << oss.str();
  }
}

TEST(MapAdapterCoreDiagnostics, OnDemandCellMetaPreservesPlanningGrid)
{
  MapAdapterCore eager(makeTestConfig());
  MapAdapterCore lazy(makeTestConfig());
  for (int k = 0; k < 2; ++k) {
    const double t = 10.0 + 0.5 * k;
    feedStandardSensorSetup(eager, t);
    feedStandardSensorSetup(lazy, t);
    auto fp = makeFootprints();
    fp.stamp_s = t;
    fp.stamp_ns = static_cast<int64_t>(std::llround(t * 1e9));
    appendCluster(fp, 2.0, 2.0, 1.0, "obs_diag");
    eager.onFootprints(fp, t + 0.01);
    lazy.onFootprints(fp, t + 0.01);
    const auto out_eager = eager.tick(t + 0.2, static_cast<int64_t>(std::llround((t + 0.2) * 1e9)), true, true);
    const auto out_lazy = lazy.tick(t + 0.2, static_cast<int64_t>(std::llround((t + 0.2) * 1e9)), true, false);
    EXPECT_TRUE(out_eager.has_cell_meta);
    EXPECT_FALSE(out_lazy.has_cell_meta);
    EXPECT_EQ(out_eager.valid, out_lazy.valid);
    EXPECT_EQ(out_eager.source_status.mode, out_lazy.source_status.mode);
    EXPECT_EQ(eager.planningGrid().data, lazy.planningGrid().data);
    EXPECT_EQ(eager.planningGrid().hash, lazy.planningGrid().hash);
  }
}

// 复现 743021-cam_only：相机短时静默（5–30 s）期间对外自由格仍按 -1 保守遮蔽，
// 但不得销毁 log-odds 历史，避免相机恢复后障碍几何阴影中已验证的静态自由格永久锁死。
TEST(MapAdapterCore, CameraFreeEvidenceMasksBetween5And30sAndRestoresOnRecovery)
{
  auto cfg = makeTestConfig();
  cfg.obstacle_sources = {"nadir_projection"};
  cfg.carve_enabled = true;
  cfg.self_filter_enabled = false;
  MapAdapterCore core(cfg);

  const double t0 = 10.0;
  feedStandardSensorSetup(core, t0);
  auto fp = makeFootprints();
  fp.stamp_s = t0;
  fp.stamp_ns = static_cast<int64_t>(std::llround(t0 * 1e9));
  core.onFootprints(fp, t0 + 0.01);
  core.tick(t0 + 0.2, static_cast<int64_t>(std::llround((t0 + 0.2) * 1e9)));
  const size_t free_before = static_cast<size_t>(std::count(
    core.planningGrid().data.begin(), core.planningGrid().data.end(), int8_t{0}));
  ASSERT_GT(free_before, 0u);

  // 静默 6.0 s（> 5.0 s 且 <= 30.0 s）：对外全部遮蔽为未知（fail-closed）
  const double t_drop = t0 + 6.0;
  const auto out_drop = core.tick(t_drop, static_cast<int64_t>(std::llround(t_drop * 1e9)));
  EXPECT_FALSE(out_drop.valid);
  EXPECT_EQ(std::count(
    core.planningGrid().data.begin(), core.planningGrid().data.end(), int8_t{0}), 0);

  // 静默 7.0 s 后相机恢复（视野偏离地图外，本帧自身不雕刻地图内格）：先前已验证的自由格应立即恢复
  const double t_rec = t0 + 7.0;
  auto fp_rec = makeFootprints();
  fp_rec.stamp_s = t_rec;
  fp_rec.stamp_ns = static_cast<int64_t>(std::llround(t_rec * 1e9));
  fp_rec.camera_pose.body_pos = {1000.0, 1000.0, 11.758};
  core.onFootprints(fp_rec, t_rec + 0.01);
  const auto out_rec = core.tick(
    t_rec + 0.2, static_cast<int64_t>(std::llround((t_rec + 0.2) * 1e9)));
  EXPECT_TRUE(out_rec.valid);
  const size_t free_after = static_cast<size_t>(std::count(
    core.planningGrid().data.begin(), core.planningGrid().data.end(), int8_t{0}));
  EXPECT_EQ(free_after, free_before);

  // 静默超过 30.0 s：彻底遗忘，不再恢复
  const double t_exp = t_rec + 31.0;
  core.tick(t_exp, static_cast<int64_t>(std::llround(t_exp * 1e9)));
  auto fp_late = fp_rec;
  fp_late.stamp_s = t_exp + 0.5;
  fp_late.stamp_ns = static_cast<int64_t>(std::llround((t_exp + 0.5) * 1e9));
  core.onFootprints(fp_late, t_exp + 0.51);
  core.tick(t_exp + 0.6, static_cast<int64_t>(std::llround((t_exp + 0.6) * 1e9)));
  EXPECT_EQ(std::count(
    core.planningGrid().data.begin(), core.planningGrid().data.end(), int8_t{0}), 0);
}
