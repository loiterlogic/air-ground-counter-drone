#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <vector>

#include "agc_perception/nadir_projection_core.hpp"

namespace
{

agc_perception::Quat quatFromRpy(double roll, double pitch, double yaw)
{
  const double cr = std::cos(roll * 0.5), sr = std::sin(roll * 0.5);
  const double cp = std::cos(pitch * 0.5), sp = std::sin(pitch * 0.5);
  const double cy = std::cos(yaw * 0.5), sy = std::sin(yaw * 0.5);
  return agc_perception::normalizeQuat({
    sr * cp * cy - cr * sp * sy,
    cr * sp * cy + sr * cp * sy,
    cr * cp * sy - sr * sp * cy,
    cr * cp * cy + sr * sp * sy});
}

}  // namespace

TEST(EpisodeNoise, DepthOrdinalsRestartAndIgnoreDuplicateOrOutOfOrderStamps)
{
  agc_perception::DepthFrameSequence frames;
  const auto first = frames.accept(10'123'456'789LL);
  ASSERT_EQ(first, 0u);
  EXPECT_FALSE(frames.accept(10'123'456'789LL));
  EXPECT_FALSE(frames.accept(10'123'456'788LL));
  const auto second = frames.accept(10'223'456'789LL);
  ASSERT_EQ(second, 1u);
  const auto seed = agc_perception::makeFrameNoiseSeed(7, 3, *second);
  EXPECT_NE(seed, agc_perception::makeFrameNoiseSeed(7, 3, *first));
  EXPECT_NE(seed, agc_perception::makeFrameNoiseSeed(7, 4, *second));
  EXPECT_NE(seed, agc_perception::makeFrameNoiseSeed(8, 3, *second));

  frames.reset();  // Same ordinal after a clock rollback, at a different exposure phase.
  EXPECT_EQ(frames.accept(1'019'000'000LL), first);
  const auto replay = frames.accept(1'125'000'002LL);
  ASSERT_EQ(replay, second);
  EXPECT_EQ(seed, agc_perception::makeFrameNoiseSeed(7, 3, *replay));
}

TEST(NadirProjectionCore, SameDepthOrdinalProducesIdenticalNoiseDespiteExposureJitter)
{
  const cv::Mat raw(96, 96, CV_32FC1, cv::Scalar(4.0f));
  const agc_perception::CamIntrinsics k{50.0, 50.0, 47.5, 47.5};
  const agc_perception::CamPose pose{{0.0, 0.0, 4.0}, {0.0, 0.0, 0.0, 1.0}};
  agc_perception::NadirProjectionConfig cfg;
  cfg.epoch_id = 3;
  cfg.depth_noise_seed = 7;
  const auto sample = [&](int32_t sec, uint32_t nsec, uint64_t ordinal) {
      agc_perception::NadirProjectionScratch scratch;
      agc_perception::NadirCarHoldState hold;
      const auto result = agc_perception::processNadirDepthFrame(
        raw, sec, nsec, ordinal, k, pose, false, {}, std::nullopt, 0.35, cfg, hold, scratch);
      EXPECT_TRUE(result.ok);
      return result.ground.height_at_camera;
    };
  const auto noise = sample(10, 223'456'789u, 1);
  EXPECT_EQ(noise, sample(1, 125'000'002u, 1));
  EXPECT_NE(noise, sample(1, 125'000'002u, 2));
}

TEST(NadirProjectionCore, HoldsRegistrationAcrossDepthFramesAndExpires)
{
  using namespace agc_perception;
  const cv::Mat raw(96, 96, CV_32FC1, cv::Scalar(4.0f));
  const CamIntrinsics intrinsics{50.0, 50.0, 47.5, 47.5};
  const CamPose camera{{0.0, 0.0, 4.0}, {0.0, 0.0, 0.0, 1.0}};
  const CamPose car{{0.0, 0.0, 0.15}, {0.0, 0.0, 0.0, 1.0}};
  NadirProjectionConfig cfg;
  cfg.depth_noise_base_m = cfg.depth_noise_ratio = 0.0;
  NadirCarHoldState hold;
  hold.last_depth_stamp_s = hold.last_car_registration_s = hold.last_full_registration_s = 10.0;
  hold.last_car_offset_world = hold.last_full_offset_world = Vec3{-0.20, 0.07, 0.0};
  NadirProjectionScratch scratch;
  const auto sample = [&](int seconds, uint32_t nanoseconds, bool have_car) {
      return processNadirDepthFrame(raw, seconds, nanoseconds, nanoseconds, intrinsics, camera,
        have_car, car, std::nullopt, 0.35, cfg, hold, scratch);
    };

  const auto next = sample(10, 168'000'000, true);
  ASSERT_TRUE(next.ok);
  EXPECT_TRUE(next.registration_held);
  EXPECT_NEAR(next.observer.x, 0.20, 1e-6);
  EXPECT_FALSE(sample(10, 332'000'000, false).registration_held);
  EXPECT_TRUE(sample(10, 500'000'000, true).registration_held);
  EXPECT_FALSE(sample(10, 552'000'000, true).registration_held);
  EXPECT_FALSE(sample(9, 900'000'000, true).registration_held);
  EXPECT_FALSE(hold.last_car_offset_world);
  EXPECT_FALSE(hold.last_full_offset_world);
}

TEST(EpisodeNoise, TargetStreamRestartsForTheSameEpoch)
{
  std::mt19937 running, cold, different;
  constexpr auto seed = 0x100000007ULL;
  agc_perception::reseedTargetNoise(running, seed, 3);
  running.discard(137);
  agc_perception::reseedTargetNoise(running, seed, 3);
  agc_perception::reseedTargetNoise(cold, seed, 3);
  agc_perception::reseedTargetNoise(different, seed, 4);
  EXPECT_EQ(running, cold);
  EXPECT_NE(running, different);
  agc_perception::reseedTargetNoise(different, 7, 3);
  EXPECT_NE(running, different);
}

TEST(NadirProjectionCore, FastProjectorMatchesPixelDepthToWorld)
{
  const agc_perception::CamIntrinsics k{268.6, 268.6, 575.5, 575.5};
  const agc_perception::CamPose pose{
    {3.5, -2.1, 14.2},
    quatFromRpy(0.06, -0.09, 1.23)};
  const auto r_body = agc_perception::quatToMat3(pose.body_q);
  const auto cam_origin = agc_perception::cameraWorldOrigin(pose);
  const auto fast = agc_perception::FastCameraProjector::make(k, r_body, cam_origin);

  for (int v : {0, 137, 576, 999, 1151}) {
    for (int u : {0, 211, 576, 888, 1151}) {
      for (double d : {2.5, 11.4, 14.0, 24.8}) {
        agc_perception::Vec3 ref;
        ASSERT_TRUE(agc_perception::pixelDepthToWorld(k, u, v, d, pose, ref));
        const agc_perception::Vec3 got = fast.project(u, v, d);
        EXPECT_NEAR(got.x, ref.x, 1e-11);
        EXPECT_NEAR(got.y, ref.y, 1e-11);
        EXPECT_NEAR(got.z, ref.z, 1e-11);
      }
    }
  }
}

TEST(NadirProjectionCore, FrameUncertaintyMatchesPerPointReference)
{
  const agc_perception::CamIntrinsics k{268.6, 268.6, 575.5, 575.5};
  const agc_perception::CamPose pose{
    {-1.2, 4.8, 13.9},
    quatFromRpy(-0.04, 0.07, -0.85)};
  const auto unc = agc_perception::FramePointUncertainty::make(k, pose);
  ASSERT_TRUE(unc.valid);

  for (int v : {10, 320, 576, 1100}) {
    for (int u : {15, 410, 576, 1120}) {
      const double d = 12.6;
      const double sigma_d = 0.01 + 0.005 * d;
      const auto ref_cov = agc_perception::pointCovariance(k, u, v, d, pose, sigma_d);
      const double ref_cos = agc_perception::viewCosine(k, u, v, d, pose);
      agc_perception::Cov2 got_cov;
      double got_cos = 0.0;
      unc.evaluate(u, v, d, sigma_d, got_cov, got_cos);
      EXPECT_NEAR(got_cov.xx, ref_cov.xx, 1e-12);
      EXPECT_NEAR(got_cov.xy, ref_cov.xy, 1e-12);
      EXPECT_NEAR(got_cov.yy, ref_cov.yy, 1e-12);
      EXPECT_NEAR(got_cos, ref_cos, 1e-12);
    }
  }
}

TEST(NadirProjectionCore, CarPixelRoiIsConservativeSuperset)
{
  const int w = 1152, h = 1152;
  const agc_perception::CamIntrinsics k{268.6, 268.6, 575.5, 575.5};
  const agc_perception::CamPose pose{
    {0.0, 0.0, 14.0},
    quatFromRpy(0.05, -0.04, 0.7)};
  const auto r_body = agc_perception::quatToMat3(pose.body_q);
  const auto cam = agc_perception::cameraWorldOrigin(pose);
  const auto proj = agc_perception::FastCameraProjector::make(k, r_body, cam);
  const agc_perception::Vec3 car_pos{4.2, -3.1, 0.2};
  const double radius = 1.9;

  const auto roi = agc_perception::projectSphereToPixelRoi(car_pos, radius, cam, r_body, k, w, h);
  ASSERT_FALSE(roi.empty());
  const int roi_pixels = (roi.u1 - roi.u0 + 1) * (roi.v1 - roi.v0 + 1);
  EXPECT_LT(roi_pixels, w * h / 20) << "car ROI should be a tiny fraction of 1152^2 frame";

  // Verify no pixel outside the ROI projects within radius of car_pos on the ground plane.
  for (int v = 0; v < h; v += 4) {
    for (int u = 0; u < w; u += 4) {
      if (u >= roi.u0 && u <= roi.u1 && v >= roi.v0 && v <= roi.v1) {continue;}
      const auto p = proj.project(u, v, 13.7);
      const double dist = std::hypot(p.x - car_pos.x, p.y - car_pos.y, p.z - car_pos.z);
      EXPECT_GT(dist, radius - 1e-6) << "missed sphere pixel (" << u << "," << v << ")";
    }
  }
}

TEST(NadirProjectionCore, Dense1152FrameCompactsAndMeetsRealTimeBudget)
{
  constexpr int kN = 1152;
  const agc_perception::CamIntrinsics k{268.6, 268.6, 575.5, 575.5};
  const agc_perception::CamPose pose{{0.0, 0.0, 13.758}, {0.0, 0.0, 0.0, 1.0}};
  const agc_perception::CamPose car{{1.0, 1.0, 0.15}, {0.0, 0.0, 0.0, 1.0}};

  // Construct a synthetic 1152x1152 dense obstacle depth image (~25 obstacles + ground).
  cv::Mat raw(kN, kN, CV_32FC1, cv::Scalar(13.758f));
  for (int r = 0; r < 5; ++r) {
    for (int c = 0; c < 5; ++c) {
      const int v0 = 120 + r * 190;
      const int u0 = 120 + c * 190;
      cv::Rect rect(u0, v0, 64, 64);
      raw(rect).setTo(11.758f);  // 2.0 m tall obstacle
    }
  }

  agc_perception::NadirProjectionConfig cfg;
  cfg.car_visual_boxes = {{{-0.5, -0.28, -0.03}, {0.5, 0.28, 0.25}}};
  cfg.car_visual_bounds = {{-0.5, -0.28, -0.03}, {0.5, 0.28, 0.25}};
  cfg.car_visual_radius = 0.65;
  cfg.footprint_cell_size_m = 0.25;
  cfg.max_ground_points_per_cell = 2;

  agc_perception::NadirCarHoldState hold;
  agc_perception::NadirProjectionScratch scratch;

  // Warmup frame to allocate scratch buffers once.
  auto warm = agc_perception::processNadirDepthFrame(
    raw, 10, 0u, 0u, k, pose, true, car, std::nullopt, 0.35, cfg, hold, scratch);
  ASSERT_TRUE(warm.ok);
  EXPECT_GE(warm.obbs.size(), 20u);

  std::vector<double> wall_ms;
  size_t last_total_pts = 0;
  for (int f = 1; f <= 8; ++f) {
    const auto t0 = std::chrono::steady_clock::now();
    auto res = agc_perception::processNadirDepthFrame(
      raw, 10, static_cast<uint32_t>(f * 100000000u), static_cast<uint64_t>(f),
      k, pose, true, car, std::nullopt, 0.35, cfg, hold, scratch);
    ASSERT_TRUE(res.ok);
    agc_perception::selectObstacleFootprintIndices(
      res.comp_points, res.observer, res.cam_h_m, k, res.max_publish_radius_m, cfg, scratch);
    const double dt_ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - t0).count();
    wall_ms.push_back(dt_ms);
    last_total_pts =
      scratch.selected_obstacle_indices.size() +
      scratch.free_points.size() +
      scratch.occluded_points.size();
  }
  std::sort(wall_ms.begin(), wall_ms.end());
  const double median_ms = wall_ms[wall_ms.size() / 2];
  // Baseline unoptimized 1152^2 frame was ~133-151 ms and ~363k points.
  EXPECT_LT(median_ms, 60.0) << "1152^2 frame median=" << median_ms << " ms";
  EXPECT_LT(last_total_pts, 110000u)
    << "compacted footprint points should stay well below uncompacted ~360k";
  EXPECT_GT(scratch.selected_obstacle_indices.size(), 5000u);
  EXPECT_GT(scratch.free_points.size(), 10000u);
}
