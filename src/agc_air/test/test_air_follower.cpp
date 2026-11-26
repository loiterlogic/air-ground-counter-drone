// test_air_follower —— 空中目标跟随抽象、注册表与径向站距算法单测（ADR-0031）。

#include <algorithm>
#include <cmath>
#include <gtest/gtest.h>

#include "agc_air/follower_interface.hpp"

using agc_air::AirFollowerRegistry;
using agc_air::FollowerConfig;
using agc_air::FollowerInput;
using agc_air::IAirFollower;
using agc_air::ScopedAirFollowerRegistration;
using agc_air::Vector3;
using agc_air::createAirFollower;
using agc_air::kDefaultAirFollowerId;
using agc_air::registeredAirFollowers;

TEST(AirFollowerInterface, RegistryListsAndCreatesDefault)
{
  const auto names = registeredAirFollowers();
  EXPECT_NE(std::find(names.begin(), names.end(), kDefaultAirFollowerId), names.end());
  auto f = createAirFollower();
  ASSERT_NE(f, nullptr);
  EXPECT_EQ(f->name(), kDefaultAirFollowerId);
  auto f_empty = createAirFollower("");
  ASSERT_NE(f_empty, nullptr);
  EXPECT_EQ(f_empty->name(), kDefaultAirFollowerId);
}

TEST(AirFollowerInterface, RegistryRejectsUnknownAlgorithm)
{
  EXPECT_THROW(createAirFollower("unknown_air_follower"), std::invalid_argument);
}

TEST(AirFollowerInterface, RadialStandoffApproachesWithinStepAndZeroVerticalVel)
{
  auto f = createAirFollower(kDefaultAirFollowerId);
  FollowerInput inp;
  inp.drone_pos = Vector3(0.0, 0.0, 12.0);
  inp.target_pos = Vector3(20.0, 0.0, 14.0);
  inp.config.safe_min = 8.0;
  inp.config.safe_max = 11.2;
  inp.config.height_m = 12.0;
  inp.config.hysteresis_m = 1.0;
  inp.config.max_step_m = 0.1;
  inp.config.rate_hz = 20.0;

  const auto ref = f->compute(inp);
  EXPECT_NEAR(ref.pos.x(), 0.1, 1e-6);
  EXPECT_NEAR(ref.pos.y(), 0.0, 1e-6);
  EXPECT_NEAR(ref.pos.z(), 12.0, 1e-6);
  EXPECT_NEAR(ref.vel.x(), 2.0, 1e-6);
  EXPECT_NEAR(ref.vel.y(), 0.0, 1e-6);
  EXPECT_NEAR(ref.vel.z(), 0.0, 1e-9);
}

TEST(AirFollowerInterface, ValidateConfigRejectsInvalidBand)
{
  auto f = createAirFollower(kDefaultAirFollowerId);
  FollowerConfig bad;
  bad.safe_min = 12.0;
  bad.safe_max = 8.0;
  EXPECT_FALSE(f->validateConfig(bad).empty());
}

TEST(AirFollowerInterface, GroundCueTurnsApproachWithoutChangingStepMagnitude)
{
  auto f = createAirFollower();
  FollowerInput inp;
  inp.ground_position = Vector3(0.0, 10.0, 0.0);
  for (const double range : {20.0, 11.25}) {
    inp.drone_pos.x() = range;
    auto independent = inp;
    independent.ground_position.reset();
    const auto shared = f->compute(inp);
    const auto radial = f->compute(independent);
    EXPECT_GT(shared.vel.y(), 0.0);
    EXPECT_LT(shared.vel.x(), 0.0);
    EXPECT_NEAR(shared.vel.norm(), radial.vel.norm(), 1e-9);
    EXPECT_NEAR(shared.pos.z(), radial.pos.z(), 1e-9);
  }
  for (const double range : {10.0, 6.0}) {
    inp.drone_pos.x() = range;
    auto independent = inp;
    independent.ground_position.reset();
    EXPECT_TRUE(f->compute(inp).pos.isApprox(f->compute(independent).pos));
  }
}

TEST(AirFollowerInterface, ScopedRegistrationSupportsCustomFollowerAndCleanup)
{
  class MockFollower final : public IAirFollower
  {
  public:
    std::string name() const override {return "mock_air_follower";}
    agc_control::Reference compute(const FollowerInput & inp) override
    {
      agc_control::Reference ref;
      ref.pos = Vector3(inp.target_pos.x() - 9.0, inp.target_pos.y(), inp.config.height_m);
      return ref;
    }
  };

  {
    ScopedAirFollowerRegistration guard(
      "mock_air_follower",
      []() -> IAirFollower::Ptr {return std::make_unique<MockFollower>();});
    auto f = createAirFollower("mock_air_follower");
    ASSERT_NE(f, nullptr);
    EXPECT_EQ(f->name(), "mock_air_follower");
    FollowerInput inp;
    inp.target_pos = Vector3(15.0, 2.0, 10.0);
    inp.config.height_m = 12.0;
    const auto ref = f->compute(inp);
    EXPECT_NEAR(ref.pos.x(), 6.0, 1e-9);
    EXPECT_NEAR(ref.pos.y(), 2.0, 1e-9);
    EXPECT_NEAR(ref.pos.z(), 12.0, 1e-9);
  }
  EXPECT_THROW(createAirFollower("mock_air_follower"), std::invalid_argument);
}
