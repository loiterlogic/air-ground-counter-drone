// test_trajectory_plugins.cpp —— 轨迹生成器插件测试
//
// 重点复核：周期轨迹全程恒速、无切向加减速。

#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>

#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>

#include "agc_control/param_reader.hpp"

#include "agc_control/trajectory_generators.hpp"

using agc_control::CircularTrajectory;
using agc_control::HoverTrajectory;
using agc_control::State;

class TrajectoryPluginsTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
      owned_ = true;
    }
    node_ = std::make_shared<rclcpp::Node>("test_trajectory_plugins");
    reader_ = std::make_shared<agc_control::NodeParamReader>(
      node_->get_node_parameters_interface(), "test");
  }
  void TearDown() override
  {
    node_.reset();
    if (owned_ && rclcpp::ok()) {rclcpp::shutdown();}
  }

  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<agc_control::NodeParamReader> reader_;
  bool owned_{false};
};

TEST_F(TrajectoryPluginsTest, CircularIsConstantSpeed)
{
  CircularTrajectory traj;
  traj.configure(*reader_);
  State s;
  traj.reset(s);

  const double period = traj.period();
  EXPECT_NEAR(period, 2.0 * M_PI * 10.0 / 2.0, 1e-3);  // 2πr / v
  double max_dev = 0.0;
  for (double t = 0.0; t < period; t += 0.002) {
    max_dev = std::max(max_dev, std::abs(traj.sample(t).vel.norm() - 2.0));
  }
  EXPECT_LT(max_dev, 1e-3);
}

TEST_F(TrajectoryPluginsTest, ParameterReaderRejectsOutOfRangeInteger)
{
  node_->declare_parameter("test.oversize", std::numeric_limits<std::int64_t>::max());
  EXPECT_THROW(reader_->getInt("oversize", 16), std::out_of_range);
  EXPECT_EQ(reader_->getInt("samples", 16), 16);
}

TEST_F(TrajectoryPluginsTest, HoverHoldsStart)
{
  HoverTrajectory traj;
  traj.configure(*reader_);
  State s;
  s.pos = Eigen::Vector3d(3.0, -4.0, 2.5);
  traj.reset(s);
  const auto r = traj.sample(123.0);
  EXPECT_TRUE(r.pos.isApprox(s.pos));
  EXPECT_TRUE(r.vel.isZero());
}
