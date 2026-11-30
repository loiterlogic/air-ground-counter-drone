#pragma once

#include <cstddef>
#include <cstdint>
#include <Eigen/Core>
#include <nav_msgs/msg/odometry.hpp>

namespace agc_air
{

struct AirBackendStatus
{
  bool fresh{false};
  bool preflight_pass{false};
  bool ekf_valid{false};
  bool armed{false};
  bool offboard{false};
  bool failsafe{false};

  bool canStream() const {return fresh && !failsafe;}
  bool preflightReady() const {return canStream() && preflight_pass && ekf_valid;}
  bool canControl() const {return canStream() && ekf_valid && armed && offboard;}
};

struct OutputDiagnostics
{
  std::size_t writers{0};
  double rate_hz{0.0};
};

class IAirActuatorBackend
{
public:
  virtual ~IAirActuatorBackend() = default;
  virtual void configure() = 0;
  virtual void activate() = 0;
  virtual void deactivate() = 0;
  virtual void onClockJump() = 0;

  virtual bool odomValid() const = 0;
  virtual const nav_msgs::msg::Odometry & odom() const = 0;
  virtual AirBackendStatus status() const = 0;
  virtual void arm() = 0;
  virtual void enterOffboard() = 0;
  virtual void publishSetpoint(
    const Eigen::Vector3d & position, const Eigen::Vector3d & velocity,
    const Eigen::Vector3d & acceleration, double yaw) = 0;
  virtual OutputDiagnostics outputDiagnostics() const {return {};}
};

// Delay the first attempt until the stream is warm and its gates are ready, then time
// retries from actual attempts. Becoming ready off-phase must not add a retry interval.
class CommandRetry
{
public:
  bool due(std::uint64_t tick, std::uint64_t first_tick, std::uint64_t interval)
  {
    if (tick < first_tick || (attempted_ && tick - last_tick_ < interval)) {return false;}
    attempted_ = true;
    last_tick_ = tick;
    return true;
  }

private:
  bool attempted_{false};
  std::uint64_t last_tick_{0};
};

}  // namespace agc_air
