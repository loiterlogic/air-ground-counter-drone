// follower_interface —— 空中目标跟随参考生成抽象与按名注册表（ADR-0031 / ADR-0020）。
// 纯 C++ 无 ROS 依赖，供 standoff_follower 宿主节点与离线单测共用。

#ifndef AGC_AIR__FOLLOWER_INTERFACE_HPP_
#define AGC_AIR__FOLLOWER_INTERFACE_HPP_

#include <cmath>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "agc_air/px4_conversions.hpp"
#include "agc_control/types.hpp"

namespace agc_air
{

inline constexpr const char * kDefaultAirFollowerId = "radial_standoff";

struct FollowerConfig
{
  double safe_min{8.0};
  double safe_max{11.2};
  double height_m{2.5};
  double hysteresis_m{1.0};
  double max_step_m{0.1};
  double rate_hz{20.0};
};

struct FollowerInput
{
  Vector3 drone_pos{Vector3::Zero()};
  Vector3 drone_vel{Vector3::Zero()};
  Vector3 target_pos{Vector3::Zero()};
  Vector3 target_vel{Vector3::Zero()};
  FollowerConfig config;
  std::optional<Vector3> ground_position;
};

inline std::string validateFollowerConfig(const FollowerConfig & cfg)
{
  if (!(cfg.safe_min > 0.0) || !std::isfinite(cfg.safe_min)) {
    return "safe_min must be positive and finite";
  }
  if (!(cfg.safe_max >= cfg.safe_min) || !std::isfinite(cfg.safe_max)) {
    return "safe_max must be >= safe_min and finite";
  }
  if (!(cfg.hysteresis_m >= 0.0) || !std::isfinite(cfg.hysteresis_m)) {
    return "hysteresis_m must be >= 0 and finite";
  }
  if (!(cfg.max_step_m > 0.0) || !std::isfinite(cfg.max_step_m)) {
    return "max_step_m must be positive and finite";
  }
  if (!(cfg.rate_hz > 0.0) || !std::isfinite(cfg.rate_hz)) {
    return "rate_hz must be positive and finite";
  }
  return "";
}

class IAirFollower
{
public:
  using Ptr = std::unique_ptr<IAirFollower>;

  virtual ~IAirFollower() = default;

  virtual std::string name() const = 0;

  virtual std::string validateConfig(const FollowerConfig & cfg) const
  {
    return validateFollowerConfig(cfg);
  }

  virtual void reset() {}

  virtual agc_control::Reference compute(const FollowerInput & inp) = 0;
};

class RadialStandoffFollower final : public IAirFollower
{
public:
  std::string name() const override {return kDefaultAirFollowerId;}

  void reset() override {approaching_ = false;}

  agc_control::Reference compute(const FollowerInput & inp) override
  {
    const FollowerConfig & cfg = inp.config;
    const Vector3 delta = inp.drone_pos - inp.target_pos;
    const double r = std::hypot(delta.x(), delta.y());

    double d_target = r;
    if (r > cfg.safe_max) {
      d_target = cfg.safe_max;
      approaching_ = true;
    } else if (r < cfg.safe_min) {
      d_target = cfg.safe_min;
      approaching_ = false;
    } else if (approaching_ && r <= cfg.safe_max - cfg.hysteresis_m) {
      approaching_ = false;
    } else if (!approaching_ && r >= cfg.safe_min + cfg.hysteresis_m) {
      approaching_ = false;
    }
    if (r > cfg.safe_max) {approaching_ = true;}

    agc_control::Reference ref;
    if (r < 1e-3) {
      ref.pos = inp.drone_pos;
      ref.pos.z() = cfg.height_m;
    } else {
      const Vector3 w(delta.x() / r, delta.y() / r, 0.0);
      Vector3 standoff = inp.target_pos + w * d_target;
      standoff.z() = cfg.height_m;
      Vector3 move = standoff - inp.drone_pos;
      const double step = std::hypot(move.x(), move.y());
      if (r > cfg.safe_max && inp.ground_position) {
        const Vector3 ground_side = *inp.ground_position - inp.target_pos;
        const double distance = std::hypot(ground_side.x(), ground_side.y());
        if (std::isfinite(distance) && distance > 1e-3) {
          // ADR-0022：只转向地面抵近侧，保留原水平步幅与向内分量。
          const Vector3 tangent(-w.y(), w.x(), 0.0);
          const double turn = 0.5 * tangent.head<2>().dot(ground_side.head<2>()) / distance;
          move.head<2>() = step * (-w + turn * tangent).normalized().head<2>();
        }
      }
      if (step > cfg.max_step_m) {move *= cfg.max_step_m / step;}
      ref.pos = inp.drone_pos + move;
      ref.pos.z() = cfg.height_m;
      // 垂直高度由常量基准与位置环维持，仅输出水平速度前馈（避免垂直高增益振荡）。
      ref.vel = Vector3(move.x() * cfg.rate_hz, move.y() * cfg.rate_hz, 0.0);
    }
    return ref;
  }

private:
  bool approaching_{false};
};

class AirFollowerRegistry
{
public:
  using Factory = std::function<IAirFollower::Ptr()>;

  static AirFollowerRegistry & instance()
  {
    static AirFollowerRegistry reg;
    return reg;
  }

  bool registerFactory(const std::string & id, Factory factory, bool allow_override = false)
  {
    if (id.empty() || !factory) {return false;}
    std::lock_guard<std::mutex> lock(mutex_);
    if (!allow_override && factories_.count(id) > 0) {return false;}
    factories_[id] = std::move(factory);
    return true;
  }

  bool unregisterFactory(const std::string & id)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return factories_.erase(id) > 0;
  }

  std::vector<std::string> list() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    std::vector<std::string> out;
    out.reserve(factories_.size());
    for (const auto & kv : factories_) {out.push_back(kv.first);}
    return out;
  }

  IAirFollower::Ptr create(const std::string & id) const
  {
    Factory fn;
    std::vector<std::string> available;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      const auto it = factories_.find(id);
      if (it != factories_.end()) {
        fn = it->second;
      } else {
        available.reserve(factories_.size());
        for (const auto & kv : factories_) {available.push_back(kv.first);}
      }
    }
    if (!fn) {
      std::ostringstream oss;
      oss << "unknown air follower algorithm '" << id << "' (registered: ";
      for (size_t i = 0; i < available.size(); ++i) {
        if (i > 0) {oss << ", ";}
        oss << available[i];
      }
      oss << ")";
      throw std::invalid_argument(oss.str());
    }
    return fn();
  }

private:
  mutable std::mutex mutex_;
  std::map<std::string, Factory> factories_;
};

class ScopedAirFollowerRegistration
{
public:
  ScopedAirFollowerRegistration(const std::string & id, AirFollowerRegistry::Factory factory)
  : id_(id)
  {
    if (!AirFollowerRegistry::instance().registerFactory(id_, std::move(factory), false)) {
      throw std::invalid_argument("failed to register scoped air follower: " + id_);
    }
  }

  ~ScopedAirFollowerRegistration()
  {
    AirFollowerRegistry::instance().unregisterFactory(id_);
  }

  ScopedAirFollowerRegistration(const ScopedAirFollowerRegistration &) = delete;
  ScopedAirFollowerRegistration & operator=(const ScopedAirFollowerRegistration &) = delete;

private:
  std::string id_;
};

inline void registerBuiltinAirFollowers()
{
  AirFollowerRegistry::instance().registerFactory(
    kDefaultAirFollowerId,
    []() -> IAirFollower::Ptr {return std::make_unique<RadialStandoffFollower>();},
    false);
}

inline IAirFollower::Ptr createAirFollower(const std::string & id = kDefaultAirFollowerId)
{
  registerBuiltinAirFollowers();
  const std::string resolved = id.empty() ? std::string(kDefaultAirFollowerId) : id;
  return AirFollowerRegistry::instance().create(resolved);
}

inline std::vector<std::string> registeredAirFollowers()
{
  registerBuiltinAirFollowers();
  return AirFollowerRegistry::instance().list();
}

}  // namespace agc_air

#endif  // AGC_AIR__FOLLOWER_INTERFACE_HPP_
