// planner_interface —— 地面规划器抽象与按名注册工厂（ADR-0048）。
// 保持纯 C++ 无 ROS 依赖，供宿主节点、离线回放与单测共用。

#ifndef AGC_GROUND__PLANNER_INTERFACE_HPP_
#define AGC_GROUND__PLANNER_INTERFACE_HPP_

#include <algorithm>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "agc_ground/occupancy_grid_view.hpp"
#include "agc_ground/planner_types.hpp"

namespace agc_ground
{
namespace planner
{

inline constexpr const char * kDefaultPlannerId = "hybrid_astar_se2";

// 一拍规划的全部输入（算法无关）。
struct PlannerSnapshot
{
  GridView grid;
  Pose2D start;
  Pose2D goal;
  bool goal_valid{false};
  bool authorized{false};
  PlannerParams params;
  double start_speed{0.0};
  std::string replan_reason;
};

// 规划器抽象基类。
class IPlanner
{
public:
  using Ptr = std::unique_ptr<IPlanner>;

  virtual ~IPlanner() = default;

  // 算法唯一标识（写入诊断与证据，用于区分实际运行实现）。
  virtual std::string name() const = 0;

  // 启动前校验参数自洽性；默认校验公共参数，子类可追加算法私有校验。
  virtual std::string validateConfig(const PlannerParams & params) const
  {
    return validateCommonParams(params);
  }

  // 执行单次规划；失败须返回显式 PlanFailure，不得返回空成功。
  virtual PathResult plan(const PlannerSnapshot & snapshot) = 0;
};

// 规划器按名注册表（线程安全、无 ROS 依赖）。
class PlannerRegistry
{
public:
  using Factory = std::function<IPlanner::Ptr()>;

  static PlannerRegistry & instance()
  {
    static PlannerRegistry reg;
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

  bool has(const std::string & id) const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return factories_.count(id) > 0;
  }

  std::vector<std::string> list() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    std::vector<std::string> names;
    names.reserve(factories_.size());
    for (const auto & kv : factories_) {
      names.push_back(kv.first);
    }
    return names;
  }

  IPlanner::Ptr create(const std::string & id) const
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
      oss << "unknown planner algorithm '" << id << "' (registered: ";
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

// 作用域注册守卫（供单测注册临时测试桩，析构自动反注册）。
class ScopedPlannerRegistration
{
public:
  ScopedPlannerRegistration(const std::string & id, PlannerRegistry::Factory factory)
  : id_(id)
  {
    if (!PlannerRegistry::instance().registerFactory(id_, std::move(factory), false)) {
      throw std::invalid_argument("failed to register scoped planner: " + id_);
    }
  }

  ~ScopedPlannerRegistration()
  {
    PlannerRegistry::instance().unregisterFactory(id_);
  }

  ScopedPlannerRegistration(const ScopedPlannerRegistration &) = delete;
  ScopedPlannerRegistration & operator=(const ScopedPlannerRegistration &) = delete;

private:
  std::string id_;
};

void registerBuiltinPlanners();
IPlanner::Ptr createPlanner(const std::string & id);
IPlanner::Ptr createPlanner();
std::vector<std::string> registeredPlanners();

}  // namespace planner
}  // namespace agc_ground

#endif  // AGC_GROUND__PLANNER_INTERFACE_HPP_
