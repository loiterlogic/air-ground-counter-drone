// planner_interface —— 规划器抽象（纯虚基类 + 固定工厂，**不用 pluginlib**）。
// 用户 裁定：以后还会有别的规划算法，所以要留可替换接口。

#ifndef AGC_GROUND__PLANNER_INTERFACE_HPP_
#define AGC_GROUND__PLANNER_INTERFACE_HPP_

#include <memory>
#include <string>

#include "agc_ground/occupancy_grid_view.hpp"
#include "agc_ground/planner_types.hpp"

namespace agc_ground
{
namespace planner
{

// 一拍规划的全部输入（**算法无关**）。
//
// `grid.cells` 的生命周期由调用方保证（单线程节点里就是本拍缓存的地图数据）。
struct PlannerSnapshot
{
  GridView grid;
  Pose2D start;
  Pose2D goal;
  bool goal_valid{false};
  bool authorized{false};
  PlannerParams params;
  // 当前车速（m/s，从 odom 来）。时间参数化的**起点速度**，不是路径上限。
  // 缺省 0 = 从静止起步（保守方向）。
  double start_speed{0.0};
  std::string replan_reason;   // 首规划 / 目标变 / 地图变 / 超时 / 周期
};

// 规划器抽象。
class IPlanner
{
public:
  using Ptr = std::unique_ptr<IPlanner>;

  virtual ~IPlanner() = default;

  // 算法名（进诊断，用于区分「本 run 用了哪个算法」——这是可观测性，不是开关）。
  virtual std::string name() const = 0;

  // 跑一次完整规划（四阶段）。失败必须返回显式 `PlanFailure`，不得返回「空成功」。
  virtual PathResult plan(const PlannerSnapshot & snapshot) = 0;
};

// 工厂：返回**当前唯一**的实现。
//
// 注意它是**无参**函数，不接受算法名 —— 有参数就是「按名字选实现」，就是路线分支。
// 将来要支持多算法时，那是一个需要用户明确允许 + 退役条件的独立决策。
IPlanner::Ptr createPlanner();

}  // namespace planner
}  // namespace agc_ground

#endif  // AGC_GROUND__PLANNER_INTERFACE_HPP_
