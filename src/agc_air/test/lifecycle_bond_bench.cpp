// lifecycle_bond_bench —— 无控制输出的生命周期台架节点（ADR-0038 失联停机复验）。
// 只继承 `AgcLifecycleNode`、不发控制话题，各回调只计数；退出时把计数以 JSON 打一行到 stdout。
// 用 `scripts/checks/check_lifecycle_bond_stop.py` 驱动（`ros2 lifecycle` / `lifecycle_manager`）。

#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <string>

#include <rclcpp/rclcpp.hpp>

#include "agc_air/agc_lifecycle_node.hpp"

namespace
{

std::atomic<bool> g_stop{false};

void onSignal(int) {g_stop = true;}

class BenchNode : public agc_air::AgcLifecycleNode
{
public:
  BenchNode()
  : AgcLifecycleNode("lifecycle_bond_bench")
  {
  }

  long configure_count() const {return configure_count_;}
  long activate_count() const {return activate_count_;}
  long deactivate_count() const {return deactivate_count_;}
  long cleanup_count() const {return cleanup_count_;}
  long broken_count() const {return broken_count_;}

protected:
  CallbackReturn on_configure_impl() override
  {
    ++configure_count_;
    RCLCPP_INFO(get_logger(), "bench on_configure #%ld", configure_count_);
    return CallbackReturn::SUCCESS;
  }
  CallbackReturn on_activate_impl() override
  {
    ++activate_count_;
    RCLCPP_INFO(get_logger(), "bench on_activate #%ld", activate_count_);
    return CallbackReturn::SUCCESS;
  }
  CallbackReturn on_deactivate_impl() override
  {
    ++deactivate_count_;
    RCLCPP_INFO(get_logger(), "bench on_deactivate #%ld", deactivate_count_);
    return CallbackReturn::SUCCESS;
  }
  CallbackReturn on_cleanup_impl() override
  {
    ++cleanup_count_;
    RCLCPP_INFO(get_logger(), "bench on_cleanup #%ld", cleanup_count_);
    return CallbackReturn::SUCCESS;
  }
  void on_bond_broken() override
  {
    ++broken_count_;
    RCLCPP_ERROR(get_logger(), "bench on_bond_broken #%ld", broken_count_);
    agc_air::AgcLifecycleNode::on_bond_broken();
  }

private:
  long configure_count_{0};
  long activate_count_{0};
  long deactivate_count_{0};
  long cleanup_count_{0};
  long broken_count_{0};
};

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  std::signal(SIGINT, onSignal);
  std::signal(SIGTERM, onSignal);

  auto node = std::make_shared<BenchNode>();
  rclcpp::executors::SingleThreadedExecutor exe;
  exe.add_node(node->get_node_base_interface());
  while (rclcpp::ok() && !g_stop) {
    exe.spin_some(std::chrono::milliseconds(100));
  }

  std::printf(
    "{\"node\":\"lifecycle_bond_bench\",\"state\":\"%s\",\"configure\":%ld,"
    "\"activate\":%ld,\"deactivate\":%ld,\"cleanup\":%ld,\"bond_broken\":%ld}\n",
    node->get_current_state().label().c_str(), node->configure_count(),
    node->activate_count(), node->deactivate_count(), node->cleanup_count(),
    node->broken_count());
  std::fflush(stdout);

  rclcpp::shutdown();
  return 0;
}
