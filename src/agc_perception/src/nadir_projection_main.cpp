#include <memory>
#include <rclcpp/rclcpp.hpp>

namespace agc_perception
{
std::shared_ptr<rclcpp::Node> createNadirProjectionNode(const rclcpp::NodeOptions & options);
}  // namespace agc_perception

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  const auto node = agc_perception::createNadirProjectionNode(rclcpp::NodeOptions());
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2);
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
