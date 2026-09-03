#include <rclcpp/rclcpp.hpp>
#include <Costmap/global_costmap_builder.hpp>

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<GlobalCostmapBuilder>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
