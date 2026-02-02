#include "rclcpp/rclcpp.hpp"
#include "camsense_x1/camsense_x1_node.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  auto node = std::make_shared<CamsenseX1Node>();
  rclcpp::spin(node);

  rclcpp::shutdown();
  return 0;
}