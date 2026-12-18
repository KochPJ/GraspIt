#include "robot_controller/cem_twist_node.hpp"

#include <rclcpp/rclcpp.hpp>

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);

  auto node = std::make_shared<robot_controller::CemTwistNode>();

  rclcpp::spin(node);

  rclcpp::shutdown();
  return 0;
}

