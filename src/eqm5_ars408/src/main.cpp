#include <memory>

#include "eqm5_ars408/ros_wrapper/ars408_node.hpp"
#include "rclcpp/rclcpp.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<eqm5_ars408::Ars408Node>(rclcpp::NodeOptions()));
  rclcpp::shutdown();
  return 0;
}
