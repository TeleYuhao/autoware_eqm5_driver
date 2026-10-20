#include "can_board_driver.h"

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = rclcpp::Node::make_shared("can_board_driver");
    auto l_CanBoardDriver = new CanBoardDriver(node);
    rclcpp::spin(node);
    rclcpp::shutdown();
#ifdef ROS1_FOUND
  ros::init(argc, argv, "can_board_driver");
  ros::NodeHandle node;
  ros::NodeHandle private_nh("~");

  CanBoardDriver can_board_driver(node, private_nh);
  can_board_driver.ProcessCan();
#endif
  return 0;
  // ros::spin();
}