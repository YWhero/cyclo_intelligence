#include "ffw_robot_manager/ffw_robot_manager.hpp"
int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto manager = std::make_shared<ffw_robot_manager::FfwRobotManager>();
  if (manager->init("head_led_smoke", "", 100, "", rclcpp::NodeOptions()) !=
      controller_interface::return_type::OK) return 1;
  if (manager->on_configure(rclcpp_lifecycle::State()) !=
      controller_interface::CallbackReturn::SUCCESS) return 2;
  rclcpp::spin(manager->get_node()->get_node_base_interface());
  rclcpp::shutdown();
}
