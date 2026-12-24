#include <chrono>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>
#include "controller_interface/controller_interface.hpp"
#include "hardware_interface/handle.hpp"
#include "pluginlib/class_loader.hpp"
#include "rclcpp/rclcpp.hpp"

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  pluginlib::ClassLoader<controller_interface::ControllerInterface> loader(
    "controller_interface", "controller_interface::ControllerInterface");
  std::vector<hardware_interface::StateInterface::SharedPtr> states;
  std::vector<std::shared_ptr<controller_interface::ControllerInterface>> controllers;
  rclcpp::executors::SingleThreadedExecutor executor;
  for (const auto & name : {"pressure_l_broadcaster", "pressure_r_broadcaster"}) {
    auto controller = loader.createSharedInstance("robotis_hand_pressure_broadcaster/PressureBroadcaster");
    if (controller->init(name, "", 100, "", rclcpp::NodeOptions()) !=
      controller_interface::return_type::OK) throw std::runtime_error("init failed");
    if (controller->configure().label() != "inactive") throw std::runtime_error("configure failed");
    const auto sensors = controller->get_node()->get_parameter("sensor_names").as_string_array();
    const auto channels = controller->get_node()->get_parameter("interface_names").as_string_array();
    std::vector<hardware_interface::LoanedStateInterface> loans;
    for (size_t i = 0; i < sensors.size(); ++i) {
      for (size_t j = 0; j < channels.size(); ++j) {
        auto state = std::make_shared<hardware_interface::StateInterface>(
          sensors[i], channels[j], "double", std::to_string(i * 10 + j + 1));
        loans.emplace_back(state);
        states.push_back(state);
      }
    }
    controller->assign_interfaces({}, std::move(loans));
    if (controller->get_node()->activate().label() != "active") throw std::runtime_error("activate failed");
    executor.add_node(controller->get_node()->get_node_base_interface());
    controllers.push_back(controller);
  }
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(30);
  while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
    for (const auto & controller : controllers) {
      if (controller->update(controller->get_node()->now(), rclcpp::Duration::from_seconds(0.01)) !=
        controller_interface::return_type::OK) throw std::runtime_error("update failed");
    }
    executor.spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  for (auto & controller : controllers) {
    if (rclcpp::ok()) controller->get_node()->deactivate();
    controller->release_interfaces();
    executor.remove_node(controller->get_node()->get_node_base_interface());
  }
  controllers.clear();
  rclcpp::shutdown();
}
