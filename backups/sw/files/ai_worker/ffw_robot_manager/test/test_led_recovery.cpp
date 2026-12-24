// Copyright 2026 ROBOTIS CO., LTD.
// Licensed under the Apache License, Version 2.0.
#include <gtest/gtest.h>
#include <thread>
#include <limits>
#include "ffw_robot_manager/ffw_robot_manager.hpp"

using namespace std::chrono_literals;
using ffw_robot_manager::LedRecoveryGate;

TEST(LedRecoveryGate, RequiresContinuousHealthyInterval)
{
  LedRecoveryGate gate;
  const auto start = LedRecoveryGate::Clock::time_point{};
  EXPECT_FALSE(gate.can_restore(true, start));
  EXPECT_FALSE(gate.can_restore(true, start + 999ms));
  EXPECT_TRUE(gate.can_restore(true, start + 1s));
  EXPECT_FALSE(gate.can_restore(false, start + 2s));
  EXPECT_FALSE(gate.can_restore(true, start + 3s));
  EXPECT_TRUE(gate.can_restore(true, start + 4s));
}

class ManagerProbe : public ffw_robot_manager::FfwRobotManager
{
public:
  bool red() const {return led_error_set_;}
  void shorten_recovery() {led_recovery_gate_ = LedRecoveryGate(100ms);}
};

class LedRecovery : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}
};

TEST_F(LedRecovery, WatchdogReportsTimeoutAndRecoveryOnceAndUsesWallTime)
{
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("watchdog_test");
  node->set_parameter(rclcpp::Parameter("use_sim_time", true));
  auto sender = std::make_shared<rclcpp::Node>("watchdog_sender");
  using Message = dynamixel_interfaces::msg::DynamixelState;
  auto publisher = sender->create_publisher<Message>("/test/watchdog", 10);
  int lost = 0, recovered = 0;
  ffw_robot_manager::TopicWatchdog<Message> watchdog(
    node.get(), "/test/watchdog", 100ms, [&]() {++lost;}, [&]() {++recovered;});
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node->get_node_base_interface());
  executor.add_node(sender);
  auto spin = [&](auto duration, bool publish) {
      const auto end = std::chrono::steady_clock::now() + duration;
      while (std::chrono::steady_clock::now() < end) {
        if (publish) {publisher->publish(Message{});}
        executor.spin_some();
        std::this_thread::sleep_for(10ms);
      }
    };
  spin(250ms, false);
  EXPECT_TRUE(watchdog.is_timed_out());
  EXPECT_EQ(lost, 1);
  EXPECT_FALSE(watchdog.has_received_message());
  spin(250ms, true);
  EXPECT_FALSE(watchdog.is_timed_out());
  EXPECT_TRUE(watchdog.has_received_message());
  EXPECT_EQ(recovered, 1);
  spin(250ms, false);
  EXPECT_TRUE(watchdog.is_timed_out());
  EXPECT_EQ(lost, 2);
}

TEST_F(LedRecovery, ManagerRestoresOnlyWhenCommunicationAndHardwareAreHealthy)
{
  ManagerProbe manager;
  rclcpp::NodeOptions options;
  // Never address robot services or publish synthetic feedback on robot topics.
  options.arguments({"--ros-args",
    "-r", "/ffw_sensor/set_dxl_data:=/test/led_recovery/set_dxl_data",
    "-r", "/dynamixel_hardware_interface/set_dxl_torque:=/test/led_recovery/set_dxl_torque",
    "-r", "/ffw_follower/dxl_state:=/test/led_recovery/dxl_state"});
  options.parameter_overrides({rclcpp::Parameter("disable_torque_on_error", false)});
  ASSERT_EQ(manager.init("led_manager_test", "", 100, "", options),
    controller_interface::return_type::OK);
  ASSERT_EQ(manager.on_configure(rclcpp_lifecycle::State{}),
    controller_interface::CallbackReturn::SUCCESS);
  manager.shorten_recovery();
  double error = 0, hardware_error = 0;
  auto error_state = std::make_shared<hardware_interface::StateInterface>("dxl1", "Error Code", &error);
  auto hardware_state = std::make_shared<hardware_interface::StateInterface>(
    "dxl1", "Hardware Error Status", &hardware_error);
  std::vector<hardware_interface::LoanedStateInterface> states;
  states.emplace_back(error_state);
  states.emplace_back(hardware_state);
  manager.assign_interfaces({}, std::move(states));
  ASSERT_EQ(manager.on_activate(rclcpp_lifecycle::State{}),
    controller_interface::CallbackReturn::SUCCESS);
  auto sender = std::make_shared<rclcpp::Node>("manager_sender");
  using Message = dynamixel_interfaces::msg::DynamixelState;
  auto publisher = sender->create_publisher<Message>("/test/led_recovery/dxl_state", 10);
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(manager.get_node()->get_node_base_interface());
  executor.add_node(sender);
  auto spin = [&](auto duration, bool publish) {
      const auto end = std::chrono::steady_clock::now() + duration;
      while (std::chrono::steady_clock::now() < end) {
        if (publish) {publisher->publish(Message{});}
        executor.spin_some();
        manager.update(rclcpp::Time(0), rclcpp::Duration(0, 10000000));
        std::this_thread::sleep_for(10ms);
      }
    };
  EXPECT_TRUE(manager.red());
  spin(300ms, true);
  EXPECT_FALSE(manager.red());
  spin(650ms, false);
  EXPECT_TRUE(manager.red());
  hardware_error = 4;
  spin(300ms, true);
  EXPECT_TRUE(manager.red());  // Fresh messages cannot clear a hardware fault.
  hardware_error = 0;
  error = std::numeric_limits<double>::quiet_NaN();
  spin(300ms, true);
  EXPECT_TRUE(manager.red());  // Missing/invalid error feedback cannot clear red.
  error = 0;
  spin(50ms, true);
  EXPECT_TRUE(manager.red());
  spin(200ms, true);
  EXPECT_FALSE(manager.red());
  error = 1;
  spin(50ms, true);
  EXPECT_TRUE(manager.red());  // Device error codes also retain the warning.
  manager.on_deactivate(rclcpp_lifecycle::State{});
  manager.release_interfaces();
  double voltage = 24;
  auto voltage_state = std::make_shared<hardware_interface::StateInterface>(
    "dxl1", "Present Input Voltage", &voltage);
  std::vector<hardware_interface::LoanedStateInterface> incomplete_states;
  incomplete_states.emplace_back(voltage_state);
  manager.assign_interfaces({}, std::move(incomplete_states));
  ASSERT_EQ(manager.on_activate(rclcpp_lifecycle::State{}),
    controller_interface::CallbackReturn::SUCCESS);
  spin(300ms, true);
  EXPECT_TRUE(manager.red());  // A device without error interfaces is not verified healthy.
  manager.on_deactivate(rclcpp_lifecycle::State{});
  manager.release_interfaces();
}
