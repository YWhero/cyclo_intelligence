// Copyright 2026 ROBOTIS CO., LTD.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <vector>
#include <future>
#include <atomic>
#include <chrono>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <thread>

#include "gtest/gtest.h"
#include "ffw_robot_manager/ffw_robot_manager.hpp"

static_assert(std::atomic<bool>::is_always_lock_free, "Hardware error flag must be lock-free");

using namespace std::chrono_literals;
using Status = robotis_interfaces::msg::ControlModeStatus;
using LedService = dynamixel_interfaces::srv::SetDataToDxl;
using DxlState = dynamixel_interfaces::msg::DynamixelState;
using Values = std::vector<uint32_t>;

class TestManager : public ffw_robot_manager::FfwRobotManager
{
public:
  using FfwRobotManager::set_led_error_state;
  using FfwRobotManager::led_mutex_;
  using FfwRobotManager::led_error_set_;
  using FfwRobotManager::control_state_;
  using FfwRobotManager::control_source_;
};

class ModeLedTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  void SetUp() override
  {
    io_ = std::make_shared<rclcpp::Node>("led_test_io");
    executor_.add_node(io_);
    const auto qos = rclcpp::QoS(1).reliable().transient_local();
    status_ = io_->create_publisher<Status>("/control/status", qos);
    joystick_ = io_->create_publisher<std_msgs::msg::String>("/reference/joystick/mode", qos);
    feedback_ = io_->create_publisher<DxlState>("/ffw_follower/dxl_state", 10);
    heartbeat_ = io_->create_wall_timer(50ms, [this]() {feedback_->publish(DxlState());});
  }

  void TearDown() override
  {
    if (manager_) {executor_.remove_node(manager_->get_node()->get_node_base_interface());}
    executor_.remove_node(io_);
    manager_.reset();
  }

  void start_service()
  {
    service_ = io_->create_service<LedService>(
      "/ffw_sensor/set_dxl_data",
      [this](const LedService::Request::SharedPtr request, LedService::Response::SharedPtr response) {
        EXPECT_EQ(request->id, 91u);
        response->result = request->item_name != rejected_item_;
        values_[request->item_name] = request->item_data;
        ++requests_;
      });
  }

  void start_manager()
  {
    manager_ = std::make_unique<TestManager>();
    ASSERT_EQ(manager_->init("led_test_manager", "", 100, "", rclcpp::NodeOptions()),
      controller_interface::return_type::OK);
    ASSERT_EQ(manager_->on_configure(rclcpp_lifecycle::State()),
      controller_interface::CallbackReturn::SUCCESS);
    executor_.add_node(manager_->get_node()->get_node_base_interface());
    ASSERT_TRUE(wait_for([this]() {return status_->get_subscription_count() == 1;}));
  }

  bool wait_for(const std::function<bool()> & predicate, std::chrono::milliseconds timeout = 3000ms)
  {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    do {
      executor_.spin_some();
      if (predicate()) {return true;}
      std::this_thread::sleep_for(5ms);
    } while (std::chrono::steady_clock::now() < deadline);
    return false;
  }

  void spin_for(std::chrono::milliseconds duration)
  {
    wait_for([]() {return false;}, duration);
  }

  void publish_status(
    const std::string & source, const std::string & arms = Status::ARMS_NONE,
    uint8_t state = Status::STATE_HOLDING)
  {
    Status msg;
    msg.control_source = source;
    msg.active_arms = arms;
    msg.state = state;
    status_->publish(msg);
  }

  void publish_joystick(const std::string & mode)
  {
    std_msgs::msg::String msg;
    msg.data = mode;
    joystick_->publish(msg);
  }

  bool matches(const Values & expected) const
  {
    const std::vector<std::string> names = {
      "Neopixel_Head_Left_Red", "Neopixel_Head_Left_Green", "Neopixel_Head_Left_Blue",
      "Neopixel_Head_Right_Red", "Neopixel_Head_Right_Green", "Neopixel_Head_Right_Blue",
      "Neopixel_Head_Left_Mode", "Neopixel_Head_Right_Mode"};
    for (size_t i = 0; i < names.size(); ++i) {
      const auto found = values_.find(names[i]);
      if (found == values_.end() || found->second != expected[i]) {return false;}
    }
    return true;
  }

  void expect_led(const Values & expected)
  {
    const bool ok = wait_for([this, &expected]() {return matches(expected);});
    if (!ok) {
      for (const auto & item : values_) {std::cerr << item.first << "=" << item.second << " ";}
      std::cerr << "source=" << manager_->control_source_ << " state=" << int(manager_->control_state_)
                << " hw=" << manager_->led_error_set_.load() << std::endl;
    }
    ASSERT_TRUE(ok) << "Wrong LED output";
  }

  rclcpp::executors::SingleThreadedExecutor executor_;
  std::shared_ptr<rclcpp::Node> io_;
  std::unique_ptr<TestManager> manager_;
  rclcpp::Publisher<Status>::SharedPtr status_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr joystick_;
  rclcpp::Publisher<DxlState>::SharedPtr feedback_;
  rclcpp::TimerBase::SharedPtr heartbeat_;
  rclcpp::Service<LedService>::SharedPtr service_;
  std::map<std::string, uint32_t> values_;
  size_t requests_ = 0;
  std::string rejected_item_;
};

TEST_F(ModeLedTest, SourceColorsAndErrorRecovery)
{
  start_service();
  start_manager();
  expect_led({0, 0, 255, 0, 0, 255, 3, 3});
  publish_status(Status::CONTROL_SOURCE_SWITCHING);
  expect_led({128, 0, 255, 128, 0, 255, 2, 2});
  publish_status(Status::CONTROL_SOURCE_NONE);
  expect_led({0, 0, 32, 0, 0, 32, 1, 1});
  publish_status(Status::CONTROL_SOURCE_MODEL_ACTION);
  expect_led({0, 255, 255, 0, 255, 255, 3, 3});
  publish_status(Status::CONTROL_SOURCE_NONE, Status::ARMS_NONE, Status::STATE_ERROR);
  expect_led({255, 0, 0, 255, 0, 0, 2, 2});
  publish_status(Status::CONTROL_SOURCE_NONE);
  expect_led({0, 0, 32, 0, 0, 32, 1, 1});
  publish_status(Status::CONTROL_SOURCE_STARTING);
  expect_led({0, 0, 255, 0, 0, 255, 3, 3});
  publish_status("unknown");
  expect_led({0, 0, 32, 0, 0, 32, 1, 1});
}

TEST_F(ModeLedTest, TeleopColorsAndEveryArmCombination)
{
  start_service();
  start_manager();
  for (const auto & mode : {"arm_control", "head_control", "swerve"}) {
    publish_joystick(mode);
    const uint32_t blue = std::string(mode) == "swerve" ? 0 : 255;
    const std::vector<std::string> arms = {
      Status::ARMS_NONE, Status::ARMS_LEFT, Status::ARMS_RIGHT, Status::ARMS_BOTH};
    for (size_t i = 0; i < arms.size(); ++i) {
      publish_status(Status::CONTROL_SOURCE_TELEOP, arms[i]);
      expect_led({255, 255, blue, 255, 255, blue, (i & 1) ? 1u : 3u, (i & 2) ? 1u : 3u});
    }
  }
}

TEST_F(ModeLedTest, HandoffUsesOneStatusAndIgnoresLegacySource)
{
  start_service();
  start_manager();
  publish_status(Status::CONTROL_SOURCE_MODEL_ACTION, Status::ARMS_RIGHT);
  expect_led({0, 255, 255, 0, 255, 255, 3, 3});
  auto legacy = io_->create_publisher<std_msgs::msg::String>("/source", 1);
  std_msgs::msg::String msg;
  msg.data = "teleop";
  legacy->publish(msg);
  spin_for(200ms);
  EXPECT_EQ(legacy->get_subscription_count(), 0u);
  EXPECT_TRUE(matches({0, 255, 255, 0, 255, 255, 3, 3}));
  publish_status(Status::CONTROL_SOURCE_SWITCHING);
  expect_led({128, 0, 255, 128, 0, 255, 2, 2});
  publish_status(Status::CONTROL_SOURCE_TELEOP);
  expect_led({255, 255, 255, 255, 255, 255, 3, 3});
  publish_status(Status::CONTROL_SOURCE_TELEOP, Status::ARMS_LEFT);
  expect_led({255, 255, 255, 255, 255, 255, 1, 3});
}

TEST_F(ModeLedTest, RetainedStatusAndJoystickReachLateManager)
{
  start_service();
  publish_joystick("swerve");
  publish_status(Status::CONTROL_SOURCE_TELEOP, Status::ARMS_RIGHT);
  start_manager();
  expect_led({255, 255, 0, 255, 255, 0, 3, 1});
}

TEST_F(ModeLedTest, LateServiceRetriesWithoutAnotherStatusMessage)
{
  start_manager();
  publish_status(Status::CONTROL_SOURCE_MODEL_ACTION);
  spin_for(200ms);
  EXPECT_EQ(requests_, 0u);
  start_service();
  expect_led({0, 255, 255, 0, 255, 255, 3, 3});
  spin_for(150ms);
  const auto count = requests_;
  spin_for(300ms);
  EXPECT_EQ(requests_, count);  // The timer must not resend unchanged LED commands.
}

TEST_F(ModeLedTest, WatchdogOverridesModeAndRecoversWithoutAnotherStatus)
{
  start_service();
  start_manager();
  publish_status(Status::CONTROL_SOURCE_MODEL_ACTION);
  expect_led({0, 255, 255, 0, 255, 255, 3, 3});
  heartbeat_->cancel();
  expect_led({255, 0, 0, 255, 0, 0, 2, 2});
  publish_status(Status::CONTROL_SOURCE_TELEOP, Status::ARMS_BOTH);
  spin_for(150ms);
  EXPECT_TRUE(matches({255, 0, 0, 255, 0, 0, 2, 2}));
  heartbeat_->reset();
  expect_led({255, 255, 255, 255, 255, 255, 1, 1});
}

TEST_F(ModeLedTest, ControlErrorOverridesJoystickAndClearsOnHealthyStatus)
{
  start_service();
  start_manager();
  publish_status(Status::CONTROL_SOURCE_TELEOP, Status::ARMS_BOTH, Status::STATE_ERROR);
  expect_led({255, 0, 0, 255, 0, 0, 2, 2});
  publish_joystick("swerve");
  spin_for(150ms);
  EXPECT_TRUE(matches({255, 0, 0, 255, 0, 0, 2, 2}));
  publish_status(Status::CONTROL_SOURCE_TELEOP, Status::ARMS_BOTH);
  expect_led({255, 255, 0, 255, 255, 0, 1, 1});
}

TEST_F(ModeLedTest, HardwareErrorRemainsLatchedAcrossHealthyStatusAndWatchdogRecovery)
{
  start_manager();
  manager_->set_led_error_state();
  start_service();
  expect_led({255, 0, 0, 255, 0, 0, 2, 2});
  publish_status(Status::CONTROL_SOURCE_MODEL_ACTION);
  heartbeat_->cancel();
  spin_for(650ms);
  heartbeat_->reset();
  spin_for(200ms);
  EXPECT_TRUE(matches({255, 0, 0, 255, 0, 0, 2, 2}));
}

TEST_F(ModeLedTest, FaultUpdateDoesNotWaitForLedMutex)
{
  start_manager();
  auto hardware_error = std::make_shared<hardware_interface::StateInterface>(
    "dxl1", "Hardware Error Status", "double", "4");
  std::vector<hardware_interface::LoanedStateInterface> interfaces;
  interfaces.emplace_back(hardware_error);
  manager_->assign_interfaces({}, std::move(interfaces));
  ASSERT_EQ(manager_->on_activate(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::SUCCESS);
  std::unique_lock<std::mutex> lock(manager_->led_mutex_);
  std::promise<void> started;
  auto entered = started.get_future();
  auto update = std::async(std::launch::async, [&]() {
    started.set_value();
    return manager_->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01));
  });
  entered.wait();
  const auto result = update.wait_for(300ms);
  lock.unlock();
  EXPECT_EQ(update.get(), controller_interface::return_type::OK);
  EXPECT_EQ(result, std::future_status::ready);
  manager_->release_interfaces();
}

TEST_F(ModeLedTest, LatchedFaultDoesNotWaitForLedMutex)
{
  start_manager();
  manager_->set_led_error_state();
  std::unique_lock<std::mutex> lock(manager_->led_mutex_);
  std::promise<void> started;
  auto entered = started.get_future();
  auto update = std::async(std::launch::async, [&]() {
    started.set_value();
    manager_->set_led_error_state();
  });
  entered.wait();
  const auto result = update.wait_for(300ms);
  lock.unlock();
  update.get();
  EXPECT_EQ(result, std::future_status::ready);
}

TEST_F(ModeLedTest, RejectedLedWriteLogsTheRejectedItemName)
{
  rejected_item_ = "Neopixel_Head_Left_Green";
  start_manager();
  testing::internal::CaptureStderr();
  start_service();
  const bool received = wait_for([this]() {return requests_ >= 8;});
  spin_for(300ms);
  const auto output = testing::internal::GetCapturedStderr();
  ASSERT_TRUE(received);
  EXPECT_NE(output.find("LED write rejected for item 'Neopixel_Head_Left_Green' (result=false)"),
    std::string::npos);
  EXPECT_EQ(output.find("LED write rejected for item 'Neopixel_Head_Right_Mode'"),
    std::string::npos);
  const auto first = output.find("LED write rejected");
  ASSERT_NE(first, std::string::npos);
  EXPECT_EQ(output.find("LED write rejected", first + 1), std::string::npos);
}

TEST_F(ModeLedTest, SuccessfulLedWritesDoNotLogRejection)
{
  start_manager();
  testing::internal::CaptureStderr();
  start_service();
  const bool received = wait_for([this]() {return requests_ >= 8;});
  spin_for(300ms);
  const auto output = testing::internal::GetCapturedStderr();
  ASSERT_TRUE(received);
  EXPECT_EQ(output.find("LED write rejected"), std::string::npos);
}
