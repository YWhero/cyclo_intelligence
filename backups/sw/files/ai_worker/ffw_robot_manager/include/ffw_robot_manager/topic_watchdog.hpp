// Copyright 2025 ROBOTIS CO., LTD.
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
//
// Author: Woojin Wie

#pragma once

#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

namespace ffw_robot_manager
{

template<typename MsgT>
class TopicWatchdog {
public:
  using TimeoutCallback = std::function<void()>;

  TopicWatchdog(
    rclcpp_lifecycle::LifecycleNode * node,
    const std::string & topic_name,
    std::chrono::milliseconds timeout,
    TimeoutCallback on_timeout_cb,
    TimeoutCallback on_recovery_cb = {})
  : node_(node),
    topic_name_(topic_name),
    timeout_(timeout),
    on_timeout_cb_(on_timeout_cb),
    on_recovery_cb_(on_recovery_cb)
  {
    last_msg_time_ns_.store(steady_now_ns());
    sub_ = node_->create_subscription<MsgT>(
      topic_name_, 10,
      [this](const typename MsgT::SharedPtr /*msg*/) {
        last_msg_time_ns_.store(steady_now_ns());
        received_message_.store(true);
        if (timed_out_.exchange(false) && on_recovery_cb_) {
          on_recovery_cb_();
        }
      });
    timer_ = node_->create_wall_timer(
      std::chrono::milliseconds(50),
      std::bind(&TopicWatchdog::check_timeout, this));
  }

  bool is_timed_out() const
  {
    // Also check age directly: the executor timer may itself be delayed.
    return timed_out_.load() || steady_now_ns() - last_msg_time_ns_.load() >
           std::chrono::duration_cast<std::chrono::nanoseconds>(timeout_).count();
  }
  bool has_received_message() const {return received_message_.load();}

private:
  void check_timeout()
  {
    if (steady_now_ns() - last_msg_time_ns_.load() >
      std::chrono::duration_cast<std::chrono::nanoseconds>(timeout_).count())
    {
      if (!timed_out_.exchange(true) && on_timeout_cb_) {
        on_timeout_cb_();
      }
    }
  }

  static int64_t steady_now_ns()
  {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
  }

  rclcpp_lifecycle::LifecycleNode * node_;
  std::string topic_name_;
  std::chrono::milliseconds timeout_;
  TimeoutCallback on_timeout_cb_;
  TimeoutCallback on_recovery_cb_;
  typename rclcpp::Subscription<MsgT>::SharedPtr sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::atomic<int64_t> last_msg_time_ns_{0};
  std::atomic<bool> timed_out_{false};
  std::atomic<bool> received_message_{false};
};

}  // namespace ffw_robot_manager
