// Copyright 2026 ROBOTIS CO., LTD.
// Licensed under the Apache License, Version 2.0.
#pragma once

#include <chrono>
#include <optional>

namespace ffw_robot_manager
{
// Require continuous healthy feedback before clearing an error indication.
// Owned exclusively by the controller update loop; never changes torque.
class LedRecoveryGate
{
public:
  using Clock = std::chrono::steady_clock;
  explicit LedRecoveryGate(Clock::duration duration = std::chrono::seconds(1))
  : duration_(duration) {}

  bool can_restore(bool healthy, Clock::time_point now = Clock::now())
  {
    if (!healthy) {
      reset();
      return false;
    }
    if (!healthy_since_) {
      healthy_since_ = now;
    }
    return now - *healthy_since_ >= duration_;
  }

  void reset() {healthy_since_.reset();}

private:
  Clock::duration duration_;
  std::optional<Clock::time_point> healthy_since_;
};
}  // namespace ffw_robot_manager
