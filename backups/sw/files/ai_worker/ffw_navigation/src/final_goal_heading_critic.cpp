#include "ffw_navigation/final_goal_heading_critic.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <xtensor/xbuilder.hpp>
#include <xtensor/xmath.hpp>
#include "pluginlib/class_list_macros.hpp"

namespace mppi::critics
{

void FinalGoalHeadingCritic::initialize()
{
  const auto parameter = parameters_handler_->getParamGetter(name_);
  parameter(weight_, "cost_weight", 4.0f);
  parameter(threshold_, "threshold_to_consider", 4.5f);
  parameter(power_, "cost_power", 1);
  parameter(arrival_sync_weight_, "arrival_sync_weight", 0.0f);
  parameter(arrival_sync_distance_, "arrival_sync_distance", 0.3f);
  parameter(arrival_sync_yaw_tolerance_, "arrival_sync_yaw_tolerance", 0.1f);
  parameter(arrival_sync_rotation_speed_, "arrival_sync_rotation_speed", 0.45f);
  parameter(arrival_sync_min_approach_speed_, "arrival_sync_min_approach_speed", 0.1f);
  parameter(arrival_sync_time_margin_, "arrival_sync_time_margin", 0.5f);
  if (!std::isfinite(arrival_sync_weight_) || arrival_sync_weight_ < 0.0f ||
    !std::isfinite(arrival_sync_distance_) || arrival_sync_distance_ < 0.0f ||
    !std::isfinite(arrival_sync_yaw_tolerance_) || arrival_sync_yaw_tolerance_ < 0.0f ||
    !std::isfinite(arrival_sync_rotation_speed_) || arrival_sync_rotation_speed_ <= 0.0f ||
    !std::isfinite(arrival_sync_min_approach_speed_) || arrival_sync_min_approach_speed_ <= 0.0f ||
    !std::isfinite(arrival_sync_time_margin_) || arrival_sync_time_margin_ < 0.0f)
  {
    throw std::invalid_argument(
            "FinalGoalHeadingCritic requires finite nonnegative arrival sync parameters "
            "and positive rotation / minimum approach speeds");
  }
  RCLCPP_INFO(
    logger_, "FinalGoalHeadingCritic: range %.2f m, heading weight %.2f, "
    "arrival sync weight %.2f / distance %.2f m",
    threshold_, weight_, arrival_sync_weight_, arrival_sync_distance_);
}

void FinalGoalHeadingCritic::score(CriticData & data)
{
  if (!enabled_ || weight_ <= 0.0f) {
    return;
  }
  const auto & current = data.state.pose.pose.position;
  const auto & goal = data.goal;
  const float distance = std::hypot(current.x - goal.position.x, current.y - goal.position.y);
  if (distance > threshold_) {
    return;
  }

  const auto & q = goal.orientation;
  const float yaw = static_cast<float>(std::atan2(
      2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)));
  const auto difference = xt::eval(data.trajectories.yaws - yaw);
  const auto wrapped = xt::eval(xt::atan2(xt::sin(difference), xt::cos(difference)));
  const auto mean_error = xt::eval(xt::mean(xt::abs(wrapped), {1}));
  data.costs += xt::pow(mean_error * weight_, power_);

  if (arrival_sync_weight_ <= 0.0f) {
    return;
  }
  const auto & current_q = data.state.pose.pose.orientation;
  const float current_yaw = static_cast<float>(std::atan2(
      2.0 * (current_q.w * current_q.z + current_q.x * current_q.y),
      1.0 - 2.0 * (current_q.y * current_q.y + current_q.z * current_q.z)));
  const float initial_error = std::abs(std::atan2(
      std::sin(current_yaw - yaw), std::cos(current_yaw - yaw)));
  const float heading_budget = std::max(initial_error - arrival_sync_yaw_tolerance_, 0.0f);
  if (heading_budget <= 0.0f) {
    return;
  }

  // Plan translation from the time available for rotation, independently of
  // each sampled trajectory's yaw. Coupling to sampled yaw penalized even
  // useful low-speed translation when rotation stalled during wheel alignment.
  const float rotation_time = heading_budget / arrival_sync_rotation_speed_ +
    arrival_sync_time_margin_;
  const float approach_speed = std::max(
    std::max(distance - arrival_sync_distance_, 0.0f) / rotation_time,
    arrival_sync_min_approach_speed_);
  const auto dx = xt::eval(data.trajectories.x - static_cast<float>(goal.position.x));
  const auto dy = xt::eval(data.trajectories.y - static_cast<float>(goal.position.y));
  const auto predicted_distance = xt::eval(xt::sqrt(dx * dx + dy * dy));
  const auto elapsed = xt::eval(xt::arange<float>(
      1.0f, static_cast<float>(data.trajectories.yaws.shape()[1]) + 1.0f) * data.model_dt);
  const auto minimum_distance = xt::eval(xt::maximum(distance - approach_speed * elapsed, 0.0f));
  const auto early_approach = xt::eval(xt::maximum(minimum_distance - predicted_distance, 0.0f));
  const auto mean_early_approach = xt::eval(xt::mean(early_approach, {1}));
  data.costs += xt::pow(mean_early_approach * arrival_sync_weight_, power_);
}

}  // namespace mppi::critics

PLUGINLIB_EXPORT_CLASS(
  mppi::critics::FinalGoalHeadingCritic, mppi::critics::CriticFunction)
