#ifndef FFW_NAVIGATION__FINAL_GOAL_HEADING_CRITIC_HPP_
#define FFW_NAVIGATION__FINAL_GOAL_HEADING_CRITIC_HPP_

#include "nav2_mppi_controller/critic_function.hpp"

namespace mppi::critics
{

// Uses the full goal in the costmap frame, independently of the cropped path.
class FinalGoalHeadingCritic : public CriticFunction
{
public:
  void initialize() override;
  void score(CriticData & data) override;

protected:
  float weight_{4.0f};
  float threshold_{4.5f};
  unsigned int power_{1};
  // Optional soft constraint coupling approach progress to heading progress.
  float arrival_sync_weight_{0.0f};
  float arrival_sync_distance_{0.3f};
  float arrival_sync_yaw_tolerance_{0.1f};
  float arrival_sync_rotation_speed_{0.45f};
  float arrival_sync_min_approach_speed_{0.1f};
  float arrival_sync_time_margin_{0.5f};
};

}  // namespace mppi::critics

#endif  // FFW_NAVIGATION__FINAL_GOAL_HEADING_CRITIC_HPP_
