#include "ffw_navigation/final_goal_heading_critic.hpp"

#include <cmath>
#include <stdexcept>
#include "pluginlib/class_loader.hpp"
#include "nav2_mppi_controller/critics/goal_angle_critic.hpp"

#define CHECK(condition) do { if (!(condition)) throw std::runtime_error(#condition); } while (false)

class TestCritic : public mppi::critics::FinalGoalHeadingCritic
{
public:
  TestCritic() {enabled_ = true;}
  void disable() {enabled_ = false;}
  void synchronize(bool enabled) {arrival_sync_weight_ = enabled ? 12.0f : 0.0f;}
};

// Exercise the installed binary with tensors built here to catch ABI mismatches.
class StockCritic : public mppi::critics::GoalAngleCritic
{
public:
  StockCritic()
  {
    enabled_ = true;
    weight_ = 4.0f;
    power_ = 1;
    threshold_to_consider_ = 4.5f;
  }
};

int main()
{
  // Check discovery as well as scoring; the class must be loadable by MPPI.
  pluginlib::ClassLoader<mppi::critics::CriticFunction> loader(
    "nav2_mppi_controller", "mppi::critics::CriticFunction");
  const auto loaded = loader.createSharedInstance("mppi::critics::FinalGoalHeadingCritic");
  CHECK(loaded != nullptr);

  TestCritic critic;
  mppi::models::State state;
  mppi::models::Trajectories trajectories;
  mppi::models::Path cropped;
  state.reset(2, 3);
  trajectories.reset(2, 3);
  cropped.reset(3);  // Local path points face 0; final goal faces 90 degrees.
  geometry_msgs::msg::Pose goal;
  goal.position.x = 3.0;
  goal.orientation.z = std::sin(M_PI / 4);
  goal.orientation.w = std::cos(M_PI / 4);
  for (size_t t = 0; t < 3; ++t) {
    trajectories.yaws(1, t) = M_PI / 2;
  }
  auto costs = xt::zeros<float>({2});
  xt::xtensor<float, 1> scores = costs;
  float dt = 0.05f;
  mppi::CriticData data{
    state, trajectories, cropped, goal, scores, dt, false, nullptr, nullptr,
    std::nullopt, std::nullopt};
  StockCritic stock;
  stock.score(data);
  CHECK(scores(0) < 0.001f);
  CHECK(scores(1) > 6.0f);
  scores.fill(0.0f);
  critic.score(data);
  CHECK(scores(0) > 6.0f);
  CHECK(scores(1) < 0.001f);
  const float unchanged = scores(0);
  cropped.yaws.fill(-0.7f);
  scores.fill(0.0f);
  critic.score(data);
  CHECK(std::abs(scores(0) - unchanged) < 0.001f);

  // The shortest angular error must cross +/- pi without a full-turn penalty.
  const double heading = M_PI - 0.01;
  goal.orientation.z = std::sin(heading / 2);
  goal.orientation.w = std::cos(heading / 2);
  for (size_t t = 0; t < 3; ++t) {
    trajectories.yaws(0, t) = -M_PI + 0.01;
    trajectories.yaws(1, t) = 0.0f;
  }
  scores.fill(0.0f);
  critic.score(data);
  CHECK(scores(0) < 0.1f);
  CHECK(scores(1) > 12.0f);

  state.pose.pose.position.x = 10.0;
  scores.fill(0.0f);
  critic.score(data);
  CHECK(scores(0) == 0.0f && scores(1) == 0.0f);
  state.pose.pose.position.x = 0.0;
  critic.disable();
  critic.score(data);
  CHECK(scores(0) == 0.0f && scores(1) == 0.0f);

  // A short 180-degree approach must prefer translating slowly enough to
  // keep up with the same achievable rotation, rather than arriving early.
  TestCritic synchronized;
  dt = 0.5f;
  state.pose.pose.orientation.w = 1.0;
  goal.position.x = 1.7;
  goal.orientation.z = 1.0;
  goal.orientation.w = 0.0;
  for (size_t t = 0; t < 3; ++t) {
    const float seconds = 0.5f * (t + 1);
    trajectories.x(0, t) = 0.35f * seconds;
    trajectories.x(1, t) = 0.20f * seconds;
    trajectories.yaws(0, t) = trajectories.yaws(1, t) = 0.45f * seconds;
  }
  scores.fill(0.0f);
  synchronized.score(data);
  CHECK(std::abs(scores(0) - scores(1)) < 0.001f);
  synchronized.synchronize(true);
  scores.fill(0.0f);
  synchronized.score(data);
  CHECK(scores(0) > scores(1) + 1.0f);

  // At a longer distance the same fast translation is compatible with the
  // rotation budget, so synchronization must not impose a blanket slowdown.
  goal.position.x = 3.5;
  scores.fill(0.0f);
  synchronized.score(data);
  CHECK(std::abs(scores(0) - scores(1)) < 0.001f);

  // Direction wrapping must give the same schedule clockwise and anticlockwise.
  goal.position.x = 1.7;
  scores.fill(0.0f);
  synchronized.score(data);
  const auto anticlockwise = scores;
  trajectories.yaws *= -1.0f;
  scores.fill(0.0f);
  synchronized.score(data);
  CHECK(std::abs(scores(0) - anticlockwise(0)) < 0.001f);
  CHECK(std::abs(scores(1) - anticlockwise(1)) < 0.001f);

  // Even without predicted yaw progress, a slow forward approach must have
  // no synchronization penalty relative to standing still. Otherwise the
  // new cost itself can encourage waiting while steering catches up.
  goal.position.x = 0.32;
  trajectories.yaws.fill(0.0f);
  for (size_t t = 0; t < 3; ++t) {
    trajectories.x(0, t) = 0.0f;
    trajectories.x(1, t) = 0.09f * dt * (t + 1);
  }
  scores.fill(0.0f);
  synchronized.score(data);
  CHECK(std::abs(scores(0) - scores(1)) < 0.001f);

  // A position-only goal must not acquire an arrival synchronization penalty.
  goal.orientation.z = 0.0;
  goal.orientation.w = 1.0;
  trajectories.yaws.fill(0.0f);
  scores.fill(0.0f);
  synchronized.score(data);
  CHECK(scores(0) == 0.0f && scores(1) == 0.0f);

  // A zero-distance 180-degree goal still permits rotation in place, without
  // NaNs, a retreat requirement, or an added synchronization penalty.
  goal.position.x = 0.0;
  goal.orientation.z = 1.0;
  goal.orientation.w = 0.0;
  trajectories.x.fill(0.0f);
  trajectories.yaws.fill(0.5f);
  synchronized.synchronize(false);
  scores.fill(0.0f);
  synchronized.score(data);
  const auto rotation_only = scores;
  synchronized.synchronize(true);
  scores.fill(0.0f);
  synchronized.score(data);
  CHECK(std::isfinite(scores(0)) && std::isfinite(scores(1)));
  CHECK(std::abs(scores(0) - rotation_only(0)) < 0.001f);
  CHECK(std::abs(scores(1) - rotation_only(1)) < 0.001f);
}
