#pragma once

#include "nav2_mppi_controller/critics/goal_critic.hpp"
#include "nav2_mppi_controller/critics/path_follow_critic.hpp"

namespace mppi::critics
{
class RouteGoalCritic : public GoalCritic
{
public:
  void score(CriticData & data) override;
};

class RoutePathFollowCritic : public PathFollowCritic
{
public:
  void initialize() override;
  void score(CriticData & data) override;

private:
  float switch_distance_m_{0.0F};
};
}  // namespace mppi::critics
