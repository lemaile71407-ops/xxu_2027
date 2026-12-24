#include "xxu_bringup/route_critics.hpp"

#include <cmath>
#include <cstddef>

#include "pluginlib/class_list_macros.hpp"

namespace mppi::critics
{
namespace
{
// MPPI crops the local path, so its arc length is a lower bound. Preserve
// Nav2's normal handoff on final approaches, including minor path jitter.
bool followingDetour(const CriticData & data, float switch_distance_m)
{
  const auto & path = data.path;
  const auto & start = data.state.pose.pose.position;
  const auto & goal = data.goal.position;
  const double direct_m = std::hypot(start.x - goal.x, start.y - goal.y);
  if (direct_m >= switch_distance_m || path.x.size() < 2 || path.x.size() != path.y.size()) {
    return false;
  }
  double length_m = 0.0;
  for (std::size_t index = 1; index < path.x.size(); ++index) {
    length_m += std::hypot(path.x(index) - path.x(index - 1), path.y(index) - path.y(index - 1));
    if (length_m > switch_distance_m && length_m > direct_m + 0.10) {
      return true;
    }
  }
  return false;
}
}  // namespace

void RouteGoalCritic::score(CriticData & data)
{
  if (!followingDetour(data, threshold_to_consider_)) {
    GoalCritic::score(data);
  }
}

void RoutePathFollowCritic::initialize()
{
  PathFollowCritic::initialize();
  switch_distance_m_ = threshold_to_consider_;
  // Apply the distance gate here so the stock scorer can handle return paths.
  threshold_to_consider_ = 0.0F;
}

void RoutePathFollowCritic::score(CriticData & data)
{
  const auto & start = data.state.pose.pose.position;
  const auto & goal = data.goal.position;
  const double direct_m = std::hypot(start.x - goal.x, start.y - goal.y);
  if (direct_m >= switch_distance_m_ || followingDetour(data, switch_distance_m_)) {
    PathFollowCritic::score(data);
  }
}
}  // namespace mppi::critics

PLUGINLIB_EXPORT_CLASS(mppi::critics::RouteGoalCritic, mppi::critics::CriticFunction)
PLUGINLIB_EXPORT_CLASS(mppi::critics::RoutePathFollowCritic, mppi::critics::CriticFunction)
