#include "xxu_bringup/straight_approach_critic.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <string>

#include "pluginlib/class_list_macros.hpp"

namespace mppi::critics
{
namespace
{
constexpr float kPreviewSeconds = 0.30F;
constexpr float kMaxApproachM = 2.4F;
constexpr float kMinApproachM = 0.01F;
constexpr float kMaxPathDeviationM = 0.10F;
constexpr float kMaxEndpointErrorM = 0.08F;

bool straightPathToGoal(const CriticData & data, double unit_x, double unit_y)
{
  const auto & path = data.path;
  const auto & goal = data.goal.position;
  const auto & start = data.state.pose.pose.position;
  if (path.x.size() < 2 || path.y.size() != path.x.size()) {
    return false;
  }
  const auto end_error = std::hypot(goal.x - path.x.back(), goal.y - path.y.back());
  if (!(end_error <= kMaxEndpointErrorM)) {
    return false;
  }
  // A cropped path, detour or reversal must not be rewarded for taking a shortcut.
  double furthest_m = 0.0;
  for (std::size_t index = 0; index < path.x.size(); ++index) {
    const double x = path.x(index) - start.x;
    const double y = path.y(index) - start.y;
    const double lateral_m = x * unit_y - y * unit_x;
    const double progress_m = x * unit_x + y * unit_y;
    if (!(std::abs(lateral_m) <= kMaxPathDeviationM) ||
        progress_m < furthest_m - kMaxPathDeviationM) {
      return false;
    }
    furthest_m = std::max(furthest_m, progress_m);
  }
  return true;
}
}  // namespace

void StraightApproachCritic::initialize()
{
  auto get = parameters_handler_->getParamGetter(name_);
  get(weight_, "cost_weight", 7.0F, ParameterType::Static);
  get(braking_mps2_, "braking_mps2", 0.7F, ParameterType::Static);
  get(stopping_margin_m_, "stopping_margin_m", 0.055F, ParameterType::Static);
  auto controller = parameters_handler_->getParamGetter(parent_name_);
  std::string model;
  float forward_mps;
  float reverse_mps;
  float lateral_mps;
  controller(model, "motion_model", std::string("Omni"), ParameterType::Static);
  controller(forward_mps, "vx_max", 0.5F, ParameterType::Static);
  controller(reverse_mps, "vx_min", -0.5F, ParameterType::Static);
  controller(lateral_mps, "vy_max", 0.5F, ParameterType::Static);
  for (const float limit : {forward_mps, -reverse_mps, lateral_mps, braking_mps2_}) {
    if (!std::isfinite(limit) || limit <= 0.0F) {
      throw std::invalid_argument(
        "StraightApproachCritic requires positive finite speed and braking limits");
    }
  }
  speed_limit_mps_ = std::min({forward_mps, -reverse_mps, lateral_mps});
  const bool valid_margin = std::isfinite(stopping_margin_m_) && stopping_margin_m_ >= 0.0F &&
                            stopping_margin_m_ < kMaxApproachM;
  if (model != "Omni" || !valid_margin || !std::isfinite(weight_) || weight_ < 0.0F) {
    throw std::invalid_argument("Invalid StraightApproachCritic model, stopping margin or weight");
  }
}

void StraightApproachCritic::score(CriticData & data)
{
  if (!enabled_ || data.fail_flag || weight_ == 0.0F) {
    return;
  }
  const auto & start = data.state.pose.pose.position;
  const auto & goal = data.goal.position;
  const double dx = goal.x - start.x;
  const double dy = goal.y - start.y;
  const double distance_m = std::hypot(dx, dy);
  if (!(distance_m >= kMinApproachM && distance_m <= kMaxApproachM)) {
    return;
  }
  const double unit_x = dx / distance_m;
  const double unit_y = dy / distance_m;
  if (!straightPathToGoal(data, unit_x, unit_y)) {
    return;
  }
  const auto & trajectories = data.trajectories;
  const float dt = data.model_dt;
  if (!std::isfinite(dt) || dt <= 0.0F || trajectories.x.shape()[1] == 0) {
    return;
  }
  const auto steps = std::min<std::size_t>(trajectories.x.shape()[1],
                                           std::max(1L, std::lround(kPreviewSeconds / dt)));
  for (std::size_t i = 0; i < data.costs.size(); ++i) {
    float previous_m = static_cast<float>(distance_m);
    float cost = 0.0F;
    for (std::size_t j = 0; j < steps; ++j) {
      // Project world-frame positions so forward, reverse and strafe use the same rule.
      const float remaining_m = static_cast<float>((goal.x - trajectories.x(i, j)) * unit_x +
                                                   (goal.y - trajectories.y(i, j)) * unit_y);
      const float speed_mps = (previous_m - remaining_m) / dt;
      const float braking_distance_m = std::max(0.0F, previous_m - stopping_margin_m_);
      const float target_mps =
        std::min(speed_limit_mps_, std::sqrt(2.0F * braking_mps2_ * braking_distance_m));
      const float error_mps = speed_mps - target_mps;
      cost += error_mps * error_mps;
      previous_m = remaining_m;
    }
    data.costs(i) += weight_ * cost / static_cast<float>(steps);
  }
}
}  // namespace mppi::critics

PLUGINLIB_EXPORT_CLASS(mppi::critics::StraightApproachCritic, mppi::critics::CriticFunction)
