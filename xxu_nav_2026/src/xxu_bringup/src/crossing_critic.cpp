#include "xxu_bringup/crossing_critic.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "pluginlib/class_list_macros.hpp"
#include "tf2/utils.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace mppi::critics
{
namespace
{
// Leave time for a transverse vehicle to enter the travel corridor.
constexpr double kPreviewM = 2.75;
constexpr double kHalfWidthM = 1.95;
constexpr double kViewOffsetRad = 0.86;
constexpr double kMapMarginM = 0.20;
constexpr double kMaxScanAgeS = 0.20;

bool clearOnMap(const CrossingCritic::Grid & grid, double x_m, double y_m)
{
  const auto & info = grid.info;
  const double cell_x = (x_m - info.origin.position.x) / info.resolution;
  const double cell_y = (y_m - info.origin.position.y) / info.resolution;
  if (!(cell_x >= 0 && cell_x < info.width && cell_y >= 0 && cell_y < info.height)) {
    return false;
  }
  const int x = static_cast<int>(cell_x);
  const int y = static_cast<int>(cell_y);
  const int margin = static_cast<int>(std::ceil(kMapMarginM / info.resolution));
  if (x < margin || y < margin || x + margin >= static_cast<int>(info.width) ||
      y + margin >= static_cast<int>(info.height)) {
    return false;
  }
  for (int row = y - margin; row <= y + margin; ++row) {
    const auto start = static_cast<std::size_t>(row) * info.width + x - margin;
    for (int offset = 0; offset <= 2 * margin; ++offset) {
      if (grid.data[start + offset] != 0) {
        return false;
      }
    }
  }
  return true;
}
}  // namespace

void CrossingCritic::initialize()
{
  const auto node = parent_.lock();
  if (!node || costmap_ros_->getGlobalFrameID() != "map" ||
      costmap_ros_->getBaseFrameID() != "base_link") {
    throw std::invalid_argument("CrossingCritic requires a map-frame costmap and base_link");
  }
  const auto observations = observations_;
  map_subscription_ = node->create_subscription<Grid>(
    "map", rclcpp::QoS(1).transient_local(), [observations](Grid::ConstSharedPtr grid) {
      std::atomic_store(&observations->grid, std::move(grid));
    });
  scan_subscription_ = node->create_subscription<Scan>(
    "scan", rclcpp::SensorDataQoS(), [observations](Scan::ConstSharedPtr scan) {
      std::atomic_store(&observations->scan, std::move(scan));
    });
}

std::optional<double> CrossingCritic::crossingOffsetM(const Grid & grid, const Scan & scan,
                                                      const geometry_msgs::msg::Pose & pose,
                                                      double travel_yaw_rad)
{
  const auto & info = grid.info;
  if (grid.header.frame_id != "map" || scan.header.frame_id != "base_link" ||
      !(info.resolution >= 0.01) ||
      grid.data.size() != static_cast<std::size_t>(info.width) * info.height ||
      std::abs(tf2::getYaw(info.origin.orientation)) > 1e-5) {
    return std::nullopt;
  }
  if (!std::isfinite(scan.angle_min) || !std::isfinite(scan.angle_increment) ||
      !std::isfinite(travel_yaw_rad)) {
    return std::nullopt;
  }
  const double yaw = tf2::getYaw(pose.orientation);
  int hits = 0;
  double lateral_sum_m = 0.0;
  for (std::size_t i = 0; i < scan.ranges.size(); ++i) {
    const double range_m = scan.ranges[i];
    if (!(range_m >= scan.range_min && range_m <= scan.range_max && range_m < kPreviewM)) {
      continue;
    }
    const double angle = yaw + scan.angle_min + i * scan.angle_increment;
    const double forward_m = range_m * std::cos(angle - travel_yaw_rad);
    const double lateral_m = range_m * std::sin(angle - travel_yaw_rad);
    if (forward_m < 0.45 || std::abs(lateral_m) > kHalfWidthM) {
      continue;
    }
    const double x_m = pose.position.x + range_m * std::cos(angle);
    const double y_m = pose.position.y + range_m * std::sin(angle);
    if (clearOnMap(grid, x_m, y_m)) {
      ++hits;
      lateral_sum_m += lateral_m;
    }
  }
  if (hits < 3) {
    return std::nullopt;
  }
  return lateral_sum_m / hits;
}

void CrossingCritic::score(CriticData & data)
{
  if (!enabled_ || data.fail_flag || data.state.wz.shape()[1] == 0) {
    return;
  }
  const auto & pose = data.state.pose.pose;
  const double dx = data.goal.position.x - pose.position.x;
  const double dy = data.goal.position.y - pose.position.y;
  const double distance_m = std::hypot(dx, dy);
  const double heading = std::atan2(dy, dx);
  const double yaw = tf2::getYaw(pose.orientation);
  const double goal_yaw = tf2::getYaw(data.goal.orientation);
  const auto grid = std::atomic_load(&observations_->grid);
  const auto scan = std::atomic_load(&observations_->scan);
  const auto node = parent_.lock();
  bool yield = false;
  if (node && grid && scan) {
    const auto now = node->now();
    const double age_s = (now - rclcpp::Time(scan->header.stamp)).seconds();
    const auto offset_m = age_s >= 0.0 && age_s <= kMaxScanAgeS
                            ? crossingOffsetM(*grid, *scan, pose, heading)
                            : std::nullopt;
    const double gap_s = now.seconds() - last_hit_s_;
    if (gap_s < 0.0 || gap_s > 0.4) {
      entry_side_ = 0.0;
    }
    if (offset_m) {
      if (entry_side_ == 0.0) {
        entry_side_ = std::copysign(1.0, *offset_m);
      }
      last_hit_s_ = now.seconds();
      // Release the extra speed penalty once the crossing has passed the
      // travel axis. Nav2 collision scoring and the stop envelope stay active.
      yield = entry_side_ * offset_m.value() > -0.80;
    }
  }
  // Keep the low-return sector away from the direction of travel on long runs.
  // The original goal-angle critic handles the final alignment.
  const bool look_ahead = distance_m > 2.10 && std::cos(heading - yaw) > 0.0;
  const double target = look_ahead ? heading + kViewOffsetRad : goal_yaw;
  const double error = std::atan2(std::sin(target - yaw), std::cos(target - yaw));
  const bool turn = look_ahead || (distance_m > 0.5 && std::abs(error) > 0.12);
  if (!turn && !yield) {
    return;
  }
  const float rate = static_cast<float>(std::clamp(1.5 * error, -0.2, 0.2));
  const auto steps = std::min<std::size_t>(16, data.state.wz.shape()[1]);
  for (std::size_t i = 0; i < data.costs.size(); ++i) {
    float cost = 0.0F;
    for (std::size_t j = 0; j < steps; ++j) {
      if (turn) {
        cost += 28.0F * std::abs(data.state.wz(i, j) - rate);
      }
      if (yield) {
        const float speed = std::hypot(data.state.vx(i, j), data.state.vy(i, j));
        cost += 42.0F * std::max(0.0F, speed - 0.085F);
      }
    }
    data.costs(i) += cost / static_cast<float>(steps);
  }
}
}  // namespace mppi::critics

PLUGINLIB_EXPORT_CLASS(mppi::critics::CrossingCritic, mppi::critics::CriticFunction)
