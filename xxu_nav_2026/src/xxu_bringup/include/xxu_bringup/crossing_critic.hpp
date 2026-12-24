#pragma once

#include <memory>
#include <optional>

#include "nav2_mppi_controller/critic_function.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

namespace mppi::critics
{
class CrossingCritic : public CriticFunction
{
public:
  void initialize() override;
  void score(CriticData & data) override;

  using Grid = nav_msgs::msg::OccupancyGrid;
  using Scan = sensor_msgs::msg::LaserScan;
  static std::optional<double> crossingOffsetM(const Grid & grid, const Scan & scan,
                                               const geometry_msgs::msg::Pose & pose,
                                               double travel_yaw_rad);

private:
  double entry_side_{0.0};
  double last_hit_s_{-1.0};
  struct Observations {
    Grid::ConstSharedPtr grid;
    Scan::ConstSharedPtr scan;
  };
  std::shared_ptr<Observations> observations_{std::make_shared<Observations>()};
  rclcpp::Subscription<Grid>::SharedPtr map_subscription_;
  rclcpp::Subscription<Scan>::SharedPtr scan_subscription_;
};
}  // namespace mppi::critics
