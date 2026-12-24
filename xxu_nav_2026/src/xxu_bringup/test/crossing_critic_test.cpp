#include <limits>
#include <gtest/gtest.h>
#include <pluginlib/class_loader.hpp>

#include "xxu_bringup/crossing_critic.hpp"

namespace
{
using Critic = mppi::critics::CrossingCritic;
class CrossingTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    grid.header.frame_id = "map";
    grid.info.resolution = 0.05F;
    grid.info.width = 120;
    grid.info.height = 100;
    grid.info.origin.orientation.w = 1.0;
    grid.data.assign(120 * 100, 0);
    scan.header.frame_id = "base_link";
    scan.angle_min = -0.02F;
    scan.angle_increment = 0.01F;
    scan.range_min = 0.5F;
    scan.range_max = 10.0F;
    scan.ranges.assign(5, 1.8F);
    pose.position.x = 2.0;
    pose.position.y = 2.0;
    pose.orientation.w = 1.0;
  }

  Critic::Grid grid;
  Critic::Scan scan;
  geometry_msgs::msg::Pose pose;
};

TEST_F(CrossingTest, StaticReturnDoesNotTriggerExtraYield)
{
  EXPECT_TRUE(Critic::crossingOffsetM(grid, scan, pose, 0.0));
  grid.data[40 * 120 + 76] = 100;
  EXPECT_FALSE(Critic::crossingOffsetM(grid, scan, pose, 0.0));
  grid.data[40 * 120 + 76] = -1;
  EXPECT_FALSE(Critic::crossingOffsetM(grid, scan, pose, 0.0));
}

TEST_F(CrossingTest, RejectsSparseRearAndInvalidReturns)
{
  EXPECT_FALSE(Critic::crossingOffsetM(grid, scan, pose, 3.14));
  scan.ranges = {1.8F, 1.8F, std::numeric_limits<float>::infinity(), 0.1F, 4.0F};
  EXPECT_FALSE(Critic::crossingOffsetM(grid, scan, pose, 0.0));
  scan.ranges.assign(5, 1.8F);
  scan.header.frame_id = "lidar";
  EXPECT_FALSE(Critic::crossingOffsetM(grid, scan, pose, 0.0));
  scan.header.frame_id = "base_link";
  grid.data.clear();
  EXPECT_FALSE(Critic::crossingOffsetM(grid, scan, pose, 0.0));
}

TEST(CrossingPlugin, Loads)
{
  pluginlib::ClassLoader<mppi::critics::CriticFunction> loader("nav2_mppi_controller",
                                                               "mppi::critics::CriticFunction");
  EXPECT_NE(loader.createSharedInstance("mppi::critics::CrossingCritic"), nullptr);
}
}  // namespace
