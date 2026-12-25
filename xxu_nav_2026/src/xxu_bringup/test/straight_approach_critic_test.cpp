#include <gtest/gtest.h>
#include <pluginlib/class_loader.hpp>

#include <cmath>
#include <cstddef>
#include <stdexcept>

#include "xxu_bringup/straight_approach_critic.hpp"

namespace
{
class TestApproachCritic : public mppi::critics::StraightApproachCritic
{
public:
  void configure(mppi::ParametersHandler & handler)
  {
    parent_name_ = "FollowPath";
    name_ = "FollowPath.StraightApproachCritic";
    parameters_handler_ = &handler;
    enabled_ = true;
    initialize();
  }
};

class ApproachTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    rclcpp::init(0, nullptr);
  }
  static void TearDownTestSuite()
  {
    rclcpp::shutdown();
  }

  void SetUp() override
  {
    critic.configure(handler);
    state.reset(2, 16);
    trajectories.reset(2, 16);
    path.reset(3);
    setRoute(1.0F, 0.0F);
  }

  // Trajectory 0 holds position. Trajectory 1 moves toward the goal at 0.5 m/s.
  void setRoute(float x, float y)
  {
    goal.position.x = x;
    goal.position.y = y;
    path.x(1) = x / 2;
    path.y(1) = y / 2;
    path.x(2) = x;
    path.y(2) = y;
    const float scale = 0.5F * dt / std::hypot(x, y);
    for (std::size_t j = 0; j < 16; ++j) {
      trajectories.x(1, j) = x * scale * (j + 1);
      trajectories.y(1, j) = y * scale * (j + 1);
    }
  }

  void score(bool failed = false)
  {
    costs.fill(0.0F);
    mppi::CriticData data{state,        trajectories, path,
                          goal,         costs,        dt,
                          failed,       nullptr,      std::make_shared<mppi::OmniMotionModel>(),
                          std::nullopt, std::nullopt};
    critic.score(data);
  }

  rclcpp_lifecycle::LifecycleNode::SharedPtr node =
    std::make_shared<rclcpp_lifecycle::LifecycleNode>("approach_test");
  mppi::ParametersHandler handler{node};
  TestApproachCritic critic;
  mppi::models::State state;
  mppi::models::Trajectories trajectories;
  mppi::models::Path path;
  geometry_msgs::msg::Pose goal;
  xt::xtensor<float, 1> costs = xt::zeros<float>({2});
  float dt{0.025F};
};

TEST_F(ApproachTest, PrefersProgressUntilBrakingInAllDirections)
{
  for (float direction : {-1.0F, 1.0F}) {
    setRoute(direction, 0.0F);
    score();
    EXPECT_LT(costs(1), costs(0));
    setRoute(0.0F, direction);
    score();
    EXPECT_LT(costs(1), costs(0));
    setRoute(direction * 0.04F, 0.0F);
    score();
    EXPECT_GT(costs(1), costs(0));
  }
}

TEST_F(ApproachTest, SkipsDetoursTruncatedPathsReversalsAndFailures)
{
  path.y(1) = 0.3F;
  score();
  EXPECT_EQ(costs(0), 0.0F);
  path.y(1) = 0.0F;
  path.x(2) = 0.7F;
  score();
  EXPECT_EQ(costs(0), 0.0F);
  path.x(2) = 1.0F;
  path.x(1) = 1.4F;
  score();
  EXPECT_EQ(costs(0), 0.0F);
  setRoute(1.0F, 0.0F);
  score(true);
  EXPECT_EQ(costs(0), 0.0F);
  setRoute(3.0F, 0.0F);
  score();
  EXPECT_EQ(costs(0), 0.0F);
}

TEST_F(ApproachTest, PreservesCollisionCostAndIgnoresLateTrajectoryChanges)
{
  trajectories.x(1, 15) = -5.0F;
  costs(1) = 100000.0F;
  mppi::CriticData data{state,        trajectories, path,
                        goal,         costs,        dt,
                        false,        nullptr,      std::make_shared<mppi::OmniMotionModel>(),
                        std::nullopt, std::nullopt};
  critic.score(data);
  EXPECT_EQ(costs(1), 100000.0F);
  EXPECT_GT(costs(0), 0.0F);
}

TEST_F(ApproachTest, RejectsInvalidBraking)
{
  rclcpp::NodeOptions options;
  options.append_parameter_override("FollowPath.StraightApproachCritic.braking_mps2", -0.1);
  auto invalid_node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("bad_braking", options);
  mppi::ParametersHandler invalid_handler(invalid_node);
  EXPECT_THROW(critic.configure(invalid_handler), std::invalid_argument);
}

TEST_F(ApproachTest, Nav2LoadsPlugin)
{
  pluginlib::ClassLoader<mppi::critics::CriticFunction> loader("nav2_mppi_controller",
                                                               "mppi::critics::CriticFunction");
  EXPECT_NE(loader.createSharedInstance("mppi::critics::StraightApproachCritic"), nullptr);
}
}  // namespace
