#include <gtest/gtest.h>
#include <pluginlib/class_loader.hpp>

#include "xxu_bringup/route_critics.hpp"

namespace
{
template <typename Critic>
class TestCritic : public Critic
{
public:
  void configure(mppi::ParametersHandler & handler, const std::string & name)
  {
    this->parent_name_ = "FollowPath";
    this->name_ = "FollowPath." + name;
    this->parameters_handler_ = &handler;
    this->enabled_ = true;
    this->initialize();
  }
};

TEST(RouteCritics, HandOffOnlyOnFinalLeg)
{
  rclcpp::init(0, nullptr);
  rclcpp::NodeOptions options;
  options.append_parameter_override("FollowPath.RouteGoalCritic.threshold_to_consider", 1.2);
  options.append_parameter_override("FollowPath.RoutePathFollowCritic.threshold_to_consider", 1.2);
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("route_test", options);
  mppi::ParametersHandler handler{node};
  TestCritic<mppi::critics::RouteGoalCritic> goal_critic;
  TestCritic<mppi::critics::RoutePathFollowCritic> path_critic;
  goal_critic.configure(handler, "RouteGoalCritic");
  path_critic.configure(handler, "RoutePathFollowCritic");
  mppi::models::State state;
  mppi::models::Trajectories trajectories;
  mppi::models::Path path;
  state.reset(2, 16);
  trajectories.reset(2, 16);
  path.reset(12);
  geometry_msgs::msg::Pose goal;
  goal.position.y = -0.85;
  xt::xtensor<float, 1> costs = xt::zeros<float>({2});
  float dt = 0.025F;
  mppi::CriticData data{state,
                        trajectories,
                        path,
                        goal,
                        costs,
                        dt,
                        false,
                        nullptr,
                        std::make_shared<mppi::OmniMotionModel>(),
                        std::vector<bool>(12, true),
                        1U};
  for (std::size_t i = 0; i < path.x.size(); ++i) {
    path.x(i) = 0.2F * i;
  }
  goal_critic.score(data);
  EXPECT_FLOAT_EQ(costs(0), 0.0F);
  path_critic.score(data);
  EXPECT_GT(costs(0), 0.0F);

  costs.fill(0.0F);
  for (std::size_t i = 0; i < path.x.size(); ++i) {
    path.x(i) = 0.0F;
    path.y(i) = -0.85F * i / 11.0F;
  }
  path_critic.score(data);
  EXPECT_FLOAT_EQ(costs(0), 0.0F);
  goal_critic.score(data);
  EXPECT_GT(costs(0), 0.0F);
  rclcpp::shutdown();
}

TEST(RouteCritics, Nav2LoadsBothPlugins)
{
  pluginlib::ClassLoader<mppi::critics::CriticFunction> loader("nav2_mppi_controller",
                                                               "mppi::critics::CriticFunction");
  EXPECT_NE(loader.createSharedInstance("mppi::critics::RouteGoalCritic"), nullptr);
  EXPECT_NE(loader.createSharedInstance("mppi::critics::RoutePathFollowCritic"), nullptr);
}
}  // namespace
