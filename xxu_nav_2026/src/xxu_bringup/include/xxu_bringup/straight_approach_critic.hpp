#pragma once

#include "nav2_mppi_controller/critic_function.hpp"

namespace mppi::critics
{
class StraightApproachCritic : public CriticFunction
{
public:
  void initialize() override;
  void score(CriticData & data) override;

private:
  float weight_{7.0F};
  float braking_mps2_{0.7F};
  float stopping_margin_m_{0.055F};
  float speed_limit_mps_{0.5F};
};
}  // namespace mppi::critics
