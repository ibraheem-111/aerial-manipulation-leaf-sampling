#include <cmath>
#include <stdexcept>

#include <gtest/gtest.h>

#include "aerial_contact_gazebo/aero_model.hpp"

namespace
{
aerial_contact_gazebo::AeroParameters BaseParameters()
{
  return {
    0.40, 0.10, 1.225, 1.10, 0.10, 0.20, 0.0, 0.0, 40.0, 0.80, 20, 1.0};
}
}  // namespace

TEST(AeroModel, ZeroThrustProducesZeroAirAndAeroTorque)
{
  auto parameters = BaseParameters();
  parameters.thrustTotal = 0.0;

  const auto result = aerial_contact_gazebo::ComputeAero(parameters, 0.2, 0.0);

  EXPECT_DOUBLE_EQ(result.torque, 0.0);
  EXPECT_DOUBLE_EQ(result.meanAirSpeed, 0.0);
}

TEST(AeroModel, StationaryHorizontalPanelMatchesHandIntegratedUniformDrag)
{
  auto parameters = BaseParameters();
  parameters.rotorRadius = 1.0e6;
  parameters.rotorArm = 0.0;
  parameters.radialSpread = 1.0e6;
  parameters.panels = 1000;

  const auto result = aerial_contact_gazebo::ComputeAero(parameters, 0.0, 0.0);
  const double inducedVelocity =
    4.0 * std::sqrt(10.0 / (2.0 * 1.225 * M_PI * 1.0e12));
  const double expectedTorque =
    0.25 * 1.225 * 1.10 * 0.10 * inducedVelocity * inducedVelocity * 0.40 * 0.40;

  EXPECT_NEAR(result.torque, expectedTorque, std::abs(expectedTorque) * 3.0e-4);
}

TEST(AeroModel, PanelAtOrBelowRotorPlaneIsRejected)
{
  auto parameters = BaseParameters();
  parameters.hingeHeight = 0.0;

  EXPECT_THROW(
    aerial_contact_gazebo::ComputeAero(parameters, 0.0, 0.0),
    std::domain_error);
}

TEST(AeroModel, NonFiniteStateIsRejected)
{
  const auto parameters = BaseParameters();

  EXPECT_THROW(
    aerial_contact_gazebo::ComputeAero(
      parameters, std::numeric_limits<double>::quiet_NaN(), 0.0),
    std::invalid_argument);
}

TEST(AeroModel, PulseUsesHalfOpenTimeInterval)
{
  EXPECT_DOUBLE_EQ(aerial_contact_gazebo::PulseTorque(0.99, 1.0, 0.2, 0.03), 0.0);
  EXPECT_DOUBLE_EQ(aerial_contact_gazebo::PulseTorque(1.0, 1.0, 0.2, 0.03), 0.03);
  EXPECT_DOUBLE_EQ(aerial_contact_gazebo::PulseTorque(1.199, 1.0, 0.2, 0.03), 0.03);
  EXPECT_DOUBLE_EQ(aerial_contact_gazebo::PulseTorque(1.2, 1.0, 0.2, 0.03), 0.0);
}
