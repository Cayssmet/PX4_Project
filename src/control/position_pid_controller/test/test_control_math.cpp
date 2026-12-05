#include <gtest/gtest.h>

#include <cmath>

#include "position_pid_controller/control_math.hpp"

namespace ppc = position_pid_controller;

TEST(ControlMath, PlanarMinimumSpeedKeepsPidDirection)
{
  const auto command = ppc::apply_planar_speed_limits(
    0.03, 0.04, 3.0, 4.0, 0.15, 0.80);
  EXPECT_NEAR(command.x, 0.09, 1.0e-12);
  EXPECT_NEAR(command.y, 0.12, 1.0e-12);
  EXPECT_NEAR(std::hypot(command.x, command.y), 0.15, 1.0e-12);
}

TEST(ControlMath, ZeroPidOutputFallsBackToPositionErrorDirection)
{
  const auto command = ppc::apply_planar_speed_limits(
    0.0, 0.0, 3.0, 4.0, 0.15, 0.80);
  EXPECT_NEAR(command.x, 0.09, 1.0e-12);
  EXPECT_NEAR(command.y, 0.12, 1.0e-12);
}

TEST(ControlMath, PlanarMaximumLimitUsesVectorMagnitude)
{
  const auto command = ppc::apply_planar_speed_limits(
    3.0, 4.0, 3.0, 4.0, 0.15, 0.80);
  EXPECT_NEAR(command.x, 0.48, 1.0e-12);
  EXPECT_NEAR(command.y, 0.64, 1.0e-12);
  EXPECT_NEAR(std::hypot(command.x, command.y), 0.80, 1.0e-12);
}

TEST(ControlMath, BodyCommandRotatesToMap)
{
  constexpr double pi = 3.14159265358979323846;

  const auto facing_map_x = ppc::body_command_to_map(0.4, -0.2, 0.0);
  EXPECT_NEAR(facing_map_x.x, 0.4, 1.0e-12);
  EXPECT_NEAR(facing_map_x.y, -0.2, 1.0e-12);

  // 机头朝 map +y 时，机体向前对应 map +y，机体向左对应 map -x。
  const auto facing_map_y = ppc::body_command_to_map(0.4, 0.2, pi / 2.0);
  EXPECT_NEAR(facing_map_y.x, -0.2, 1.0e-12);
  EXPECT_NEAR(facing_map_y.y, 0.4, 1.0e-12);
}

TEST(ControlMath, BodyCommandRejectsInvalidNumber)
{
  EXPECT_THROW(
    ppc::body_command_to_map(NAN, 0.0, 0.0),
    std::invalid_argument);
}

TEST(ControlMath, YawWrapUsesShortestDirectionAcrossPi)
{
  constexpr double pi = 3.14159265358979323846;
  const double current = 179.0 * pi / 180.0;
  const double target = -179.0 * pi / 180.0;
  // 从 +179 度到 -179 度的最短方向是正向约 2 度，而不是反向 358 度。
  EXPECT_NEAR(ppc::wrap_angle(target - current), 2.0 * pi / 180.0, 1.0e-12);
}

TEST(ControlMath, HysteresisPreventsRepeatedStartStop)
{
  ppc::HysteresisHold hold(0.10, 0.15);
  EXPECT_FALSE(hold.update(0.20));
  EXPECT_TRUE(hold.update(0.10));
  EXPECT_TRUE(hold.update(0.12));
  EXPECT_TRUE(hold.update(0.15));
  EXPECT_FALSE(hold.update(0.151));
  EXPECT_FALSE(hold.update(0.12));
  EXPECT_TRUE(hold.update(0.09));
}

TEST(ControlMath, InvalidSpeedLimitsThrow)
{
  EXPECT_THROW(
    ppc::apply_planar_speed_limits(0.0, 0.0, 1.0, 0.0, 0.8, 0.1),
    std::invalid_argument);
}

TEST(ControlMath, AccelLimitPassesThroughSmallChange)
{
  const auto command = ppc::apply_planar_accel_limit(
    0.10, 0.20, 0.15, 0.20, 1.0, 0.10);
  EXPECT_NEAR(command.x, 0.15, 1.0e-12);
  EXPECT_NEAR(command.y, 0.20, 1.0e-12);
}

TEST(ControlMath, AccelLimitClampsStraightAcceleration)
{
  // dv=1 m/s 但一个周期最多只允许 0.5*0.2=0.1 m/s。
  const auto command = ppc::apply_planar_accel_limit(
    0.0, 0.0, 1.0, 0.0, 0.5, 0.2);
  EXPECT_NEAR(command.x, 0.1, 1.0e-12);
  EXPECT_NEAR(command.y, 0.0, 1.0e-12);
}

TEST(ControlMath, AccelLimitClampsDiagonalByVectorMagnitude)
{
  // dv=(3,4) 模长 5，缩放系数 0.5/5=0.1 => (0.3,0.4)。
  const auto command = ppc::apply_planar_accel_limit(
    0.0, 0.0, 3.0, 4.0, 0.5, 1.0);
  EXPECT_NEAR(command.x, 0.3, 1.0e-12);
  EXPECT_NEAR(command.y, 0.4, 1.0e-12);
  EXPECT_NEAR(std::hypot(command.x, command.y), 0.5, 1.0e-12);
}

TEST(ControlMath, AccelLimitRampsTowardsZeroWhenBraking)
{
  const auto command = ppc::apply_planar_accel_limit(
    0.30, 0.40, 0.0, 0.0, 0.35, 0.05);
  // 原模长 0.5，本周期只允许减少 0.0175。
  EXPECT_NEAR(std::hypot(command.x, command.y), 0.4825, 1.0e-12);
  EXPECT_LT(command.x, 0.30);
  EXPECT_LT(command.y, 0.40);
}

TEST(ControlMath, AccelLimitExactBoundaryAdoptsTarget)
{
  // dv 恰好等于 max_accel*dt 时不需要缩放。
  const auto command = ppc::apply_planar_accel_limit(
    0.0, 0.0, 0.1, 0.0, 0.5, 0.2);
  EXPECT_DOUBLE_EQ(command.x, 0.1);
  EXPECT_DOUBLE_EQ(command.y, 0.0);
}

TEST(ControlMath, AccelLimitRejectsInvalidArguments)
{
  EXPECT_THROW(
    ppc::apply_planar_accel_limit(NAN, 0.0, 0.1, 0.0, 0.5, 0.1),
    std::invalid_argument);
  EXPECT_THROW(
    ppc::apply_planar_accel_limit(0.0, 0.0, INFINITY, 0.0, 0.5, 0.1),
    std::invalid_argument);
  EXPECT_THROW(
    ppc::apply_planar_accel_limit(0.0, 0.0, 0.1, 0.0, 0.0, 0.1),
    std::invalid_argument);
  EXPECT_THROW(
    ppc::apply_planar_accel_limit(0.0, 0.0, 0.1, 0.0, 0.5, 0.0),
    std::invalid_argument);
}
