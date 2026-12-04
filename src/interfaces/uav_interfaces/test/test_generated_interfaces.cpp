#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <limits>

#include "uav_interfaces/msg/car_command.hpp"
#include "uav_interfaces/msg/flight_command.hpp"
#include "uav_interfaces/msg/flight_status.hpp"
#include "uav_interfaces/msg/mission_status.hpp"
#include "uav_interfaces/msg/vision_command.hpp"
#include "uav_interfaces/msg/vision_state.hpp"

TEST(UavInterfaces, FlightStatusCarriesFullV4State)
{
  uav_interfaces::msg::FlightStatus status;
  status.header.frame_id = "px4";
  status.communication_ok = true;
  status.armed = true;
  status.in_offboard = true;
  status.main_mode = 6U;
  status.sub_mode = 0U;
  status.mode_name = "OFFBOARD";
  status.failsafe = false;
  status.landed = false;
  status.airborne = true;
  status.ev_healthy = true;
  status.pos_horiz_accuracy = 0.025F;
  status.current_height = 1.8F;
  status.vertical_velocity = -0.1F;
  status.height_valid = true;
  status.height_age_ms = 40U;
  status.manual_override_latched = false;
  status.last_ack_cmd = 176U;
  status.last_ack_result = 0U;

  EXPECT_TRUE(status.communication_ok);
  EXPECT_TRUE(status.in_offboard);
  EXPECT_EQ(status.main_mode, static_cast<std::uint8_t>(6U));
  EXPECT_EQ(status.mode_name, "OFFBOARD");
  EXPECT_TRUE(status.ev_healthy);
  EXPECT_FLOAT_EQ(status.current_height, 1.8F);
  EXPECT_EQ(status.height_age_ms, static_cast<std::uint16_t>(40U));
  EXPECT_EQ(status.last_ack_cmd, static_cast<std::uint16_t>(176U));
  EXPECT_FALSE(status.manual_override_latched);
}

TEST(UavInterfaces, FlightCommandConstantsAreStable)
{
  using FlightCommand = uav_interfaces::msg::FlightCommand;
  EXPECT_EQ(FlightCommand::CMD_NONE, static_cast<std::uint8_t>(0U));
  EXPECT_EQ(FlightCommand::CMD_PREARM_STREAM, static_cast<std::uint8_t>(1U));
  EXPECT_EQ(FlightCommand::CMD_SET_OFFBOARD, static_cast<std::uint8_t>(2U));
  EXPECT_EQ(FlightCommand::CMD_ARM, static_cast<std::uint8_t>(3U));
  EXPECT_EQ(FlightCommand::CMD_LAND, static_cast<std::uint8_t>(4U));
  EXPECT_EQ(FlightCommand::CMD_DISARM, static_cast<std::uint8_t>(5U));
  EXPECT_EQ(FlightCommand::CMD_STOP_STREAM, static_cast<std::uint8_t>(6U));
  EXPECT_EQ(FlightCommand::CMD_RESET_OVERRIDE, static_cast<std::uint8_t>(7U));

  FlightCommand command;
  command.command = FlightCommand::CMD_ARM;
  command.seq = 12U;
  command.target_altitude_m = std::numeric_limits<float>::quiet_NaN();

  EXPECT_EQ(command.command, static_cast<std::uint8_t>(3U));
  EXPECT_EQ(command.seq, 12U);
  EXPECT_TRUE(std::isnan(command.target_altitude_m));
}

TEST(UavInterfaces, CarCommandCarriesMissionIdAndSeq)
{
  uav_interfaces::msg::CarCommand command;
  command.header.frame_id = "car";
  command.mission_id = 2U;
  command.seq = 7U;

  EXPECT_EQ(command.mission_id, static_cast<std::uint8_t>(2U));
  EXPECT_EQ(command.seq, static_cast<std::uint8_t>(7U));
}

TEST(UavInterfaces, MissionStateConstantsAreStable)
{
  using MissionStatus = uav_interfaces::msg::MissionStatus;
  EXPECT_EQ(MissionStatus::STATE_IDLE, static_cast<std::uint8_t>(0U));
  EXPECT_EQ(MissionStatus::STATE_READY, static_cast<std::uint8_t>(1U));
  EXPECT_EQ(MissionStatus::STATE_TAKEOFF, static_cast<std::uint8_t>(2U));
  EXPECT_EQ(MissionStatus::STATE_PATROL, static_cast<std::uint8_t>(3U));
  EXPECT_EQ(MissionStatus::STATE_FIRE_APPROACH, static_cast<std::uint8_t>(4U));
  EXPECT_EQ(MissionStatus::STATE_FIRE_DESCEND_HOLD, static_cast<std::uint8_t>(5U));
  EXPECT_EQ(MissionStatus::STATE_FIRE_DROP, static_cast<std::uint8_t>(6U));
  EXPECT_EQ(MissionStatus::STATE_RETURN_HOME, static_cast<std::uint8_t>(7U));
  EXPECT_EQ(MissionStatus::STATE_LANDING, static_cast<std::uint8_t>(8U));
  EXPECT_EQ(MissionStatus::STATE_DONE, static_cast<std::uint8_t>(9U));
  EXPECT_EQ(MissionStatus::STATE_ABORTED, static_cast<std::uint8_t>(10U));
}

TEST(UavInterfaces, MissionFlagConstantsAreStable)
{
  using MissionStatus = uav_interfaces::msg::MissionStatus;
  EXPECT_EQ(MissionStatus::FLAG_EV_READY, static_cast<std::uint8_t>(1U));
  EXPECT_EQ(MissionStatus::FLAG_ARMED, static_cast<std::uint8_t>(2U));
  EXPECT_EQ(MissionStatus::FLAG_FIRE_FOUND, static_cast<std::uint8_t>(4U));
  EXPECT_EQ(MissionStatus::FLAG_DROPPED, static_cast<std::uint8_t>(8U));
  EXPECT_EQ(MissionStatus::FLAG_MANUAL_OVERRIDE, static_cast<std::uint8_t>(16U));
}

TEST(UavInterfaces, VisionStateKeepsBodyOffsetsAndFlags)
{
  uav_interfaces::msg::VisionState state;
  state.online = true;
  state.found = true;
  state.confirmed = true;
  state.aligned = true;
  state.dropped = false;
  state.off_x_m = 0.12F;
  state.off_y_m = -0.05F;
  state.height_m = 1.0F;
  state.flags = 0x0009U;

  EXPECT_TRUE(state.confirmed);
  EXPECT_FLOAT_EQ(state.off_x_m, 0.12F);
  EXPECT_FLOAT_EQ(state.height_m, 1.0F);
  EXPECT_EQ(state.flags, static_cast<std::uint16_t>(9U));
}

TEST(UavInterfaces, VisionCommandCarriesDropAuthorization)
{
  uav_interfaces::msg::VisionCommand command;
  command.mode = 4U;
  command.height_m = 1.0F;
  command.field_x_m = 2.4F;
  command.field_y_m = 1.2F;
  command.yaw_deg = 90.0F;
  command.drop_authorized = true;
  command.action_id = 3U;

  EXPECT_EQ(command.mode, static_cast<std::uint8_t>(4U));
  EXPECT_TRUE(command.drop_authorized);
  EXPECT_FLOAT_EQ(command.field_x_m, 2.4F);
  EXPECT_EQ(command.action_id, static_cast<std::uint8_t>(3U));
}
