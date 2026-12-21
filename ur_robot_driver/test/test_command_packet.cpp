#include <endian.h>

#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>

#include <gtest/gtest.h>

#include <ur_controllers/planned_motion_interface.h>
#include <ur_robot_driver/comm/compliance_parameters.h>
#include <ur_robot_driver/comm/planned_motion.h>
#include <ur_robot_driver/comm/reverse_interface.h>

namespace
{
int32_t extractPacketInt(const uint8_t* buffer, size_t idx)
{
  int32_t value;
  std::memcpy(&value, buffer + idx * sizeof(int32_t), sizeof(int32_t));
  return static_cast<int32_t>(be32toh(value));
}

}  // namespace

TEST(ReverseInterface, refusesTorqueWithTcpComplianceWithoutProfileOrPlannedMotion)
{
  using ur_driver::comm::ControlMode;
  using ur_driver::comm::ReverseInterface;
  const ur_driver::comm::PlannedMotion planned_motion{};
  const ur_driver::comm::ComplianceParameters compliance{};
  EXPECT_TRUE(ReverseInterface::isCommandComplete(ControlMode::MODE_TORQUE_WITH_TCP_COMPLIANCE, &planned_motion,
                                                  &compliance));
  EXPECT_FALSE(
      ReverseInterface::isCommandComplete(ControlMode::MODE_TORQUE_WITH_TCP_COMPLIANCE, &planned_motion, nullptr));
  EXPECT_FALSE(ReverseInterface::isCommandComplete(ControlMode::MODE_TORQUE_WITH_TCP_COMPLIANCE, nullptr, &compliance));
  // Other modes need neither.
  EXPECT_TRUE(ReverseInterface::isCommandComplete(ControlMode::MODE_SERVOJ, nullptr, nullptr));
  EXPECT_TRUE(ReverseInterface::isCommandComplete(ControlMode::MODE_SPEEDJ, nullptr, nullptr));
  EXPECT_TRUE(ReverseInterface::isCommandComplete(ControlMode::MODE_IDLE, nullptr, nullptr));
}

TEST(ReverseInterface, packsPlannedMotionBeforeModeAndComplianceAfter)
{
  using ur_driver::comm::ReverseInterface;
  const size_t packet_size = ReverseInterface::k_command_packet_size;
  ASSERT_EQ(packet_size, 36 * sizeof(int32_t));
  ur_driver::comm::ComplianceParameters compliance;
  compliance.stiffness = { { 20000.0, 20000.0, 12000.0, 600.0, 600.0, 600.0 } };
  compliance.damping = { { 630.0, 630.0, 490.0, 11.0, 11.0, 11.0 } };
  // Rounded, not truncated: 2.6 -> 3.
  compliance.max_force = 0.026;
  compliance.spring_weight = 0.123456;
  compliance.early_exit_max_joint_speed_error = 0.5;
  compliance.early_exit_max_joint_position_error = 0.1;
  const ur_driver::vector6d_t positions = { { 0.1, -0.2, 0.3, -0.4, 0.5, -0.6 } };
  ur_driver::comm::PlannedMotion planned_motion;
  planned_motion.velocities = { { 1.5, -0.25, 0.0, 0.0, 0.0, -3.0 } };
  planned_motion.accelerations = { { 40.0, -12.5, 0.0, 0.0, 0.0, -0.75 } };
  std::vector<uint8_t> buffer(packet_size);
  ReverseInterface::packCommand(buffer.data(), &positions, &planned_motion,
                                ur_driver::comm::ControlMode::MODE_TORQUE_WITH_TCP_COMPLIANCE, &compliance);
  EXPECT_EQ(extractPacketInt(buffer.data(), 0), 1);
  EXPECT_EQ(extractPacketInt(buffer.data(), 2), -200000);
  EXPECT_EQ(extractPacketInt(buffer.data(), 7), 1500000);
  EXPECT_EQ(extractPacketInt(buffer.data(), 8), -250000);
  EXPECT_EQ(extractPacketInt(buffer.data(), 12), -3000000);
  EXPECT_EQ(extractPacketInt(buffer.data(), 13), 40000000);
  EXPECT_EQ(extractPacketInt(buffer.data(), 14), -12500000);
  EXPECT_EQ(extractPacketInt(buffer.data(), 18), -750000);
  EXPECT_EQ(extractPacketInt(buffer.data(), 19), 3);
  EXPECT_EQ(extractPacketInt(buffer.data(), 20), 2000000);
  EXPECT_EQ(extractPacketInt(buffer.data(), 22), 1200000);
  EXPECT_EQ(extractPacketInt(buffer.data(), 26), 63000);
  EXPECT_EQ(extractPacketInt(buffer.data(), 31), 1100);
  EXPECT_EQ(extractPacketInt(buffer.data(), 32), 3);
  EXPECT_EQ(extractPacketInt(buffer.data(), 33), 12346);
  EXPECT_EQ(extractPacketInt(buffer.data(), 34), 50000);
  EXPECT_EQ(extractPacketInt(buffer.data(), 35), 10000);

  ReverseInterface::packCommand(buffer.data(), &positions, nullptr, ur_driver::comm::ControlMode::MODE_SERVOJ,
                                nullptr);
  EXPECT_EQ(extractPacketInt(buffer.data(), 2), -200000);
  EXPECT_EQ(extractPacketInt(buffer.data(), 19), 1);
  for (size_t i = 7; i < 19; ++i)
  {
    EXPECT_EQ(extractPacketInt(buffer.data(), i), 0) << i;
  }
  for (size_t i = 20; i < 36; ++i)
  {
    EXPECT_EQ(extractPacketInt(buffer.data(), i), 0) << i;
  }
}

TEST(ReverseInterface, saturatesPlannedMotionOutsideInt32)
{
  using ur_driver::comm::ReverseInterface;
  const double infinity = std::numeric_limits<double>::infinity();
  const int32_t max = std::numeric_limits<int32_t>::max();
  const int32_t min = std::numeric_limits<int32_t>::min();
  const ur_driver::vector6d_t positions = { { 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 } };
  ur_driver::comm::PlannedMotion planned_motion;
  planned_motion.velocities = { { 5000.0, -5000.0, infinity, -infinity, std::nan(""), 2147.0 } };
  planned_motion.accelerations = { { -500.0, 1e12, 0.0, 0.0, 0.0, 0.0 } };
  std::vector<uint8_t> buffer(ReverseInterface::k_command_packet_size);
  ReverseInterface::packCommand(buffer.data(), &positions, &planned_motion,
                                ur_driver::comm::ControlMode::MODE_TORQUE_WITH_TCP_COMPLIANCE, nullptr);
  EXPECT_EQ(extractPacketInt(buffer.data(), 7), max);
  EXPECT_EQ(extractPacketInt(buffer.data(), 8), min);
  EXPECT_EQ(extractPacketInt(buffer.data(), 9), max);
  EXPECT_EQ(extractPacketInt(buffer.data(), 10), min);
  EXPECT_EQ(extractPacketInt(buffer.data(), 11), 0);
  EXPECT_EQ(extractPacketInt(buffer.data(), 12), 2147000000);
  EXPECT_EQ(extractPacketInt(buffer.data(), 13), -500000000);
  EXPECT_EQ(extractPacketInt(buffer.data(), 14), max);
}

TEST(ReverseInterface, choosesTorqueWithTcpComplianceOnlyWithProfileAndPlannedMotion)
{
  using ur_driver::comm::ControlMode;
  using ur_driver::comm::ReverseInterface;
  EXPECT_EQ(ReverseInterface::chooseServoMode(true, true), ControlMode::MODE_TORQUE_WITH_TCP_COMPLIANCE);
  // A controller that wrote no planned motion gets servoj.
  EXPECT_EQ(ReverseInterface::chooseServoMode(true, false), ControlMode::MODE_SERVOJ);
  EXPECT_EQ(ReverseInterface::chooseServoMode(false, true), ControlMode::MODE_SERVOJ);
  EXPECT_EQ(ReverseInterface::chooseServoMode(false, false), ControlMode::MODE_SERVOJ);
}

TEST(PlannedVelocity, isScaledTrajectoryVelocity)
{
  EXPECT_DOUBLE_EQ(ur_controllers::calculatePlannedVelocity(1.0, 2.0), 2.0);
  EXPECT_DOUBLE_EQ(ur_controllers::calculatePlannedVelocity(0.5, 2.0), 1.0);
  EXPECT_DOUBLE_EQ(ur_controllers::calculatePlannedVelocity(0.0, 2.0), 0.0);
}

TEST(PlannedAcceleration, isScaledTrajectoryAccelerationAtSteadyScaling)
{
  EXPECT_DOUBLE_EQ(ur_controllers::calculatePlannedAcceleration(1.0, 0.0, 2.0, 3.0), 3.0);
  EXPECT_DOUBLE_EQ(ur_controllers::calculatePlannedAcceleration(0.5, 0.0, 2.0, 3.0), 0.75);
  EXPECT_DOUBLE_EQ(ur_controllers::calculatePlannedAcceleration(0.0, 0.0, 2.0, 3.0), 0.0);
}

TEST(PlannedAcceleration, addsScalingRateTimesVelocity)
{
  // Cruising at 1 rad/s with no planned acceleration while s ramps from 1 to
  // 0 over 0.5 s: the command decelerates at 2 rad/s^2.
  EXPECT_DOUBLE_EQ(ur_controllers::calculatePlannedAcceleration(0.6, -2.0, 1.0, 0.0), -2.0);
  EXPECT_DOUBLE_EQ(ur_controllers::calculatePlannedAcceleration(0.5, 1.0, -2.0, 4.0), -1.0);
}

TEST(ComplianceParameters, representableRange)
{
  EXPECT_TRUE(ur_driver::comm::isComplianceValueRepresentable(21474836.0));
  EXPECT_TRUE(ur_driver::comm::isComplianceValueRepresentable(-21474836.0));
  EXPECT_FALSE(ur_driver::comm::isComplianceValueRepresentable(21474837.0));
  EXPECT_FALSE(ur_driver::comm::isComplianceValueRepresentable(std::numeric_limits<double>::infinity()));
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
