// Copyright 2026 UKM. BSD-3-Clause.

#include <gtest/gtest.h>

#include <cmath>

#include "lle_hardware/conversions.hpp"

using lle_hardware::AxisScaling;

TEST(Conversions, CountsRoundTripDirectDrive)
{
  AxisScaling s;  // 2048 inc/rev, gear 1, like the ROS 1 driver (512 CPT x 4)
  EXPECT_EQ(s.joint_rad_to_counts(2.0 * M_PI), 2048);
  EXPECT_NEAR(s.counts_to_joint_rad(512), M_PI / 2.0, 1e-12);
  for (double q : {-1.3, -0.2, 0.0, 0.7, 2.4}) {
    EXPECT_NEAR(s.counts_to_joint_rad(s.joint_rad_to_counts(q)), q, M_PI / 2048.0);
  }
}

TEST(Conversions, GearDirectionOffset)
{
  AxisScaling s;
  s.gear_ratio = 100.0;
  s.direction = -1.0;
  s.position_offset = 0.1;
  EXPECT_EQ(s.joint_rad_to_counts(0.1), 0);
  EXPECT_EQ(s.joint_rad_to_counts(0.1 + 2.0 * M_PI), -204800);
  EXPECT_NEAR(s.counts_to_joint_rad(-204800), 0.1 + 2.0 * M_PI, 1e-9);
  // 6000 rpm at the motor = 60 rpm at the joint = 2 pi rad/s, sign flipped
  EXPECT_NEAR(s.motor_rpm_to_joint_rad_s(6000), -2.0 * M_PI, 1e-9);
}

TEST(Conversions, TorqueCurrent)
{
  AxisScaling s;
  s.torque_constant = 0.0712;  // EC 90 flat 220 W, 24 V
  s.gear_ratio = 1.0;
  EXPECT_NEAR(s.current_ma_to_joint_nm(1000), 0.0712, 1e-12);
  EXPECT_EQ(s.joint_nm_to_current_ma(0.0712, 15000.0), 1000);
  // clamped to the output current limit
  EXPECT_EQ(s.joint_nm_to_current_ma(100.0, 15000.0), 15000);
  EXPECT_EQ(s.joint_nm_to_current_ma(-100.0, 15000.0), -15000);
  s.gear_ratio = 50.0;
  s.direction = -1.0;
  EXPECT_EQ(s.joint_nm_to_current_ma(3.56, 15000.0), -1000);
  EXPECT_NEAR(s.current_ma_to_joint_nm(-1000), 3.56, 1e-9);
}

TEST(Conversions, StepTowards)
{
  EXPECT_DOUBLE_EQ(lle_hardware::step_towards(0.0, 1.0, 0.1), 0.1);
  EXPECT_DOUBLE_EQ(lle_hardware::step_towards(0.0, -1.0, 0.1), -0.1);
  EXPECT_DOUBLE_EQ(lle_hardware::step_towards(0.0, 0.05, 0.1), 0.05);
  EXPECT_DOUBLE_EQ(lle_hardware::step_towards(0.0, 3.0, 0.0), 3.0);
}
