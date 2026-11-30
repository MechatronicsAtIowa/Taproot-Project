/*
 * Copyright (c) 2020-2022 Advanced Robotics at the University of Washington <robomstr@uw.edu>
 *
 * This file is part of aruw-edu.
 *
 * aruw-edu is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * aruw-edu is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with aruw-edu.  If not, see <https://www.gnu.org/licenses/>.
 */

#include "chassis_tank_drive_command.hpp"

#include "tap/algorithms/math_user_utils.hpp"

#include "control/control_operator_interface.hpp"

#include "chassis_subsystem.hpp"

using tap::algorithms::limitVal;

namespace control::chassis
{
// STEP 1 (Tank Drive): Constructor
ChassisTankDriveCommand::ChassisTankDriveCommand(
    chassis::ChassisSubsystem &chassis,
    ControlOperatorInterface &operatorInterface)
: chassis(chassis),
  operatorInterface(operatorInterface)
{
addSubsystemRequirement(&chassis);
}
// STEP 2 (Tank Drive): execute function
void ChassisTankDriveCommand::execute()
{
#if defined(TARGET_MOTOR_CAN_TEST)
    static constexpr float TEST_GEARBOX_OUTPUT_RPM = 500.0f;
    static constexpr float WHEEL_DIAMETER_M = 0.076f;
    static constexpr float TEST_SPEED_MPS =
        TEST_GEARBOX_OUTPUT_RPM * (3.14159265358979323846f * WHEEL_DIAMETER_M) / 60.0f;

    chassis.setVelocityTankDrive(TEST_SPEED_MPS, 0.0f);
#else
    // Get the left and right stick values from the operator interface
    float leftStick = limitVal(operatorInterface.getChassisTankLeftInput(), -1.0f, 1.0f);
    float rightStick = limitVal(operatorInterface.getChassisTankRightInput(), -1.0f, 1.0f);

    float leftmps = (leftStick * MAX_CHASSIS_SPEED_MPS);
    float rightmps = (rightStick * MAX_CHASSIS_SPEED_MPS);

    // Set the velocity of the chassis
    chassis.setVelocityTankDrive(leftmps, rightmps);
#endif
}

// STEP 3 (Tank Drive): end function
void ChassisTankDriveCommand::end(bool interrupted)
{
    chassis.setVelocityTankDrive(0.0f, 0.0f);
}
};  // namespace control::chassis
