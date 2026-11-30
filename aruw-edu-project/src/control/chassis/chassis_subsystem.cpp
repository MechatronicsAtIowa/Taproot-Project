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

#include "chassis_subsystem.hpp"

#include "tap/algorithms/math_user_utils.hpp"

#include "drivers.hpp"

using tap::algorithms::limitVal;

namespace control::chassis
{
// STEP 1 (Tank Drive): create constructor
ChassisSubsystem::ChassisSubsystem(Drivers& drivers, const ChassisConfig& config) 
: tap::control::Subsystem(&drivers),
  desiredOutput{0.0f, 0.0f, 0.0f, 0.0f},
 pidControllers{
   Pid(),
   Pid(),
   Pid(),
   Pid()
 },
 // Drivers, ID, CAN bus, isInverted, name
  motors{
    Motor(&drivers, config.leftFrontId, config.canBus, false, "Left Front"),
    Motor(&drivers, config.leftBackId, config.canBus, false, "Left Back"),
    Motor(&drivers, config.rightFrontId, config.canBus, true, "Right Front"),
    Motor(&drivers, config.rightBackId, config.canBus, true, "Right Back")}
{
    // Initialize the PID controllers
    for (auto& pid : pidControllers)
    {
        pid.setParameter(config.wheelVelocityPidConfig);
    }
}


// STEP 2 (Tank Drive): initialize function
void ChassisSubsystem::initialize()
{
#if defined(TARGET_MOTOR_CAN_TEST)
    motors[static_cast<std::size_t>(MotorId::LF)].initialize();
#else
    for (Motor& motor : motors)
    {
        motor.initialize();
    }
#endif
}

// STEP 3 (Tank Drive): setVelocityTankDrive function
void ChassisSubsystem::setVelocityTankDrive(float left, float right)
{
    // Convert m/s to RPM
    float leftRpm = mpsToRpm(left);
    float rightRpm = mpsToRpm(right);

    // Set desired output for each motor
    desiredOutput[static_cast<int>(MotorId::LF)] = limitVal(leftRpm, -MAX_WHEELSPEED_RPM, MAX_WHEELSPEED_RPM);
    desiredOutput[static_cast<int>(MotorId::LB)] = limitVal(leftRpm, -MAX_WHEELSPEED_RPM, MAX_WHEELSPEED_RPM);
    desiredOutput[static_cast<int>(MotorId::RF)] = limitVal(rightRpm, -MAX_WHEELSPEED_RPM, MAX_WHEELSPEED_RPM);
    desiredOutput[static_cast<int>(MotorId::RB)] = limitVal(rightRpm, -MAX_WHEELSPEED_RPM, MAX_WHEELSPEED_RPM);
}

// STEP 4 (Tank Drive): refresh function
void ChassisSubsystem::refresh()
{
#if defined(TARGET_MOTOR_CAN_TEST)
    constexpr std::size_t TEST_MOTOR_INDEX = static_cast<std::size_t>(MotorId::LF);
    const float error = desiredOutput[TEST_MOTOR_INDEX] -
                        motors[TEST_MOTOR_INDEX].getShaftRPM();
    pidControllers[TEST_MOTOR_INDEX].update(error);
    motors[TEST_MOTOR_INDEX].setDesiredOutput(
        static_cast<int32_t>(pidControllers[TEST_MOTOR_INDEX].getValue()));
#else
    for (size_t i = 0; i < motors.size(); i++)
    {
        float error = desiredOutput[i] - motors[i].getShaftRPM();
        pidControllers[i].update(error);
        motors[i].setDesiredOutput(static_cast<int32_t>(pidControllers[i].getValue()));
    }
#endif
}

}  // namespace control::chassis
