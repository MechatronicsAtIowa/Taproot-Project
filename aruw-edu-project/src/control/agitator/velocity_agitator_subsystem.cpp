/*
 * Copyright (c) 2022 Advanced Robotics at the University of Washington <robomstr@uw.edu>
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

#include "velocity_agitator_subsystem.hpp"

#include "tap/architecture/clock.hpp"

#include "modm/math/geometry/angle.hpp"

#include "drivers.hpp"

using tap::arch::clock::getTimeMilliseconds;
using tap::motor::DjiMotor;

namespace control::agitator
{
// STEP 1 (Agitator Control): create constructor
VelocityAgitatorSubsystem::VelocityAgitatorSubsystem(
    Drivers& drivers,
    const control::algorithms::EduPidConfig& pidConfig,
    tap::motor::DjiMotor& agitator)
    : tap::control::Subsystem(&drivers),
      agitator(agitator),
      velocityPid(pidConfig)
{
}

// STEP 2 (Agitator Control): initialize function
void VelocityAgitatorSubsystem::initialize()
{
    agitator.initialize();
}

// STEP 6 (Agitator Control): refresh function
void VelocityAgitatorSubsystem::refresh()
{
    if (!isOnline())
    {
        calibrated = false;
    }

    if (calibrated)
    {
        if (getSetpoint() == 0.0f)
        {
            velocityPid.reset();
            agitator.setDesiredOutput(0);
            prevTime = getTimeMilliseconds();
        }
        else
        {
            const uint32_t currentTime = getTimeMilliseconds();
            if (prevTime == 0)
            {
                prevTime = currentTime;
            }
            const float error = getSetpoint() - getCurrentValue();
            velocityPid.runControllerDerivateError(error, currentTime - prevTime);
            agitator.setDesiredOutput(static_cast<int32_t>(velocityPid.getOutput()));
            prevTime = currentTime;
        }
    }
    else
    {
        calibrateHere();
    }
}

// STEP 3 (Agitator Control): getSetpoint function
float VelocityAgitatorSubsystem::getSetpoint() const { return velocitySetpoint; }

// STEP 4 (Agitator Control): getCurrentValue function
float VelocityAgitatorSubsystem::getCurrentValue() const
{
    // return static_cast<float>(agitator.getShaftRPM()) * 2.0f * M_PI /
    //        (60.0f * AGITATOR_GEAR_RATIO_M2006);
    return static_cast<float>(agitator.getShaftRPM()) * 2.0f * M_PI /
            (60.0f * AGITATOR_GEAR_RATIO_GM6020);
}

// STEP 5 (Agitator Control): calibrateHere function
bool VelocityAgitatorSubsystem::calibrateHere()
{
    if (!isOnline())
    {
        return false;
    }

    agitatorCalibratedZeroAngle = getUncalibratedAgitatorAngle();
    calibrated = true;
    return true;
}

// STEP 7 (Agitator Control): isOnline function
bool VelocityAgitatorSubsystem::isOnline() { 
    return agitator.isMotorOnline(); 
}

// STEP 8 (Agitator Control): getCurrentValueIntegral function
float VelocityAgitatorSubsystem::getCurrentValueIntegral() const
{
    return calibrated ? getUncalibratedAgitatorAngle() - agitatorCalibratedZeroAngle : 0.0f;
}

float VelocityAgitatorSubsystem::getUncalibratedAgitatorAngle() const
{
    // return (2.0f * M_PI / static_cast<float>(DjiMotor::ENC_RESOLUTION)) *
    //        agitator.getEncoderUnwrapped() / AGITATOR_GEAR_RATIO_M2006;
     return (2.0f * M_PI / static_cast<float>(DjiMotor::ENC_RESOLUTION)) *
           agitator.getEncoderUnwrapped() / AGITATOR_GEAR_RATIO_GM6020;
}
}  // namespace control::agitator
