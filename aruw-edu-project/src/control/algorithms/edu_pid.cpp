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

#include "edu_pid.hpp"

#include "tap/algorithms/math_user_utils.hpp"
#include "tap/util_macros.hpp"

using tap::algorithms::limitVal;

namespace control::algorithms
{
float EduPid::runControllerDerivateError(float error, float dt)
{
    //No update
    if (dt == 0.0f)
    {
        return output;
    }

    // Remove these during implementation
    // UNUSED(error);
    // UNUSED(dt);
    // STEP 1: implement PID controller

    currErrorP = error;
    currErrorI += error * dt;
    currErrorD = (error - prevError) / dt;
    prevError = error;


    //Coefficients
    float p = pidConfig.kp * currErrorP;
    float i = pidConfig.ki * currErrorI;
    float d = pidConfig.kd * currErrorD;

    //clamp ts (avoid integral windup)
    i = limitVal(i, -pidConfig.maxICumulative, pidConfig.maxICumulative);

    //PID Formula
    output = p + i + d;

    //clamp ts fr
    output = limitVal(output, -pidConfig.maxOutput, pidConfig.maxOutput);

    return output;
}

void EduPid::reset()
{
    currErrorP = 0.0f;
    currErrorI = 0.0f;
    currErrorD = 0.0f;
    output = 0.0f;
}
}  // namespace control::algorithms
