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

#include "standard.hpp"

#include "tap/util_macros.hpp"

#include "control/chassis/chassis_subsystem.hpp"
#include "control/chassis/chassis_tank_drive_command.hpp"

#include "drivers.hpp"

using tap::can::CanBus;
using tap::communication::serial::Remote;
using tap::control::RemoteMapState;
using tap::motor::MotorId;

namespace control
{
Robot::Robot(Drivers &drivers)
    : drivers(drivers),
      chassis(
          drivers,
          chassis::ChassisConfig{
              MotorId::MOTOR1, //left front (M3508)
              MotorId::MOTOR2, //left back (M3508)
              MotorId::MOTOR3, //right front (M3508)
              MotorId::MOTOR4, //right back (M3508)
              CanBus::CAN_BUS1, //chassis bus
#if defined(TARGET_MOTOR_CAN_TEST)
              {100.0f, 0.0f, 0.0f, 0.0f, 3000.0f}}),
#else
              {1.0f, 0.0f, 0.0f, 0.0f, 16000.0f}}),
#endif
      chassisTankDriveCommand(chassis, drivers.controlOperatorInterface),
      agitatorMotor(
          &drivers,
          MotorId::MOTOR5, //agitator motor (GM6020)
          CanBus::CAN_BUS2, //agitator bus
          false, // Positive agitator command direction
          "Agitator"),
      velocityAgitatorSubsystem(
          drivers,
          control::algorithms::EduPidConfig{500.0f, 0.0f, 0.0f, 0.0f, 16000.0f},
          agitatorMotor),
      moveIntegralCommand(
          velocityAgitatorSubsystem,
          tap::control::setpoint::MoveIntegralCommand::Config{
              2.0f * M_PI,
              10.0f,
              0.1f}),
      rightSwitchUp(
          &drivers,
          {&moveIntegralCommand},
          RemoteMapState(Remote::Switch::RIGHT_SWITCH, Remote::SwitchState::UP),
          true),
      leftMousePressed(
          &drivers,
          {&moveIntegralCommand},
          RemoteMapState(RemoteMapState::MouseButton::LEFT))
{
}

void Robot::initSubsystemCommands()
{
    initializeSubsystems();
    registerSoldierSubsystems();
    setDefaultSoldierCommands();
    startSoldierCommands();
    registerSoldierIoMappings();
}

void Robot::initializeSubsystems()
{
    // STEP 4 (Tank Drive): initialize declared ChassisSubsystem
    chassis.initialize( );
    
#if !defined(TARGET_MOTOR_CAN_TEST)
    // STEP 4 (Agitator Control): initialize declared VelocityAgitatorSubsystem
    velocityAgitatorSubsystem.initialize( );
#endif
}

void Robot::registerSoldierSubsystems()
{
    // STEP 5 (Tank Drive): register declared ChassisSubsystem
    drivers.commandScheduler.registerSubsystem(&chassis);

#if !defined(TARGET_MOTOR_CAN_TEST)
    // STEP 5 (Agitator Control): register declared VelocityAgitatorSubsystem
    drivers.commandScheduler.registerSubsystem(&velocityAgitatorSubsystem);
#endif
}

void Robot::setDefaultSoldierCommands()
{
    // STEP 6 (Tank Drive): set ChassisTanKDriveCommand as default command for ChassisSubsystem
    chassis.setDefaultCommand(&chassisTankDriveCommand);
}

void Robot::startSoldierCommands() {}

void Robot::registerSoldierIoMappings()
{
#if !defined(TARGET_MOTOR_CAN_TEST)
    // STEP 9 (Agitator Control): register HoldRepeatCommandMapping and HoldCommandMapping
    drivers.commandMapper.addMap(&rightSwitchUp);
    drivers.commandMapper.addMap(&leftMousePressed);
#endif
}
}  // namespace control
