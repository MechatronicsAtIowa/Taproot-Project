#ifdef PLATFORM_HOSTED

#include "sim_console.hpp"

#include <cstdio>

#ifdef _WIN32
#include <windows.h>
#endif

#include "tap/architecture/clock.hpp"
#include "tap/control/command.hpp"
#include "tap/control/command_scheduler.hpp"
#include "tap/control/subsystem.hpp"
#include "tap/motor/dji_motor.hpp"
#include "tap/motor/motorsim/dji_motor_sim_handler.hpp"

#include "drivers.hpp"

namespace control::sim
{
ConsoleSimulator::ConsoleSimulator(Drivers& drivers) : drivers(drivers) {}

void ConsoleSimulator::initialize()
{
    using tap::can::CanBus;
    using tap::motor::MOTOR1;
    using tap::motor::MOTOR2;
    using tap::motor::MOTOR3;
    using tap::motor::MOTOR4;
    using tap::motor::MOTOR5;
    using tap::motor::motorsim::DjiMotorSimHandler;
    using tap::motor::motorsim::MotorSim;

    motorSims.clear();

    const tap::motor::motorsim::MotorSim::Config chassisConfig =
        tap::motor::motorsim::MotorSim::M3508_CONFIG;

    motorSims.push_back(std::make_shared<MotorSim>(chassisConfig));
    motorSims.push_back(std::make_shared<MotorSim>(chassisConfig));
    motorSims.push_back(std::make_shared<MotorSim>(chassisConfig));
    motorSims.push_back(std::make_shared<MotorSim>(chassisConfig));
    motorSims.push_back(std::make_shared<MotorSim>(chassisConfig));

    DjiMotorSimHandler::getInstance()->registerSim(
        motorSims[0], std::make_tuple(CanBus::CAN_BUS1, MOTOR1));
    DjiMotorSimHandler::getInstance()->registerSim(
        motorSims[1], std::make_tuple(CanBus::CAN_BUS1, MOTOR2));
    DjiMotorSimHandler::getInstance()->registerSim(
        motorSims[2], std::make_tuple(CanBus::CAN_BUS1, MOTOR3));
    DjiMotorSimHandler::getInstance()->registerSim(
        motorSims[3], std::make_tuple(CanBus::CAN_BUS1, MOTOR4));
    DjiMotorSimHandler::getInstance()->registerSim(
        motorSims[4], std::make_tuple(CanBus::CAN_BUS2, MOTOR5));

    DjiMotorSimHandler::getInstance()->resetMotorSims();
    drivers.remote.setSwitch(
        tap::communication::serial::Remote::Switch::RIGHT_SWITCH, rightSwitch);

    std::puts("Hosted console simulator initialized.");
    std::puts("W/S = left joystick vertical");
    std::puts("I/K = right joystick vertical");
    std::puts("A/D = left joystick horizontal");
    std::puts("J/L = right joystick horizontal");
    std::puts("Q/E/R = right switch UP/MID/DOWN");
    std::puts("Space = left mouse button");
    std::puts("X = zero all inputs");
}

void ConsoleSimulator::update()
{
    updateKeyboard();

    tap::motor::motorsim::DjiMotorSimHandler::getInstance()->updateSims();

    const uint32_t now = tap::arch::clock::getTimeMilliseconds();
    if (now - lastDashboardUpdate >= 250)
    {
        lastDashboardUpdate = now;
        printDashboard();
    }
}

void ConsoleSimulator::updateKeyboard()
{
#ifdef _WIN32
    const bool w = (GetAsyncKeyState('W') & 0x8000) != 0;
    const bool s = (GetAsyncKeyState('S') & 0x8000) != 0;
    const bool i = (GetAsyncKeyState('I') & 0x8000) != 0;
    const bool k = (GetAsyncKeyState('K') & 0x8000) != 0;
    const bool a = (GetAsyncKeyState('A') & 0x8000) != 0;
    const bool d = (GetAsyncKeyState('D') & 0x8000) != 0;
    const bool j = (GetAsyncKeyState('J') & 0x8000) != 0;
    const bool l = (GetAsyncKeyState('L') & 0x8000) != 0;
    const bool q = (GetAsyncKeyState('Q') & 0x8000) != 0;
    const bool e = (GetAsyncKeyState('E') & 0x8000) != 0;
    const bool r = (GetAsyncKeyState('R') & 0x8000) != 0;
    const bool x = (GetAsyncKeyState('X') & 0x8000) != 0;
    const bool space = (GetAsyncKeyState(VK_SPACE) & 0x8000) != 0;

    if (x)
    {
        leftVertical = 0;
        rightVertical = 0;
        leftHorizontal = 0;
        rightHorizontal = 0;
    }
    else
    {
        leftVertical = w ? 1.0f : (s ? -1.0f : 0.0f);
        rightVertical = i ? 1.0f : (k ? -1.0f : 0.0f);
        leftHorizontal = d ? 1.0f : (a ? -1.0f : 0.0f);
        rightHorizontal = l ? 1.0f : (j ? -1.0f : 0.0f);
    }

    if (q)
    {
        rightSwitch = tap::communication::serial::Remote::SwitchState::UP;
    }
    else if (e)
    {
        rightSwitch = tap::communication::serial::Remote::SwitchState::MID;
    }
    else if (r)
    {
        rightSwitch = tap::communication::serial::Remote::SwitchState::DOWN;
    }

    leftMouse = space;
    rightMouse = (GetAsyncKeyState(VK_RBUTTON) & 0x8000) != 0;
#endif

    drivers.remote.setChannel(
        tap::communication::serial::Remote::Channel::LEFT_VERTICAL, leftVertical);
    drivers.remote.setChannel(
        tap::communication::serial::Remote::Channel::RIGHT_VERTICAL, rightVertical);
    drivers.remote.setChannel(
        tap::communication::serial::Remote::Channel::LEFT_HORIZONTAL, leftHorizontal);
    drivers.remote.setChannel(
        tap::communication::serial::Remote::Channel::RIGHT_HORIZONTAL, rightHorizontal);
    drivers.remote.setSwitch(
        tap::communication::serial::Remote::Switch::RIGHT_SWITCH, rightSwitch);
    drivers.remote.setMouse(leftMouse, rightMouse);
}

void ConsoleSimulator::printDashboard()
{
    std::printf("\033[H\033[2J");
    std::printf("=== TAPROOT CONSOLE SIMULATOR ===\n");
    std::printf("Remote: L(%.2f, %.2f) R(%.2f, %.2f) MouseL=%d MouseR=%d\n",
        leftHorizontal,
        leftVertical,
        rightHorizontal,
        rightVertical,
        leftMouse,
        rightMouse);
    std::printf("Right switch: %d\n\n",
        static_cast<int>(rightSwitch));

    std::printf("Motors\n");
    std::printf("CAN/ID  Name                 Desired  Feedback RPM  Encoder  Online\n");

    const tap::motor::MotorId ids[] = {
        tap::motor::MOTOR1,
        tap::motor::MOTOR2,
        tap::motor::MOTOR3,
        tap::motor::MOTOR4,
        tap::motor::MOTOR5,
    };

    for (tap::motor::MotorId id : ids)
    {
        tap::can::CanBus bus =
        id < tap::motor::MOTOR5
            ? tap::can::CanBus::CAN_BUS1
            : tap::can::CanBus::CAN_BUS2;
        const tap::motor::DjiMotor* motor =
        bus == tap::can::CanBus::CAN_BUS1
                ? drivers.djiMotorTxHandler.getCan1Motor(id)
                : drivers.djiMotorTxHandler.getCan2Motor(id);

        if (motor == nullptr)
        {
            std::printf("  -     unregistered          -        -             -        -\n");
            continue;
        }

        std::printf("  %u/%03X  %-20s %7d %13d %8lld %7s\n",
            bus == tap::can::CanBus::CAN_BUS1 ? 1 : 2,
            static_cast<unsigned>(id),
            motor->getName(),
            motor->getOutputDesired(),
            motor->getShaftRPM(),
            static_cast<long long>(motor->getEncoderUnwrapped()),
            motor->isMotorOnline() ? "yes" : "no");
    }

    std::printf("\nSimulated motor RPM\n");
    for (std::size_t i = 0; i < motorSims.size(); ++i)
    {
        std::printf("MOTOR%zu: %6d RPM  input=%6d\n",
            i + 1,
            motorSims[i]->getRPM(),
            motorSims[i]->getInput());
    }

    std::printf("\nCommand Scheduler\n");
    std::printf("Subsystems: %d  Commands: %d\n",
        drivers.commandScheduler.subsystemListSize(),
        drivers.commandScheduler.commandListSize());

    std::printf("Registered subsystems:\n");
    for (auto it = drivers.commandScheduler.subMapBegin();
         it != drivers.commandScheduler.subMapEnd();
         ++it)
    {
        tap::control::Subsystem* subsystem = *it;
        std::printf("  - %s\n", subsystem->getName());
    }

    std::printf("Scheduled commands:\n");
    for (auto it = drivers.commandScheduler.cmdMapBegin();
         it != drivers.commandScheduler.cmdMapEnd();
         ++it)
    {
        tap::control::Command* command = *it;
        std::printf("  - %s\n", command->getName());
    }

    std::printf("\nX=zero inputs  Q=right switch up  E=mid  R=down  Space=agitator\n");
    std::fflush(stdout);
}
}  // namespace control::sim

#endif
