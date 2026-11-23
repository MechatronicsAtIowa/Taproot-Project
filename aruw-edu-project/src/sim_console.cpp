#if defined(PLATFORM_HOSTED) && !defined(ENV_UNIT_TESTS)

#include "sim_console.hpp"

#include <cstdio>
#include <cstring>

#ifdef _WIN32
#include <windows.h>
#include <thread>
#include <sstream>
#endif

#include "tap/architecture/clock.hpp"
#include "tap/control/command.hpp"
#include "tap/control/command_scheduler.hpp"
#include "tap/control/subsystem.hpp"
#include "tap/control/setpoint/interfaces/integrable_setpoint_subsystem.hpp"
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
    tap::motor::motorsim::MotorSim::Config agitatorConfig = chassisConfig;
    agitatorConfig.maxInputMag = 30000;
    agitatorConfig.maxW = 469;
    motorSims.push_back(std::make_shared<MotorSim>(agitatorConfig));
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

    std::puts("Opening hosted console simulator window...");
    createWindow();
}

void ConsoleSimulator::update()
{
    updateKeyboard();

    tap::motor::motorsim::DjiMotorSimHandler::getInstance()->updateSims();

    const uint32_t now = tap::arch::clock::getTimeMilliseconds();
    if (now - lastDiagnosticUpdate >= 1000)
    {
        lastDiagnosticUpdate = now;

        const tap::motor::DjiMotor* agitator =
            drivers.djiMotorTxHandler.getCan2Motor(tap::motor::MOTOR5);
        bool moveIntegralScheduled = false;
        float agitatorSetpoint = 0.0f;
        float agitatorCurrent = 0.0f;
        float agitatorIntegral = 0.0f;
        bool agitatorCalibrated = false;
        bool agitatorFound = false;
        for (auto it = drivers.commandScheduler.cmdMapBegin();
             it != drivers.commandScheduler.cmdMapEnd();
             ++it)
        {
            if (std::strcmp((*it)->getName(), "move integral command") == 0)
            {
                moveIntegralScheduled = true;
                break;
            }
        }
        for (auto it = drivers.commandScheduler.subMapBegin();
             it != drivers.commandScheduler.subMapEnd();
             ++it)
        {
            auto* setpointSubsystem =
                dynamic_cast<tap::control::setpoint::IntegrableSetpointSubsystem*>(*it);
            if (setpointSubsystem != nullptr &&
                std::strcmp(setpointSubsystem->getName(), "velocity agitator") == 0)
            {
                agitatorFound = true;
                agitatorSetpoint = setpointSubsystem->getSetpoint();
                agitatorCurrent = setpointSubsystem->getCurrentValue();
                agitatorIntegral = setpointSubsystem->getCurrentValueIntegral();
                agitatorCalibrated = setpointSubsystem->isCalibrated();
                break;
            }
        }

        std::printf(
            "[agitator] keys Q=%d E=%d R=%d Space=%d switch=%d command=%s "
            "sub=%s setpoint=%.2f current=%.2f integral=%.2f calibrated=%d",
            keyQ.load(),
            keyE.load(),
            keyR.load(),
            keySpace.load(),
            static_cast<int>(rightSwitch),
            moveIntegralScheduled ? "scheduled" : "not-scheduled",
            agitatorFound ? "registered" : "missing",
            agitatorSetpoint,
            agitatorCurrent,
            agitatorIntegral,
            agitatorCalibrated);

        if (agitator != nullptr)
        {
            std::printf(
                " online=%d desired=%d rpm=%d encoder=%lld\n",
                agitator->isMotorOnline(),
                agitator->getOutputDesired(),
                agitator->getShaftRPM(),
                static_cast<long long>(agitator->getEncoderUnwrapped()));
        }
        else
        {
            std::printf(" motor=unregistered\n");
        }
        std::fflush(stdout);
    }
}

void ConsoleSimulator::updateKeyboard()
{
#ifdef _WIN32
    const bool simulatorHasFocus =
        windowHandle != nullptr && GetForegroundWindow() == windowHandle;

    if (simulatorHasFocus)
    {
        keyW.store((GetAsyncKeyState('W') & 0x8000) != 0);
        keyS.store((GetAsyncKeyState('S') & 0x8000) != 0);
        keyI.store((GetAsyncKeyState('I') & 0x8000) != 0);
        keyK.store((GetAsyncKeyState('K') & 0x8000) != 0);
        keyA.store((GetAsyncKeyState('A') & 0x8000) != 0);
        keyD.store((GetAsyncKeyState('D') & 0x8000) != 0);
        keyJ.store((GetAsyncKeyState('J') & 0x8000) != 0);
        keyL.store((GetAsyncKeyState('L') & 0x8000) != 0);
        keyQ.store((GetAsyncKeyState('Q') & 0x8000) != 0);
        keyE.store((GetAsyncKeyState('E') & 0x8000) != 0);
        keyR.store((GetAsyncKeyState('R') & 0x8000) != 0);
        keyX.store((GetAsyncKeyState('X') & 0x8000) != 0);
        keySpace.store((GetAsyncKeyState(VK_SPACE) & 0x8000) != 0);
        rightMouse.store((GetAsyncKeyState(VK_RBUTTON) & 0x8000) != 0);
    }

    if (keyX.load())
    {
        leftVertical = 0;
        rightVertical = 0;
        leftHorizontal = 0;
        rightHorizontal = 0;
    }
    else
    {
        leftVertical = keyW.load() ? 1.0f : (keyS.load() ? -1.0f : 0.0f);
        rightVertical = keyI.load() ? 1.0f : (keyK.load() ? -1.0f : 0.0f);
        leftHorizontal = keyD.load() ? 1.0f : (keyA.load() ? -1.0f : 0.0f);
        rightHorizontal = keyL.load() ? 1.0f : (keyJ.load() ? -1.0f : 0.0f);
    }

    if (keyE.load())
    {
        rightSwitch = tap::communication::serial::Remote::SwitchState::MID;
    }
    else if (keyR.load())
    {
        rightSwitch = tap::communication::serial::Remote::SwitchState::DOWN;
    }
    else if (keyQ.load())
    {
        rightSwitch = tap::communication::serial::Remote::SwitchState::UP;
    }

    leftMouse = keySpace.load();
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
    drivers.remote.setMouse(leftMouse, rightMouse.load());
}

void ConsoleSimulator::createWindow()
{
#ifdef _WIN32
    std::thread windowThread([this]() {
        HINSTANCE instance = GetModuleHandleA(nullptr);
        const char* className = "TaprootConsoleSimulator";

        WNDCLASSA windowClass{};
        windowClass.lpfnWndProc = windowProc;
        windowClass.hInstance = instance;
        windowClass.lpszClassName = className;
        windowClass.hCursor = LoadCursorA(nullptr, IDC_ARROW);
        windowClass.hbrBackground = reinterpret_cast<HBRUSH>(COLOR_WINDOW + 1);

        RegisterClassA(&windowClass);

        HWND window = CreateWindowExA(
            0,
            className,
            "Taproot Hosted Console Simulator",
            WS_OVERLAPPEDWINDOW,
            CW_USEDEFAULT,
            CW_USEDEFAULT,
            900,
            700,
            nullptr,
            nullptr,
            instance,
            this);

        if (window == nullptr)
        {
            exitRequested.store(true);
            return;
        }

        windowHandle = window;
        ShowWindow(window, SW_SHOW);
        UpdateWindow(window);
        SetTimer(window, 1, 250, nullptr);

        MSG message{};
        while (GetMessageA(&message, nullptr, 0, 0))
        {
            TranslateMessage(&message);
            DispatchMessageA(&message);
        }
    });
    windowThread.detach();
#else
    (void)0;
#endif
}

void ConsoleSimulator::paintWindow(void* deviceContext)
{
#ifdef _WIN32
    HDC dc = static_cast<HDC>(deviceContext);
    char line[512];
    int y = 20;

    auto draw = [&](const char* text) {
        TextOutA(dc, 20, y, text, static_cast<int>(std::strlen(text)));
        y += 22;
    };

    draw("Taproot Hosted Console Simulator");
    std::snprintf(line, sizeof(line),
        "Remote: left=(%.2f, %.2f) right=(%.2f, %.2f) mouse=(%d, %d)",
        leftHorizontal, leftVertical, rightHorizontal, rightVertical,
        leftMouse, rightMouse.load());
    draw(line);
    std::snprintf(line, sizeof(line), "Right switch: %d",
        static_cast<int>(rightSwitch));
    draw(line);
    y += 8;

    draw("Motors:");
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
            std::snprintf(line, sizeof(line), "  CAN %d MOTOR%u: unregistered",
                bus == tap::can::CanBus::CAN_BUS1 ? 1 : 2,
                static_cast<unsigned>(id - tap::motor::MOTOR1 + 1));
        }
        else
        {
            std::snprintf(line, sizeof(line),
                "  CAN %d %-22s desired=%6d RPM=%6d encoder=%lld online=%s",
                bus == tap::can::CanBus::CAN_BUS1 ? 1 : 2,
                motor->getName(),
                motor->getOutputDesired(),
                motor->getShaftRPM(),
                static_cast<long long>(motor->getEncoderUnwrapped()),
                motor->isMotorOnline() ? "yes" : "no");
        }
        draw(line);
    }

    y += 8;
    draw("Simulated motors:");
    for (std::size_t i = 0; i < motorSims.size(); ++i)
    {
        std::snprintf(line, sizeof(line),
            "  MOTOR%zu RPM=%6d input=%6d",
            i + 1,
            motorSims[i]->getRPM(),
            motorSims[i]->getInput());
        draw(line);
    }

    y += 8;
    std::snprintf(line, sizeof(line),
        "Command Scheduler: %d subsystems, %d commands",
        drivers.commandScheduler.subsystemListSize(),
        drivers.commandScheduler.commandListSize());
    draw(line);

    draw("Registered subsystems:");
    for (auto it = drivers.commandScheduler.subMapBegin();
         it != drivers.commandScheduler.subMapEnd();
         ++it)
    {
        std::snprintf(line, sizeof(line), "  %s", (*it)->getName());
        draw(line);
    }

    draw("Scheduled commands:");
    for (auto it = drivers.commandScheduler.cmdMapBegin();
         it != drivers.commandScheduler.cmdMapEnd();
         ++it)
    {
        std::snprintf(line, sizeof(line), "  %s", (*it)->getName());
        draw(line);
    }

    y += 8;
    draw("Controls: W/S left vertical, I/K right vertical");
    draw("A/D left horizontal, J/L right horizontal");
    draw("Q/E/R right switch up/middle/down, Space=mouse, X=center");
#endif
}

LRESULT CALLBACK ConsoleSimulator::windowProc(
    HWND window,
    UINT message,
    WPARAM param1,
    LPARAM param2)
{
#ifdef _WIN32
    ConsoleSimulator* simulator =
        reinterpret_cast<ConsoleSimulator*>(GetWindowLongPtrA(window, GWLP_USERDATA));

    if (message == WM_CREATE)
    {
        CREATESTRUCTA* create = reinterpret_cast<CREATESTRUCTA*>(param2);
        simulator = reinterpret_cast<ConsoleSimulator*>(create->lpCreateParams);
        SetWindowLongPtrA(window, GWLP_USERDATA, reinterpret_cast<LONG_PTR>(simulator));
        return 0;
    }

    if (simulator == nullptr)
    {
        return DefWindowProcA(window, message, param1, param2);
    }

    switch (message)
    {
        case WM_KEYDOWN:
            switch (param1)
            {
                case 'W': simulator->keyW.store(true); break;
                case 'S': simulator->keyS.store(true); break;
                case 'I': simulator->keyI.store(true); break;
                case 'K': simulator->keyK.store(true); break;
                case 'A': simulator->keyA.store(true); break;
                case 'D': simulator->keyD.store(true); break;
                case 'J': simulator->keyJ.store(true); break;
                case 'L': simulator->keyL.store(true); break;
                case 'Q': simulator->keyQ.store(true); break;
                case 'E': simulator->keyE.store(true); break;
                case 'R': simulator->keyR.store(true); break;
                case 'X': simulator->keyX.store(true); break;
                case VK_SPACE: simulator->keySpace.store(true); break;
            }
            return 0;

        case WM_KEYUP:
            switch (param1)
            {
                case 'W': simulator->keyW.store(false); break;
                case 'S': simulator->keyS.store(false); break;
                case 'I': simulator->keyI.store(false); break;
                case 'K': simulator->keyK.store(false); break;
                case 'A': simulator->keyA.store(false); break;
                case 'D': simulator->keyD.store(false); break;
                case 'J': simulator->keyJ.store(false); break;
                case 'L': simulator->keyL.store(false); break;
                case 'Q': simulator->keyQ.store(false); break;
                case 'E': simulator->keyE.store(false); break;
                case 'R': simulator->keyR.store(false); break;
                case 'X': simulator->keyX.store(false); break;
                case VK_SPACE: simulator->keySpace.store(false); break;
            }
            return 0;

        case WM_RBUTTONDOWN:
            simulator->rightMouse.store(true);
            return 0;

        case WM_RBUTTONUP:
            simulator->rightMouse.store(false);
            return 0;

        case WM_TIMER:
            InvalidateRect(window, nullptr, TRUE);
            return 0;

        case WM_PAINT:
        {
            PAINTSTRUCT paint{};
            HDC dc = BeginPaint(window, &paint);
            simulator->paintWindow(dc);
            EndPaint(window, &paint);
            return 0;
        }

        case WM_CLOSE:
        case WM_DESTROY:
            simulator->exitRequested.store(true);
            if (message == WM_DESTROY)
            {
                PostQuitMessage(0);
            }
            else
            {
                DestroyWindow(window);
            }
            return 0;
    }

    return DefWindowProcA(window, message, param1, param2);
#else
    (void)window;
    (void)message;
    (void)param1;
    (void)param2;
    return 0;
#endif
}
}  // namespace control::sim

#endif
