#pragma once

#if defined(PLATFORM_HOSTED) && !defined(ENV_UNIT_TESTS)

#ifdef _WIN32
#include <windows.h>
#endif
#include <atomic>
#include <memory>
#include <vector>

#include "tap/communication/serial/remote.hpp"
#include "tap/motor/motorsim/motor_sim.hpp"

class Drivers;

namespace control::sim
{
class ConsoleSimulator
{
public:
    explicit ConsoleSimulator(Drivers& drivers);

    void initialize();
    void update();
    bool shouldExit() const { return exitRequested.load(); }

private:
    Drivers& drivers;
    std::atomic<bool> exitRequested{false};
    std::atomic<bool> keyW{false};
    std::atomic<bool> keyS{false};
    std::atomic<bool> keyI{false};
    std::atomic<bool> keyK{false};
    std::atomic<bool> keyA{false};
    std::atomic<bool> keyD{false};
    std::atomic<bool> keyJ{false};
    std::atomic<bool> keyL{false};
    std::atomic<bool> keyQ{false};
    std::atomic<bool> keyE{false};
    std::atomic<bool> keyR{false};
    std::atomic<bool> keyX{false};
    std::atomic<bool> keySpace{false};
    std::atomic<bool> rightMouse{false};
    uint32_t lastDiagnosticUpdate{0};
#ifdef _WIN32
    HWND windowHandle{nullptr};
#endif

    float leftVertical{0};
    float rightVertical{0};
    float leftHorizontal{0};
    float rightHorizontal{0};
    bool leftMouse{false};
    tap::communication::serial::Remote::SwitchState rightSwitch{
        tap::communication::serial::Remote::SwitchState::MID};

    std::vector<std::shared_ptr<tap::motor::motorsim::MotorSim>> motorSims;

    void updateKeyboard();
    void createWindow();
    void paintWindow(void* deviceContext);

#ifdef _WIN32
    static LRESULT CALLBACK windowProc(HWND window, UINT message, WPARAM param1, LPARAM param2);
#endif
};
}  // namespace control::sim

#endif
