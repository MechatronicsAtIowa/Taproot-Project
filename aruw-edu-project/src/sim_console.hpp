#pragma once

#ifdef PLATFORM_HOSTED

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

private:
    Drivers& drivers;
    uint32_t lastDashboardUpdate{0};
    float leftVertical{0};
    float rightVertical{0};
    float leftHorizontal{0};
    float rightHorizontal{0};
    bool leftMouse{false};
    bool rightMouse{false};
    tap::communication::serial::Remote::SwitchState rightSwitch{
        tap::communication::serial::Remote::SwitchState::MID};

    std::vector<std::shared_ptr<tap::motor::motorsim::MotorSim>> motorSims;

    void updateKeyboard();
    void printDashboard();
};
}  // namespace control::sim

#endif
