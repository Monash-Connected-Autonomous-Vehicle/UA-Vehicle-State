#include "can_spoofer.h"

#include <algorithm>
#include <cmath>

namespace {

constexpr double PI = 3.14159265358979323846;

// One full pass of the ramp. At the default 5ms interval this is 20 seconds.
constexpr int RAMP_TICKS = 4000;

can_msgs::msg::Frame makeFrame(uint32_t id) {
    can_msgs::msg::Frame frame;
    frame.id = id;
    frame.dlc = 8;
    frame.is_extended = false;
    frame.is_rtr = false;
    frame.is_error = false;
    std::fill(frame.data.begin(), frame.data.end(), 0);
    return frame;
}

// Percentages go on the bus as two's complement, so -100 becomes 0x9C.
uint8_t asCanByte(double percent) {
    const double clamped = std::clamp(percent, -128.0, 127.0);
    return static_cast<uint8_t>(static_cast<int8_t>(std::lround(clamped)));
}

void rampScenario(int tick, std::vector<can_msgs::msg::Frame>& can_output) {
    const double phase = static_cast<double>(tick % RAMP_TICKS) / RAMP_TICKS;

    const double speed_kph = 30.0 * std::sin(PI * phase);
    const double steer = 100.0 * std::sin(2.0 * PI * phase);
    const double torque = 60.0 * std::sin(2.0 * PI * phase + PI / 4.0);

    can_msgs::msg::Frame control = makeFrame(StreetDrone_Control_1);
    control.data[2] = asCanByte(100);
    control.data[3] = asCanByte(-100);
    control.data[4] = asCanByte(100);
    control.data[5] = asCanByte(-100);
    control.data[7] = 0x01 | 0x02 | 0x10 | 0x20;
    can_output.push_back(control);

    can_msgs::msg::Frame data = makeFrame(StreetDrone_Data_1);
    const long high_res = std::lround(speed_kph);
    data.data[0] = static_cast<uint8_t>(
        std::min(255L, std::lround(speed_kph / HelperConstants::SPEED_RESOLUTION)));
    data.data[1] = asCanByte(steer);
    data.data[3] = asCanByte(torque);
    data.data[4] = asCanByte(std::max(0.0, torque));
    data.data[5] = asCanByte(std::max(0.0, -torque));
    data.data[6] = static_cast<uint8_t>((high_res >> 8) & 0xFF);
    data.data[7] = static_cast<uint8_t>(high_res & 0xFF);
    can_output.push_back(data);
}

// A silent bus. Nothing is emitted, so the parser should be seen republishing
// its last known state at 200Hz indefinitely.
void emptyScenario(int, std::vector<can_msgs::msg::Frame>&) {
}

// Output an empty Frame
void zeroScenario(int, std::vector<can_msgs::msg::Frame>& output) {
    output.push_back(can_msgs::msg::Frame());
}

}  // namespace

std::map<std::string, Scenario> g_Scenarios = {
    {"ramp", rampScenario},
    {"empty", emptyScenario},
    {"zero", zeroScenario},
};
