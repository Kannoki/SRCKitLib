#pragma once

#include <stdint.h>

// DualShock 4 state as the firmware sees it, refreshed once per control step.
//
// The library reports "pressed" only for the latest Bluetooth report, which
// arrives faster than the control step, so presses are detected here from
// the held mask instead.

namespace input {

// Standard PS2 mask used by Windify_SRCKit_Controller.
enum Button : uint16_t {
    Share = 0x0001,
    L3 = 0x0002,
    R3 = 0x0004,
    Options = 0x0008,
    Up = 0x0010,
    Right = 0x0020,
    Down = 0x0040,
    Left = 0x0080,
    L2 = 0x0100,
    R2 = 0x0200,
    L1 = 0x0400,
    R1 = 0x0800,
    Triangle = 0x1000,
    Circle = 0x2000,
    Cross = 0x4000,
    Square = 0x8000,
};

struct State {
    bool connected = false;
    uint16_t held = 0;
    uint16_t pressed = 0;  // Went down since the previous update.
    // Sticks, -1..1. Up and right are positive.
    float leftX = 0.0f;
    float leftY = 0.0f;
    float rightX = 0.0f;
    float rightY = 0.0f;

    bool isHeld(uint16_t button) const { return (held & button) != 0; }
    bool wasPressed(uint16_t button) const { return (pressed & button) != 0; }
};

// Start Bluetooth. Returns false when the stack could not start.
bool begin();

// Sample the controller. Call once per control step.
const State &update();

}  // namespace input
