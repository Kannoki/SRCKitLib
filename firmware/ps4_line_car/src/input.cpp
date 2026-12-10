#include "input.h"

#include <Windify_SRCKit_Controller.h>

#include "config.h"

namespace input {
namespace {

State state;

// Signed stick value, -1..1. The library returns 0..100 per direction.
float stick(bool right, bool vertical) {
    const int positive = windifySrcKitControllerAxis(right, vertical, 1);
    const int negative = windifySrcKitControllerAxis(right, vertical, -1);
    return (positive - negative) / 100.0f;
}

}  // namespace

bool begin() {
    // No stick smoothing in the library: the drive applies its own slew.
    windifySrcKitControllerSetAccelerationSteps(1);
    return windifySrcKitControllerBegin();
}

const State &update() {
    // The Bluetooth task writes the state; the 16-bit and bool fields are
    // read atomically on the ESP32, which is enough for a 5 ms poll.
    const WindifySrcKitControllerState &raw = windifySrcKitControllerState();
    const bool connected = raw.connected;

    if (!connected) {
        state = State{};
        return state;
    }

    const uint16_t held = raw.buttons;
    // On the first update after a connect, everything already held counts as
    // held, not pressed, so a button held during pairing fires nothing.
    state.pressed = state.connected ? static_cast<uint16_t>(held & ~state.held) : 0;
    state.held = held;
    state.connected = true;
    float rawLeftX = stick(false, false);
    float rawLeftY = stick(false, true);
    if (cfg::SWAP_LEFT_X_Y) {
        // The stick reads rotated on this controller: X holds throttle.
        const float x = rawLeftX;
        rawLeftX = rawLeftY;
        rawLeftY = x;
    }
    state.leftX = cfg::INVERT_LEFT_X ? -rawLeftX : rawLeftX;
    state.leftY = cfg::INVERT_LEFT_Y ? -rawLeftY : rawLeftY;
    state.rightX = stick(true, false);
    const float rawRightY = stick(true, true);
    state.rightY = cfg::INVERT_RIGHT_Y ? -rawRightY : rawRightY;
    return state;
}

}  // namespace input
