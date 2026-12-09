#include "input.h"

#include <Windify_SRCKit_Controller.h>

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
    state.leftX = stick(false, false);
    state.leftY = stick(false, true);
    state.rightX = stick(true, false);
    state.rightY = stick(true, true);
    return state;
}

}  // namespace input
