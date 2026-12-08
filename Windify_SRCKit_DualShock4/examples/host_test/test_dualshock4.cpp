#include <cassert>
#include <Windify_SRCKit_Controller.h>
#include <Windify_SRCKit_DualShock4.h>

namespace {
WindifySrcKitControllerState state = {false, 0, 0, 128, 128, 128, 128};
bool initSucceeds = true;
unsigned int ticks = 0;
int axisValue = 0;
}  // namespace

bool windifySrcKitControllerBegin() { return initSucceeds; }
const WindifySrcKitControllerState &windifySrcKitControllerState() { return state; }
bool windifySrcKitControllerHeld(uint16_t button) { return (state.buttons & button) != 0; }
int windifySrcKitControllerAxis(bool right, bool vertical, int sign) {
    assert(right && vertical && sign == -1);
    return axisValue;
}
void windifySrcKitDelay(unsigned long duration) {
    assert(duration == 1);
    assert(++ticks <= 5);
    if (ticks == 5) state.connected = true;
}

int main() {
    initSucceeds = false;
    assert(!windifySrcKitDualShock4WaitForConnection());
    assert(ticks == 0);

    initSucceeds = true;
    assert(windifySrcKitDualShock4WaitForConnection());
    assert(ticks == 5 && windifySrcKitDualShock4Connected());
    assert(windifySrcKitDualShock4WaitForConnection());
    assert(ticks == 5);

    state.buttons = 0x4000;
    assert(windifySrcKitDualShock4Held(0x4000));
    assert(!windifySrcKitDualShock4Held(0x8000));
    axisValue = 42;
    assert(windifySrcKitDualShock4Axis(true, true, -1) == 42);
    axisValue = 106;
    assert(windifySrcKitDualShock4Axis(true, true, -1) == 100);

    state.connected = false;
    assert(!windifySrcKitDualShock4Connected());
    assert(!windifySrcKitDualShock4Held(0x4000));
    assert(windifySrcKitDualShock4Axis(true, true, -1) == 0);
    ticks = 0;
    assert(windifySrcKitDualShock4WaitForConnection());
    assert(ticks == 5);
}
