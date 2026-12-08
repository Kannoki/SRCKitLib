#include "Windify_SRCKit_DualShock4.h"

#include <Windify_SRCKit_Controller.h>
#include <Windify_SRCKit_Core.h>

bool windifySrcKitDualShock4Begin() {
    return windifySrcKitControllerBegin();
}

bool windifySrcKitDualShock4Connected() {
    return windifySrcKitControllerState().connected;
}

bool windifySrcKitDualShock4WaitForConnection() {
    if (!windifySrcKitDualShock4Begin()) return false;
    while (!windifySrcKitDualShock4Connected()) windifySrcKitDelay(1);
    return true;
}

bool windifySrcKitDualShock4Held(uint16_t button) {
    return windifySrcKitDualShock4Connected() && windifySrcKitControllerHeld(button);
}

int windifySrcKitDualShock4Axis(bool right, bool vertical, int sign) {
    if (!windifySrcKitDualShock4Connected()) return 0;
    const int value = windifySrcKitControllerAxis(right, vertical, sign);
    return value > 100 ? 100 : value;
}
