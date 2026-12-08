#include "Windify_SRCKit_Core.h"
#include <Wire.h>

// Keep I2C in a separate object so controller-only sketches can discard it.
void windifySrcKitBegin() {
    using namespace WindifySrcKitPins;
    if (I2cSda != Unassigned && I2cScl != Unassigned) {
        Wire.begin(I2cSda, I2cScl);
    }
}
