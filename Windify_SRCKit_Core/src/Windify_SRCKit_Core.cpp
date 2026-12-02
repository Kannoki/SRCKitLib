#include "Windify_SRCKit_Core.h"
#include <Wire.h>

namespace {
void (*tasks[4])() = {};
bool running[4] = {};
unsigned int taskCount = 0;
}

void windifySrcKitBegin() {
    using namespace WindifySrcKitPins;
    if (I2cSda != Unassigned && I2cScl != Unassigned) {
        Wire.begin(I2cSda, I2cScl);
    }
}

void windifySrcKitRegisterTask(void (*task)()) {
    if (taskCount < sizeof(tasks) / sizeof(tasks[0])) {
        tasks[taskCount++] = task;
    }
}

void windifySrcKitTick() {
    for (unsigned int index = 0; index < taskCount; ++index) {
        if (!running[index]) {
            running[index] = true;
            tasks[index]();
            running[index] = false;
        }
    }
}

void windifySrcKitDelay(unsigned long duration) {
    const unsigned long start = millis();
    while (millis() - start < duration) {
        windifySrcKitTick();
        delay(1);
    }
}
