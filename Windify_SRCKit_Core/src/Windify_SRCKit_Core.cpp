#include "Windify_SRCKit_Core.h"

namespace {
void (*tasks[4])() = {};
bool running[4] = {};
unsigned int taskCount = 0;
void (*inputPoll)() = nullptr;
// Encoder, controller, distance sensor, line sensor and servo timers.
void (*additionalPolls[5])() = {};
unsigned int additionalPollCount = 0;
}

void windifySrcKitRegisterTask(void (*task)()) {
    if (taskCount < sizeof(tasks) / sizeof(tasks[0])) {
        tasks[taskCount++] = task;
    }
}

void windifySrcKitSetInputPoll(void (*poll)()) {
    inputPoll = poll;
}

void windifySrcKitAddInputPoll(void (*poll)()) {
    if (!poll) return;
    if (additionalPollCount >= sizeof(additionalPolls) / sizeof(additionalPolls[0])) return;
    additionalPolls[additionalPollCount++] = poll;
}

void windifySrcKitTick() {
    if (inputPoll) inputPoll();
    for (unsigned int index = 0; index < additionalPollCount; ++index) {
        additionalPolls[index]();
    }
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
