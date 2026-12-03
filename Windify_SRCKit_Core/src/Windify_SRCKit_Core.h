#pragma once

#include <Arduino.h>
#include "Windify_SRCKit_Pins.h"

void windifySrcKitBegin();
void windifySrcKitRegisterTask(void (*task)());
// Replace the primary input poll. Kept for backwards compatibility; new
// libraries should prefer windifySrcKitAddInputPoll so several libraries can
// poll at once.
void windifySrcKitSetInputPoll(void (*poll)());
// Register an additional input poll. All registered polls run on every tick.
void windifySrcKitAddInputPoll(void (*poll)());
void windifySrcKitTick();
void windifySrcKitDelay(unsigned long duration);
