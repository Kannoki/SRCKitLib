#pragma once

#include <Arduino.h>
#include "Windify_SRCKit_Pins.h"

void windifySrcKitBegin();
void windifySrcKitRegisterTask(void (*task)());
void windifySrcKitTick();
void windifySrcKitDelay(unsigned long duration);
