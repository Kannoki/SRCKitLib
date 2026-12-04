#pragma once

#include <Windify_SRCKit_Pins.h>

void windifySrcKitHcSr04Begin();

// Latest distance in millimetres. Returns -1 until the first valid echo and after a timeout.
int windifySrcKitHcSr04DistanceMm();
