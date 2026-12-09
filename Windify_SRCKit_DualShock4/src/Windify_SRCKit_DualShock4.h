#pragma once

#include <stdint.h>

// Requires the Windify ESP32 Classic HID SDK (Arduino ESP32 3.1.3).
// Hold SHARE + PS on the controller to make it discoverable.
// Waits cooperatively for the first input report. Returns false on init failure.
bool windifySrcKitDualShock4Begin();
bool windifySrcKitDualShock4Connected();

// Wait for a connection or reconnection using the same startup path.
bool windifySrcKitDualShock4WaitForConnection();

// Uses the same PS2 button masks as the remote-control blocks.
bool windifySrcKitDualShock4Held(uint16_t button);

// Magnitude along one stick direction, 0..100. Returns 0 while disconnected.
int windifySrcKitDualShock4Axis(bool right, bool vertical, int sign);
