#pragma once

#include <Windify_SRCKit_Pins.h>
#include <stdint.h>

// State of the DualShock 4 that the SRC Kit talks to over Bluetooth Classic.
//
// The buttons use the standard PS2 mask (PSB_SELECT 0x0001 … PSB_CROSS
// 0x8000), so the remote-control blocks of the editor keep working without
// any change.
struct WindifySrcKitControllerState {
    // True while the controller is connected and sending reports.
    bool connected;
    // Buttons that are currently held.
    uint16_t buttons;
    // Buttons that went down since the last report.
    uint16_t pressed;
    // The two analog sticks, 0..255 with 128 as the centre.
    uint8_t leftX, leftY, rightX, rightY;
};

// Start the controller.
//
// The SRC Kit talks to the DualShock 4 over Bluetooth Classic HID, so the
// sketch has to be built with the Windify ESP32 Classic HID SDK. Returns
// false when the Bluetooth stack could not be brought up.
// Unused BLE memory is released before startup; BLE cannot be enabled later
// in the same boot.
bool windifySrcKitControllerBegin();

// True after the Bluetooth task has received a valid input report.
bool windifySrcKitControllerConnected();

// Number of steps the analog sticks take to reach their target. A higher
// number makes the stick slower.
void windifySrcKitControllerSetAccelerationSteps(int steps);

// Automatic mode: the controller calls the handler on every button press
// without waiting for a poll.
void windifySrcKitControllerSetAutomatic(bool automatic);

// Handler that runs when a button is pressed.
void windifySrcKitControllerSetHandler(void (*handler)());

// Current state of the controller.
const WindifySrcKitControllerState &windifySrcKitControllerState();

// True while the button is held.
bool windifySrcKitControllerHeld(uint16_t button);

// True while the button went down since the last poll.
bool windifySrcKitControllerPressed(uint16_t button);

// Value of an analog stick, 0 to 100.
//
// right picks the right stick, vertical picks the Y axis, and sign flips the
// direction. The result never goes below zero, so a caller that only cares
// about one direction can ignore the sign.
int windifySrcKitControllerAxis(bool right, bool vertical, int sign);
