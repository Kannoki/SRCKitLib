#pragma once

#include <Windify_SRCKit_Pins.h>
#include <stdint.h>

struct WindifySrcKitControllerState {
    bool connected;
    uint16_t buttons;
    uint16_t pressed;
    uint8_t leftX, leftY, rightX, rightY;
};

bool windifySrcKitControllerBegin();
void windifySrcKitControllerSetAccelerationSteps(int steps);
void windifySrcKitControllerSetAutomatic(bool automatic);
void windifySrcKitControllerSetHandler(void (*handler)());
const WindifySrcKitControllerState& windifySrcKitControllerState();
bool windifySrcKitControllerHeld(uint16_t button);
bool windifySrcKitControllerPressed(uint16_t button);
int windifySrcKitControllerAxis(bool right, bool vertical, int sign);
