#pragma once

// Initialize the QMC5883P on the I2C bus already started by the SRC Kit Core.
bool windifySrcKitCompassBegin();

// Magnetic heading in degrees [0, 360) with the board flat. Returns -1 when
// no valid sample is available.
float windifySrcKitCompassHeading();
