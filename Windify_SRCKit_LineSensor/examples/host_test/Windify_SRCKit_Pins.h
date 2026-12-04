#pragma once

// Host stub of the SRC Kit pin table. Only the constants the line sensor
// uses are declared here.
namespace WindifySrcKitPins {

enum Pin : int {
    Unassigned = -1,
    Gpio32 = 32,
};

constexpr Pin LineSensorMuxCommon = Gpio32;

}  // namespace WindifySrcKitPins
