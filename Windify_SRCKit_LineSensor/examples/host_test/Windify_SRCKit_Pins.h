#pragma once

// Host stub of the SRC Kit pin table. Only the constants the line sensor
// uses are declared here.
namespace WindifySrcKitPins {

enum Pin : int {
    Unassigned = -1,
    Gpio32 = 32,
};

constexpr Pin LineSensorMuxCommon = Gpio32;

// Direct wiring is left unassigned so the mux tests keep the old defaults.
constexpr Pin LineSensorEye1 = Unassigned;
constexpr Pin LineSensorEye2 = Unassigned;
constexpr Pin LineSensorEye3 = Unassigned;
constexpr Pin LineSensorEye4 = Unassigned;
constexpr Pin LineSensorEye5 = Unassigned;

}  // namespace WindifySrcKitPins
