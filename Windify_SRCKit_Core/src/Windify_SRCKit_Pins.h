#pragma once

namespace WindifySrcKitPins {

enum Pin : int {
    Unassigned = -1,
    Gpio0 = 0,
    Gpio1 = 1,
    Gpio2 = 2,
    Gpio3 = 3,
    Gpio4 = 4,
    Gpio5 = 5,
    Gpio6 = 6,
    Gpio7 = 7,
    Gpio8 = 8,
    Gpio9 = 9,
    Gpio10 = 10,
    Gpio11 = 11,
    Gpio12 = 12,
    Gpio13 = 13,
    Gpio14 = 14,
    Gpio15 = 15,
    Gpio16 = 16,
    Gpio17 = 17,
    Gpio18 = 18,
    Gpio19 = 19,
    Gpio20 = 20,
    Gpio21 = 21,
    Gpio26 = 26,
    Gpio27 = 27,
    Gpio28 = 28,
    Gpio29 = 29,
    Gpio30 = 30,
    Gpio31 = 31,
    Gpio32 = 32,
    Gpio33 = 33,
    Gpio34 = 34,
    Gpio35 = 35,
    Gpio36 = 36,
    Gpio37 = 37,
    Gpio38 = 38,
    Gpio39 = 39,
    Gpio40 = 40,
    Gpio41 = 41,
    Gpio42 = 42,
    Gpio43 = 43,
    Gpio44 = 44,
    Gpio45 = 45,
    Gpio46 = 46,
    Gpio47 = 47,
    Gpio48 = 48,
};

// Pin assignments are board-specific. Set these from the SRC Kit schematic.
constexpr Pin I2cSda = Unassigned;
constexpr Pin I2cScl = Unassigned;
constexpr Pin EncoderA = Unassigned;
constexpr Pin EncoderB = Unassigned;
constexpr Pin MotorPwm = Unassigned;
constexpr Pin MotorDirection = Unassigned;
constexpr Pin LineSensorInput = Unassigned;
constexpr Pin MhSensorInput = Unassigned;
constexpr Pin MpuInterrupt = Unassigned;
constexpr Pin Servo180Signal = Unassigned;
constexpr Pin Servo360Signal = Unassigned;
constexpr Pin ControllerClock = Unassigned;
constexpr Pin ControllerCommand = Unassigned;
constexpr Pin ControllerData = Unassigned;
constexpr Pin ControllerAttention = Unassigned;

static_assert((I2cSda == Unassigned && I2cScl == Unassigned) ||
              (I2cSda != Unassigned && I2cScl != Unassigned && I2cSda != I2cScl),
              "Configure two distinct SRC Kit I2C pins");

}  // namespace WindifySrcKitPins
