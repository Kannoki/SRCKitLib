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

// TCRT5000 eyes on ADC1, ordered from outer left to outer right.
constexpr Pin LineSensorEye0 = Gpio4;
constexpr Pin LineSensorEye1 = Gpio5;
constexpr Pin LineSensorEye2 = Gpio6;
constexpr Pin LineSensorEye3 = Gpio7;
constexpr Pin LineSensorEye4 = Gpio8;

// I2C0 bus used by the QMC5883P compass.
constexpr Pin I2cSda = Gpio17;
constexpr Pin I2cScl = Gpio18;

// PS2 controller on SPI2/FSPI. DAT needs a 2.2–4.7 kΩ pull-up to 3.3 V.
constexpr Pin ControllerAttention = Gpio10;   // ATT / CS
constexpr Pin ControllerCommand = Gpio11;     // CMD / MOSI
constexpr Pin ControllerClock = Gpio12;       // CLK / SCK
constexpr Pin ControllerData = Gpio13;        // DAT / MISO

// 50 Hz servo outputs.
constexpr Pin Servo1Signal = Gpio38;  // MG90S #1
constexpr Pin Servo2Signal = Gpio39;  // MG90S #2
constexpr Pin Servo3Signal = Gpio40;  // MG90S #3
constexpr Pin Servo4Signal = Gpio41;  // TD-8120MG
constexpr Pin RgbLedData = Gpio48;    // WS2812B

// Quadrature encoders. Motor 1 is left and motor 2 is right.
constexpr Pin EncoderLeftA = Gpio1;
constexpr Pin EncoderLeftB = Gpio2;
constexpr Pin EncoderRightA = Gpio15;
constexpr Pin EncoderRightB = Gpio16;

// Motor drivers: PWM + IN1 + IN2, or the first two outputs for two-wire drivers.
constexpr Pin MotorLeftPwm = Gpio42;
constexpr Pin MotorLeftIn1 = Gpio47;
constexpr Pin MotorLeftIn2 = Gpio45;  // Use a 10 kΩ pull-down when connected.
constexpr Pin MotorRightPwm = Gpio9;
constexpr Pin MotorRightIn1 = Gpio14;
constexpr Pin MotorRightIn2 = Gpio3;

// Compatibility names for the single-motor and single-servo interfaces.
constexpr Pin EncoderA = EncoderLeftA;
constexpr Pin EncoderB = EncoderLeftB;
constexpr Pin MotorPwm = MotorLeftPwm;
constexpr Pin MotorLeftDirection = MotorLeftIn1;
constexpr Pin MotorRightDirection = MotorRightIn1;
constexpr Pin MotorDirection = MotorLeftDirection;
constexpr Pin Servo180Signal = Servo1Signal;
constexpr Pin Servo360Signal = Unassigned;

// Optional standby pin of the H-bridge driver. When assigned the driver is
// held in standby (disabled) until the motor library enables it.
constexpr Pin MotorStandby = Unassigned;
constexpr Pin MhSensorInput = Unassigned;
constexpr Pin MpuInterrupt = Unassigned;

static_assert((I2cSda == Unassigned && I2cScl == Unassigned) ||
              (I2cSda != Unassigned && I2cScl != Unassigned && I2cSda != I2cScl),
              "Configure two distinct SRC Kit I2C pins");

}  // namespace WindifySrcKitPins
