#pragma once

#include <initializer_list>

// RC_Car / Controller.kicad_sch, fitted U7 ESP32-WROOM-32E-R2.
// U1 (ESP32-S3) is DNP. U8 (CH340K) provides USB serial to U7.
// GPIO6–11 and GPIO16 are reserved for flash/PSRAM on the R2 module.

namespace WindifySrcKitPins {

enum Pin : int {
    Unassigned = -1,
    Gpio0 = 0,
    Gpio1 = 1,
    Gpio2 = 2,
    Gpio3 = 3,
    Gpio4 = 4,
    Gpio5 = 5,
    Gpio12 = 12,
    Gpio13 = 13,
    Gpio14 = 14,
    Gpio15 = 15,
    Gpio17 = 17,
    Gpio18 = 18,
    Gpio19 = 19,
    Gpio21 = 21,
    Gpio22 = 22,
    Gpio23 = 23,
    Gpio25 = 25,
    Gpio26 = 26,
    Gpio27 = 27,
    Gpio32 = 32,  // ADC1 channel 4.
    Gpio33 = 33,  // ADC1 channel 5.
    Gpio34 = 34,  // ADC1 channel 6. Input only.
    Gpio35 = 35,  // ADC1 channel 7. Input only.
    Gpio36 = 36,  // ADC1 channel 0 (SENSOR_VP). Input only.
    Gpio39 = 39,  // ADC1 channel 3 (SENSOR_VN). Input only.
};

// U7 EN is a dedicated enable pad controlled by the reset circuit.
constexpr Pin BootFlash = Gpio0;  // FLASH, SW2 and auto-download circuit.
constexpr Pin Uart0Tx = Gpio1;    // TX via R16 to U8 RXD.
constexpr Pin Uart0Rx = Gpio3;    // RX via R15 from U8 TXD.

// U4 MPU-6050 and U5 MMC5883MA share the I2C bus.
constexpr Pin I2cSda = Gpio25;
constexpr Pin I2cScl = Gpio33;

constexpr Pin Servo1Signal = Gpio27;  // J7
constexpr Pin Servo2Signal = Gpio26;  // J6
constexpr Pin Servo3Signal = Gpio14;  // J8
constexpr Pin Servo4Signal = Gpio13;  // J9

// Each DRV8871 has two direct inputs. Motor 1 is left and motor 2 is right
// in the firmware's port convention.
constexpr Pin MotorLeftIn1 = Gpio4;    // M1_IN1, U2.3
constexpr Pin MotorLeftIn2 = Gpio17;   // M1_IN2, U2.2
constexpr Pin MotorRightIn1 = Gpio19;  // M2_IN1, U3.3
constexpr Pin MotorRightIn2 = Gpio21;  // M2_IN2, U3.2

constexpr Pin EncoderLeftA = Gpio18;   // M1_A, J1.3
constexpr Pin EncoderLeftB = Gpio5;    // M1_B, J1.4 (strapping pin)
constexpr Pin EncoderRightA = Gpio23;  // M2_A, J2.3
constexpr Pin EncoderRightB = Gpio22;  // M2_B, J2.4

constexpr Pin RgbLedData = Gpio2;   // WS2812B DIN through R14 (330 ohms).
constexpr Pin HcSr04Trig = Gpio15;  // J5.3 (strapping pin)
constexpr Pin HcSr04Echo = Gpio12;  // J5.2 through R12/R13, 1 kΩ / 2 kΩ (strapping pin).

// J3.3–J3.7 route IR_OUT1–IR_OUT5 directly to ADC1, in connector order.
constexpr Pin LineSensorEye1 = Gpio36;
constexpr Pin LineSensorEye2 = Gpio39;
constexpr Pin LineSensorEye3 = Gpio34;
constexpr Pin LineSensorEye4 = Gpio35;
constexpr Pin LineSensorEye5 = Gpio32;

// The DualShock 4 uses Bluetooth Classic HID. There is no wired PS2 port.
constexpr Pin ControllerAttention = Unassigned;
constexpr Pin ControllerCommand = Unassigned;
constexpr Pin ControllerClock = Unassigned;
constexpr Pin ControllerData = Unassigned;

constexpr Pin MotorStandby = Unassigned;  // No separate enable on the DRV8871.
constexpr Pin MhSensorInput = Unassigned;
constexpr Pin MpuInterrupt = Unassigned;  // U4.12 INT is unconnected.

// Compatibility symbols for drivers and saved projects. RC_Car has no
// dedicated motor PWM/DIR signals or a shared line-sensor mux output.
constexpr Pin MotorLeftPwm = Unassigned;
constexpr Pin MotorRightPwm = Unassigned;
constexpr Pin LineSensorMuxCommon = Unassigned;
constexpr Pin EncoderA = EncoderLeftA;
constexpr Pin EncoderB = EncoderLeftB;
constexpr Pin MotorPwm = MotorLeftPwm;
constexpr Pin MotorLeftDirection = Unassigned;
constexpr Pin MotorRightDirection = Unassigned;
constexpr Pin MotorDirection = Unassigned;
constexpr Pin Servo180Signal = Servo1Signal;
constexpr Pin Servo360Signal = Unassigned;

// Legacy MCP23017 driver defaults. RC_Car has no MCP23017 or CD74HC4051.
constexpr int ExpanderI2cAddress = 0x20;
constexpr int ExpanderMuxSelect0 = 0;
constexpr int ExpanderMuxSelect1 = 1;
constexpr int ExpanderMuxSelect2 = 2;
constexpr int ExpanderMotorLeftIn1 = 3;
constexpr int ExpanderMotorLeftIn2 = 4;
constexpr int ExpanderMotorRightIn1 = 5;
constexpr int ExpanderMotorRightIn2 = 6;
constexpr int ExpanderDriverEnable = 7;

namespace detail {

constexpr bool isClassicGpio(int pin) {
    return (pin >= 0 && pin <= 5) || (pin >= 12 && pin <= 15) ||
           (pin >= 17 && pin <= 19) || (pin >= 21 && pin <= 23) ||
           (pin >= 25 && pin <= 27) || (pin >= 32 && pin <= 36) || pin == 39;
}

constexpr bool canDriveOutput(int pin) {
    return isClassicGpio(pin) && pin < 34;
}

// Unrestricted outputs exclude the strapping pins and the USB UART.
constexpr bool isSafeAtBoot(int pin) {
    return canDriveOutput(pin) && pin != 0 && pin != 2 && pin != 5 &&
           pin != 12 && pin != 15 && pin != 1 && pin != 3;
}

constexpr bool isAdc1(int pin) {
    return isClassicGpio(pin) && pin >= 32;
}

constexpr bool pinsCollide(int a, int b) {
    return a != Unassigned && b != Unassigned && a == b;
}

constexpr bool pinsAreUnique(std::initializer_list<Pin> pins) {
    for (auto first = pins.begin(); first != pins.end(); ++first) {
        for (auto second = first + 1; second != pins.end(); ++second) {
            if (pinsCollide(*first, *second)) return false;
        }
    }
    return true;
}

}  // namespace detail

static_assert(detail::isSafeAtBoot(I2cSda) && detail::isSafeAtBoot(I2cScl),
              "The I2C pins must be outputs and avoid strapping and UART0");
static_assert(detail::isSafeAtBoot(Servo1Signal) && detail::isSafeAtBoot(Servo2Signal) &&
              detail::isSafeAtBoot(Servo3Signal) && detail::isSafeAtBoot(Servo4Signal),
              "The servos need outputs that avoid strapping and UART0");
static_assert(detail::isSafeAtBoot(MotorLeftIn1) && detail::isSafeAtBoot(MotorLeftIn2) &&
              detail::isSafeAtBoot(MotorRightIn1) && detail::isSafeAtBoot(MotorRightIn2),
              "The DRV8871 inputs need outputs that avoid strapping and UART0");
static_assert(detail::isClassicGpio(EncoderLeftA) && detail::isClassicGpio(EncoderLeftB) &&
              detail::isClassicGpio(EncoderRightA) && detail::isClassicGpio(EncoderRightB),
              "The encoder pins must be GPIOs of the ESP32 module");
static_assert(detail::canDriveOutput(RgbLedData) && detail::canDriveOutput(HcSr04Trig) &&
              detail::isClassicGpio(HcSr04Echo), "Invalid RGB or ultrasonic GPIO");
static_assert(detail::isAdc1(LineSensorEye1) && detail::isAdc1(LineSensorEye2) &&
              detail::isAdc1(LineSensorEye3) && detail::isAdc1(LineSensorEye4) &&
              detail::isAdc1(LineSensorEye5), "Every line sensor input must use ADC1");

static_assert(detail::pinsAreUnique({
    BootFlash, Uart0Tx, Uart0Rx, I2cSda, I2cScl,
    Servo1Signal, Servo2Signal, Servo3Signal, Servo4Signal,
    MotorLeftIn1, MotorLeftIn2, MotorRightIn1, MotorRightIn2,
    EncoderLeftA, EncoderLeftB, EncoderRightA, EncoderRightB,
    RgbLedData, HcSr04Trig, HcSr04Echo,
    LineSensorEye1, LineSensorEye2, LineSensorEye3, LineSensorEye4, LineSensorEye5
}), "Two board signals share a GPIO");

}  // namespace WindifySrcKitPins
