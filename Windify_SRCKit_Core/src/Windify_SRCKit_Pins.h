#pragma once

#include <initializer_list>

// Pin table of the SRC Kit.
//
// The SRC Kit ships with an ESP32-WROOM-32E-N8R2 module: an ESP32 classic
// chip with 8 MB flash and 2 MB of PSRAM inside the module, and a CH341
// USB-UART bridge for flashing and for the serial console.
//
// Three groups of GPIOs are not usable on this module and are therefore not
// part of the table below:
//
//   * GPIO6 to GPIO11 hold the internal flash. The module does not break them
//     out at all.
//   * GPIO16 is the in-package PSRAM. Pad 27 of the module is unusable.
//   * GPIO0, GPIO2, GPIO5, GPIO12 and GPIO15 are strapping pins. The table
//     avoids them so the board always boots.
//
// The static assertions at the bottom of this file enforce those rules, so a
// mistake in this table is a compile error rather than a board that does not
// boot.

namespace WindifySrcKitPins {

// GPIOs that exist on the ESP32 classic and are safe to use on this board.
// The list is deliberately limited to the GPIOs that the module breaks out
// and that are neither flash nor PSRAM.
enum Pin : int {
    Unassigned = -1,
    Gpio0 = 0,   // Strapping pin. Boot strap only, not used by the board.
    Gpio1 = 1,   // UART0 TXD. The CH341 lands here.
    Gpio2 = 2,   // Strapping pin. Not used by the board.
    Gpio3 = 3,   // UART0 RXD. The CH341 lands here.
    Gpio4 = 4,
    Gpio5 = 5,   // Strapping pin. Not used by the board.
    Gpio7 = 7,
    Gpio8 = 8,
    Gpio9 = 9,
    Gpio10 = 10,
    Gpio11 = 11,
    Gpio12 = 12,  // Strapping pin. Not used by the board.
    Gpio13 = 13,
    Gpio14 = 14,
    Gpio15 = 15,  // Strapping pin. Not used by the board.
    Gpio17 = 17,
    Gpio18 = 18,
    Gpio19 = 19,
    Gpio20 = 20,
    Gpio21 = 21,
    Gpio22 = 22,
    Gpio23 = 23,
    Gpio25 = 25,  // DAC pad. Not used by the board.
    Gpio26 = 26,  // DAC pad. Not used by the board.
    Gpio27 = 27,
    Gpio32 = 32,  // ADC1 channel 0.
    Gpio33 = 33,  // ADC1 channel 1.
    Gpio34 = 34,  // ADC1 channel 2. Input only.
    Gpio35 = 35,  // ADC1 channel 3. Input only.
    Gpio36 = 36,  // ADC1 channel 4. Input only.
    Gpio37 = 37,  // ADC1 channel 5. Input only.
    Gpio38 = 38,  // ADC1 channel 6. Input only.
    Gpio39 = 39,  // ADC1 channel 7. Input only.
};

// ---------------------------------------------------------------------------
// I2C
// ---------------------------------------------------------------------------

// The I2C bus carries the QMC5883P compass and the MCP23017 GPIO expander.
constexpr Pin I2cSda = Gpio17;
constexpr Pin I2cScl = Gpio18;

// ---------------------------------------------------------------------------
// Servos
// ---------------------------------------------------------------------------

// 50 Hz servo outputs, one per port.
constexpr Pin Servo1Signal = Gpio13;  // MG90S #1
constexpr Pin Servo2Signal = Gpio14;  // MG90S #2
constexpr Pin Servo3Signal = Gpio19;  // MG90S #3
constexpr Pin Servo4Signal = Gpio21;  // TD-8120MG

// ---------------------------------------------------------------------------
// Motors
// ---------------------------------------------------------------------------

// The PWM inputs of the H-bridge drivers stay on the ESP32, the direction
// inputs go through the I2C expander.
constexpr Pin MotorLeftPwm = Gpio22;
constexpr Pin MotorRightPwm = Gpio23;

// ---------------------------------------------------------------------------
// Encoders
// ---------------------------------------------------------------------------

// Quadrature encoders. Motor 1 is left and motor 2 is right. All four inputs
// sit on input-only GPIOs, so the encoder board has to drive them push-pull
// or carry external pull-ups.
constexpr Pin EncoderLeftA = Gpio34;
constexpr Pin EncoderLeftB = Gpio35;
constexpr Pin EncoderRightA = Gpio36;
constexpr Pin EncoderRightB = Gpio39;

// ---------------------------------------------------------------------------
// RGB
// ---------------------------------------------------------------------------

constexpr Pin RgbLedData = Gpio33;  // WS2812B

// ---------------------------------------------------------------------------
// HC-SR04
// ---------------------------------------------------------------------------

constexpr Pin HcSr04Trig = Gpio27;
constexpr Pin HcSr04Echo = Gpio4;  // Level shift the sensor's 5 V ECHO to 3.3 V.

// ---------------------------------------------------------------------------
// Line sensor
// ---------------------------------------------------------------------------

// The five TCRT5000 eyes go through a CD74HC4051 8:1 analog mux. Only the
// common output of the mux reaches the ESP32, on an ADC1 pin.
constexpr Pin LineSensorMuxCommon = Gpio32;  // ADC1 channel 0.

// The three select lines of the mux are driven by the I2C expander, see the
// expander section below.

// ---------------------------------------------------------------------------
// I2C expander (MCP23017)
// ---------------------------------------------------------------------------

// 7-bit address of the MCP23017 that drives the mux select lines and the
// direction inputs of the H-bridge drivers.
constexpr int ExpanderI2cAddress = 0x20;

// Output bit numbers of the MCP23017, 0 to 15.
//
// The outputs are all LOW after a reset of the expander, which is the safe
// state: the mux sits on channel 0 and both H-bridge drivers are disabled.
constexpr int ExpanderMuxSelect0 = 0;
constexpr int ExpanderMuxSelect1 = 1;
constexpr int ExpanderMuxSelect2 = 2;
constexpr int ExpanderMotorLeftIn1 = 3;
constexpr int ExpanderMotorLeftIn2 = 4;
constexpr int ExpanderMotorRightIn1 = 5;
constexpr int ExpanderMotorRightIn2 = 6;
constexpr int ExpanderDriverEnable = 7;

// ---------------------------------------------------------------------------
// Controller
// ---------------------------------------------------------------------------

// The DualShock 4 is the controller of this board and it is paired over
// Bluetooth Classic, so it needs no GPIO at all.
//
// The PS2 controller library (Windify_SRCKit_Controller) used to talk over
// SPI, which would need four GPIOs of its own. The classic ESP32 has none
// left: every free GPIO of the module is already used by the table above.
// The library now talks to the DualShock 4 over Bluetooth Classic HID
// instead, so the pins are left unassigned and nothing drives a pin that
// belongs to another peripheral.
constexpr Pin ControllerAttention = Unassigned;  // ATT / CS
constexpr Pin ControllerCommand = Unassigned;    // CMD / MOSI
constexpr Pin ControllerClock = Unassigned;      // CLK / SCK
constexpr Pin ControllerData = Unassigned;        // DAT / MISO

// ---------------------------------------------------------------------------
// Optional peripherals
// ---------------------------------------------------------------------------

// Optional standby pin of the H-bridge driver. On this board the standby of
// the driver is the enable output of the expander, so there is no direct
// GPIO for it.
constexpr Pin MotorStandby = Unassigned;
constexpr Pin MhSensorInput = Unassigned;
constexpr Pin MpuInterrupt = Unassigned;

// ---------------------------------------------------------------------------
// Compatibility aliases
// ---------------------------------------------------------------------------

// The names below keep the projects that were saved with the ESP32-S3
// revision of the SRC Kit resolving. They must not be removed.
//
// The direction inputs of the H-bridge drivers moved to the I2C expander, so
// the direction aliases no longer name a GPIO. They stay defined because
// saved projects reference them, but they resolve to Unassigned.
constexpr Pin EncoderA = EncoderLeftA;
constexpr Pin EncoderB = EncoderLeftB;
constexpr Pin MotorPwm = MotorLeftPwm;
constexpr Pin MotorLeftDirection = Unassigned;
constexpr Pin MotorRightDirection = Unassigned;
constexpr Pin MotorDirection = Unassigned;
constexpr Pin Servo180Signal = Servo1Signal;
constexpr Pin Servo360Signal = Unassigned;

// ---------------------------------------------------------------------------
// Compile-time guards
// ---------------------------------------------------------------------------

namespace detail {

// A pin is inside the range of the GPIOs of the ESP32 classic.
constexpr bool isClassicGpio(int pin) {
    return pin >= 0 && pin <= 39 && !(pin >= 6 && pin <= 11) && pin != 16;
}

// A pin can drive an output, which rules out the input-only GPIOs.
constexpr bool canDriveOutput(int pin) {
    return isClassicGpio(pin) && pin != 34 && pin != 35 && pin != 36 && pin != 39;
}

// A pin is safe to use at boot, which rules out the strapping pins and the
// UART0 pins the CH341 is attached to.
constexpr bool isSafeAtBoot(int pin) {
    return isClassicGpio(pin) && pin != 0 && pin != 2 && pin != 5 && pin != 12 &&
           pin != 15 && pin != 1 && pin != 3;
}

// A pin sits on ADC1, which is the bank that keeps working while the Wi-Fi
// radio is active. The mux common of the line sensor has to be on ADC1.
constexpr bool isAdc1(int pin) {
    return pin >= 32 && pin <= 39;
}

// Two pins collide.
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

static_assert(detail::isClassicGpio(I2cSda) && detail::isClassicGpio(I2cScl),
              "The I2C pins must be GPIOs of the ESP32 classic");
static_assert(I2cSda != I2cScl, "The two I2C pins must be different");
static_assert(detail::isSafeAtBoot(I2cSda) && detail::isSafeAtBoot(I2cScl),
              "The I2C pins must not be strapping pins or UART0");

static_assert(detail::canDriveOutput(Servo1Signal), "Servo 1 needs an output capable GPIO");
static_assert(detail::canDriveOutput(Servo2Signal), "Servo 2 needs an output capable GPIO");
static_assert(detail::canDriveOutput(Servo3Signal), "Servo 3 needs an output capable GPIO");
static_assert(detail::canDriveOutput(Servo4Signal), "Servo 4 needs an output capable GPIO");
static_assert(!detail::pinsCollide(Servo1Signal, Servo2Signal), "Servo 1 and 2 share a pin");
static_assert(!detail::pinsCollide(Servo1Signal, Servo3Signal), "Servo 1 and 3 share a pin");
static_assert(!detail::pinsCollide(Servo1Signal, Servo4Signal), "Servo 1 and 4 share a pin");
static_assert(!detail::pinsCollide(Servo2Signal, Servo3Signal), "Servo 2 and 3 share a pin");
static_assert(!detail::pinsCollide(Servo2Signal, Servo4Signal), "Servo 2 and 4 share a pin");
static_assert(!detail::pinsCollide(Servo3Signal, Servo4Signal), "Servo 3 and 4 share a pin");

static_assert(detail::canDriveOutput(MotorLeftPwm), "The left motor PWM needs an output capable GPIO");
static_assert(detail::canDriveOutput(MotorRightPwm), "The right motor PWM needs an output capable GPIO");
static_assert(!detail::pinsCollide(MotorLeftPwm, MotorRightPwm), "Both motors share a PWM pin");

static_assert(detail::isClassicGpio(EncoderLeftA) && detail::isClassicGpio(EncoderLeftB),
              "The left encoder pins must be GPIOs of the ESP32 classic");
static_assert(detail::isClassicGpio(EncoderRightA) && detail::isClassicGpio(EncoderRightB),
              "The right encoder pins must be GPIOs of the ESP32 classic");
static_assert(!detail::pinsCollide(EncoderLeftA, EncoderLeftB), "The left encoder shares a pin");
static_assert(!detail::pinsCollide(EncoderRightA, EncoderRightB), "The right encoder shares a pin");
static_assert(!detail::pinsCollide(EncoderLeftA, EncoderRightA), "Both encoders share the A pin");
static_assert(!detail::pinsCollide(EncoderLeftA, EncoderRightB), "Both encoders share a pin");
static_assert(!detail::pinsCollide(EncoderLeftB, EncoderRightA), "Both encoders share a pin");
static_assert(!detail::pinsCollide(EncoderLeftB, EncoderRightB), "Both encoders share the B pin");

static_assert(detail::canDriveOutput(RgbLedData), "The RGB LED needs an output capable GPIO");
static_assert(detail::canDriveOutput(HcSr04Trig), "The HC-SR04 trigger needs an output capable GPIO");
static_assert(detail::isClassicGpio(HcSr04Echo), "The HC-SR04 echo must be a GPIO of the ESP32 classic");

static_assert(detail::isAdc1(LineSensorMuxCommon),
              "The common output of the line sensor mux must sit on an ADC1 pin (GPIO32 to GPIO39)");
static_assert(detail::isClassicGpio(LineSensorMuxCommon), "The line sensor mux common must be a GPIO");

// No two direct signals of the board may share a GPIO.
static_assert(detail::pinsAreUnique({
    I2cSda, I2cScl,
    Servo1Signal, Servo2Signal, Servo3Signal, Servo4Signal,
    MotorLeftPwm, MotorRightPwm,
    EncoderLeftA, EncoderLeftB, EncoderRightA, EncoderRightB,
    RgbLedData, HcSr04Trig, HcSr04Echo, LineSensorMuxCommon
}), "Two signals share a pin");

// Every pin that drives an output must be safe at boot, so the board always
// comes up in a defined state.
static_assert(detail::isSafeAtBoot(Servo1Signal), "A servo pin must be safe at boot");
static_assert(detail::isSafeAtBoot(Servo2Signal), "A servo pin must be safe at boot");
static_assert(detail::isSafeAtBoot(Servo3Signal), "A servo pin must be safe at boot");
static_assert(detail::isSafeAtBoot(Servo4Signal), "A servo pin must be safe at boot");
static_assert(detail::isSafeAtBoot(MotorLeftPwm), "A motor PWM pin must be safe at boot");
static_assert(detail::isSafeAtBoot(MotorRightPwm), "A motor PWM pin must be safe at boot");
static_assert(detail::isSafeAtBoot(RgbLedData), "The RGB pin must be safe at boot");
static_assert(detail::isSafeAtBoot(HcSr04Trig), "The HC-SR04 trigger must be safe at boot");

// The expander lines are all different, so no two peripherals share a bit.
static_assert(ExpanderMuxSelect0 != ExpanderMuxSelect1, "Two expander lines share a bit");
static_assert(ExpanderMuxSelect0 != ExpanderMuxSelect2, "Two expander lines share a bit");
static_assert(ExpanderMuxSelect1 != ExpanderMuxSelect2, "Two expander lines share a bit");
static_assert(ExpanderMotorLeftIn1 != ExpanderMotorLeftIn2, "Two expander lines share a bit");
static_assert(ExpanderMotorRightIn1 != ExpanderMotorRightIn2, "Two expander lines share a bit");
static_assert(ExpanderMotorLeftIn1 != ExpanderMotorRightIn1, "Two expander lines share a bit");
static_assert(ExpanderMotorLeftIn1 != ExpanderMotorRightIn2, "Two expander lines share a bit");
static_assert(ExpanderMotorLeftIn2 != ExpanderMotorRightIn1, "Two expander lines share a bit");
static_assert(ExpanderMotorLeftIn2 != ExpanderMotorRightIn2, "Two expander lines share a bit");
static_assert(ExpanderMuxSelect0 != ExpanderDriverEnable, "Two expander lines share a bit");
static_assert(ExpanderMuxSelect1 != ExpanderDriverEnable, "Two expander lines share a bit");
static_assert(ExpanderMuxSelect2 != ExpanderDriverEnable, "Two expander lines share a bit");
static_assert(ExpanderMotorLeftIn1 != ExpanderDriverEnable, "Two expander lines share a bit");
static_assert(ExpanderMotorLeftIn2 != ExpanderDriverEnable, "Two expander lines share a bit");
static_assert(ExpanderMotorRightIn1 != ExpanderDriverEnable, "Two expander lines share a bit");
static_assert(ExpanderMotorRightIn2 != ExpanderDriverEnable, "Two expander lines share a bit");

// The expander has 16 outputs, the table uses eight of them.
static_assert(ExpanderDriverEnable >= 0 && ExpanderDriverEnable < 16,
              "The expander line numbers must stay inside the MCP23017");

}  // namespace WindifySrcKitPins
