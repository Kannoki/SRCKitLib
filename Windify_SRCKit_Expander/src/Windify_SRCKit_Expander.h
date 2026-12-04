#pragma once

#include <stdint.h>
#include <Wire.h>
#include <Windify_SRCKit_Pins.h>

// Driver for the MCP23017 GPIO expander of the SRC Kit.
//
// The expander carries the signals that do not fit on the ESP32 classic:
//
//   * the three select lines of the CD74HC4051 analog mux that reads the
//     five TCRT5000 eyes of the line sensor,
//   * the two direction inputs of each H-bridge driver,
//   * the enable input of the drivers.
//
// All outputs of the expander are LOW after a reset of the expander, which is
// the safe state of the board: the mux sits on channel 0 and the drivers are
// disabled. The driver keeps that state on an I2C error as well, so a bus
// problem never leaves a motor running.
//
// The direction inputs of a driver are always written together, so the driver
// is never half-updated.

// 7-bit address of the expander.
constexpr uint8_t WINDIFY_SRCKIT_EXPANDER_ADDRESS = WindifySrcKitPins::ExpanderI2cAddress;

// The MCP23017 has two banks of eight outputs, A and B.
constexpr uint8_t ExpanderBankA = 0;
constexpr uint8_t ExpanderBankB = 1;

// Address of the output register of a bank.
constexpr uint8_t ExpanderOutputRegisterA = 0x12;
constexpr uint8_t ExpanderOutputRegisterB = 0x13;

class WindifySrcKitExpander {
public:
    // Bring the expander up.
    //
    // Writes the safe state first: every output LOW, so the mux sits on
    // channel 0 and both H-bridge drivers are disabled. Returns false when
    // the expander does not answer on the bus.
    bool begin();

    // True when the expander answered during begin().
    bool ready() const;

    // Select a channel of the line sensor mux.
    //
    // The channel is the value of the three select lines, 0 to 7. Only the
    // three select lines change, every other output keeps its value. Returns
    // false when the channel is out of range or the bus fails.
    bool selectMuxChannel(uint8_t channel);

    // Channel of the line sensor mux that is currently selected.
    uint8_t muxChannel() const;

    // Set the direction of a motor.
    //
    // The direction inputs of a driver are written together, so the driver is
    // never half-updated. The sign of the direction decides which input is
    // asserted. Returns false when the bus fails.
    bool setMotorDirection(int motorIndex, bool forward);

    // Short brake a motor.
    //
    // Both direction inputs of the driver are asserted, which is the short
    // brake of the H-bridge. Returns false when the bus fails.
    bool setMotorBrake(int motorIndex);

    // Enable or disable the H-bridge drivers.
    //
    // The enable input is active high on the driver of the SRC Kit, so
    // `true` asserts it and the drivers run. Returns false when the bus
    // fails.
    bool setDriverEnabled(bool enabled);

    // True when the drivers are enabled.
    bool driverEnabled() const;

    // Stop the board: the drivers are disabled and the mux sits on channel 0.
    //
    // This is what the board does on a bus error, so a failure of the I2C bus
    // leaves the motors off.
    bool safeState();

    // State of every output of the expander, as a bit mask of the 16 lines.
    //
    // The bit n is the output n of the expander, so the mux select lines are
    // the bits 0 to 2 and the driver enable is the bit 7.
    uint16_t outputs() const;

private:
    // Write the output register of a bank. Returns false on a bus failure.
    bool writeBank(uint8_t bank, uint8_t value);

    // Bit mask of the 16 outputs.
    uint16_t state_ = 0;
    bool ready_ = false;
    bool driverEnabled_ = false;
};

// Prepare the expander of the SRC Kit.
//
// Returns false when the expander does not answer on the bus. The board stays
// in its safe state in that case, so the motors never run.
bool windifySrcKitExpanderBegin();

// True when the expander is ready.
bool windifySrcKitExpanderReady();

// Select a channel of the line sensor mux, 0 to 7.
bool windifySrcKitExpanderSelectMuxChannel(uint8_t channel);

// Set the direction of a motor. Motor 0 is left and motor 1 is right.
bool windifySrcKitExpanderSetMotorDirection(int motorIndex, bool forward);

// Short brake a motor. Motor 0 is left and motor 1 is right.
bool windifySrcKitExpanderSetMotorBrake(int motorIndex);

// Enable or disable the H-bridge drivers.
bool windifySrcKitExpanderSetDriverEnabled(bool enabled);

// Put the board into its safe state: the drivers are off, the mux on channel 0.
bool windifySrcKitExpanderSafeState();
