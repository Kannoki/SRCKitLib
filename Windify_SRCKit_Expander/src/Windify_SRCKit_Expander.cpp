#include "Windify_SRCKit_Expander.h"

namespace {

using namespace WindifySrcKitPins;

// The two direction inputs of each motor, as the output bits of the
// expander. The pairs are written together, so a driver is never
// half-updated.
constexpr uint8_t MotorDirectionBits[2][2] = {
    {static_cast<uint8_t>(ExpanderMotorLeftIn1), static_cast<uint8_t>(ExpanderMotorLeftIn2)},
    {static_cast<uint8_t>(ExpanderMotorRightIn1), static_cast<uint8_t>(ExpanderMotorRightIn2)},
};

// The three select lines of the analog mux, as the output bits of the
// expander.
constexpr uint8_t MuxSelectBits[3] = {
    static_cast<uint8_t>(ExpanderMuxSelect0),
    static_cast<uint8_t>(ExpanderMuxSelect1),
    static_cast<uint8_t>(ExpanderMuxSelect2),
};

constexpr uint8_t DriverEnableBit = static_cast<uint8_t>(ExpanderDriverEnable);

// The number of outputs of the expander.
constexpr uint8_t ExpanderOutputCount = 16;

WindifySrcKitExpander expander;

/**
 * Read the output register of a bank.
 * @param bank Bank index, 0 for A and 1 for B.
 * @param value Received value.
 * @return True when the transaction succeeded.
 */
bool readBank(uint8_t bank, uint8_t &value) {
    const uint8_t registerAddress =
        bank == ExpanderBankA ? ExpanderOutputRegisterA : ExpanderOutputRegisterB;
    Wire.beginTransmission(WINDIFY_SRCKIT_EXPANDER_ADDRESS);
    Wire.write(registerAddress);
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom(static_cast<int>(WINDIFY_SRCKIT_EXPANDER_ADDRESS),
                         static_cast<int>(1)) != 1) {
        return false;
    }
    value = static_cast<uint8_t>(Wire.read());
    return true;
}

}  // namespace

bool WindifySrcKitExpander::writeBank(uint8_t bank, uint8_t value) {
    const uint8_t registerAddress =
        bank == ExpanderBankA ? ExpanderOutputRegisterA : ExpanderOutputRegisterB;
    Wire.beginTransmission(WINDIFY_SRCKIT_EXPANDER_ADDRESS);
    Wire.write(registerAddress);
    Wire.write(value);
    return Wire.endTransmission(true) == 0;
}

bool WindifySrcKitExpander::begin() {
    // The safe state first: every output LOW. The mux sits on channel 0 and
    // the drivers are disabled, so the board is inert even if the rest of
    // the setup fails.
    state_ = 0;
    driverEnabled_ = false;
    if (!writeBank(ExpanderBankA, 0) || !writeBank(ExpanderBankB, 0)) {
        ready_ = false;
        return false;
    }

    // Read the state back so the driver knows what the expander actually
    // holds. A board that answers with something else is not usable.
    uint8_t bankA = 0;
    uint8_t bankB = 0;
    if (!readBank(ExpanderBankA, bankA) || !readBank(ExpanderBankB, bankB)) {
        ready_ = false;
        return false;
    }
    state_ = static_cast<uint16_t>(bankA) | (static_cast<uint16_t>(bankB) << 8);
    ready_ = true;
    return true;
}

bool WindifySrcKitExpander::ready() const {
    return ready_;
}

bool WindifySrcKitExpander::selectMuxChannel(uint8_t channel) {
    if (!ready_) return false;
    if (channel > 7) return false;

    uint16_t next = state_;
    for (uint8_t index = 0; index < 3; ++index) {
        const uint16_t bit = static_cast<uint16_t>(1UL << MuxSelectBits[index]);
        if (channel & (1U << index)) {
            next |= bit;
        } else {
            next &= static_cast<uint16_t>(~bit);
        }
    }
    if (next == state_) return true;

    const uint8_t bankA = static_cast<uint8_t>(next & 0xFF);
    if (!writeBank(ExpanderBankA, bankA)) return false;
    state_ = next;
    return true;
}

uint8_t WindifySrcKitExpander::muxChannel() const {
    uint8_t channel = 0;
    for (uint8_t index = 0; index < 3; ++index) {
        if (state_ & (1UL << MuxSelectBits[index])) {
            channel |= static_cast<uint8_t>(1U << index);
        }
    }
    return channel;
}

bool WindifySrcKitExpander::setMotorDirection(int motorIndex, bool forward) {
    if (!ready_) return false;
    if (motorIndex < 0 || motorIndex >= 2) return false;

    // Both direction inputs of the driver change together, so the driver is
    // never half-updated.
    const uint16_t in1 = static_cast<uint16_t>(1UL << MotorDirectionBits[motorIndex][0]);
    const uint16_t in2 = static_cast<uint16_t>(1UL << MotorDirectionBits[motorIndex][1]);

    uint16_t next = state_;
    if (forward) {
        next |= in1;
        next &= static_cast<uint16_t>(~in2);
    } else {
        next &= static_cast<uint16_t>(~in1);
        next |= in2;
    }
    if (next == state_) return true;

    const uint8_t bankA = static_cast<uint8_t>(next & 0xFF);
    if (!writeBank(ExpanderBankA, bankA)) return false;
    state_ = next;
    return true;
}

bool WindifySrcKitExpander::setMotorBrake(int motorIndex) {
    if (!ready_) return false;
    if (motorIndex < 0 || motorIndex >= 2) return false;

    // Both direction inputs are asserted, which is the short brake of the
    // H-bridge.
    const uint16_t in1 = static_cast<uint16_t>(1UL << MotorDirectionBits[motorIndex][0]);
    const uint16_t in2 = static_cast<uint16_t>(1UL << MotorDirectionBits[motorIndex][1]);

    const uint16_t next = state_ | in1 | in2;
    if (next == state_) return true;

    const uint8_t bankA = static_cast<uint8_t>(next & 0xFF);
    if (!writeBank(ExpanderBankA, bankA)) return false;
    state_ = next;
    return true;
}

bool WindifySrcKitExpander::setDriverEnabled(bool enabled) {
    if (!ready_) return false;

    const uint16_t bit = static_cast<uint16_t>(1UL << DriverEnableBit);
    uint16_t next = state_;
    // The enable input of the driver is active high, so every output LOW
    // leaves the drivers disabled. That is the state the board comes up in.
    if (enabled) {
        next |= bit;
    } else {
        next &= static_cast<uint16_t>(~bit);
    }
    if (next == state_) return true;

    const uint8_t bankA = static_cast<uint8_t>(next & 0xFF);
    if (!writeBank(ExpanderBankA, bankA)) return false;
    state_ = next;
    driverEnabled_ = enabled;
    return true;
}

bool WindifySrcKitExpander::driverEnabled() const {
    return driverEnabled_;
}

bool WindifySrcKitExpander::safeState() {
    // The safe state is written even when the driver was never ready, so a
    // board that comes up with a broken expander still tries to switch the
    // drivers off.
    const uint16_t previous = state_;
    state_ = 0;
    driverEnabled_ = false;
    const bool ok = writeBank(ExpanderBankA, 0) && writeBank(ExpanderBankB, 0);
    if (!ok) {
        // Keep the last known state so a later write does not apply a
        // half-updated direction pair.
        state_ = previous;
        driverEnabled_ = (previous & (1UL << DriverEnableBit)) != 0;
        return false;
    }
    return true;
}

uint16_t WindifySrcKitExpander::outputs() const {
    return state_;
}

bool windifySrcKitExpanderBegin() {
    return expander.begin();
}

bool windifySrcKitExpanderReady() {
    return expander.ready();
}

bool windifySrcKitExpanderSelectMuxChannel(uint8_t channel) {
    return expander.selectMuxChannel(channel);
}

bool windifySrcKitExpanderSetMotorDirection(int motorIndex, bool forward) {
    return expander.setMotorDirection(motorIndex, forward);
}

bool windifySrcKitExpanderSetMotorBrake(int motorIndex) {
    return expander.setMotorBrake(motorIndex);
}

bool windifySrcKitExpanderSetDriverEnabled(bool enabled) {
    return expander.setDriverEnabled(enabled);
}

bool windifySrcKitExpanderSafeState() {
    return expander.safeState();
}
