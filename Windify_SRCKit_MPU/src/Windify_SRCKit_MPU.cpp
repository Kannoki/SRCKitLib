#include "Windify_SRCKit_MPU.h"

#include <Arduino.h>
#include <Wire.h>
#include <Windify_SRCKit_Pins.h>
#include <math.h>

namespace {
constexpr uint8_t Address = 0x2C;
constexpr uint8_t ChipIdRegister = 0x00;
constexpr uint8_t ChipId = 0x80;
constexpr uint8_t DataRegister = 0x01;
constexpr uint8_t StatusRegister = 0x09;
constexpr uint8_t Control1 = 0x0A;
constexpr uint8_t Control2 = 0x0B;
constexpr uint8_t AxisSignRegister = 0x29;
constexpr uint8_t DataReady = 0x01;
constexpr uint8_t Overflow = 0x02;
constexpr unsigned long SampleIntervalMs = 5;
constexpr float InvalidHeading = -1.0f;
constexpr float DegreesPerRadian = 57.2957795f;

bool ready = false;
float heading = InvalidHeading;
unsigned long lastAttemptMs = 0;

bool writeRegister(uint8_t reg, uint8_t value) {
    Wire.beginTransmission(Address);
    Wire.write(reg);
    Wire.write(value);
    return Wire.endTransmission() == 0;
}

bool readRegisters(uint8_t reg, uint8_t *bytes, size_t count) {
    Wire.beginTransmission(Address);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0 || Wire.requestFrom(Address, count) != count) return false;

    for (size_t i = 0; i < count; ++i) {
        const int byte = Wire.read();
        if (byte < 0) return false;
        bytes[i] = static_cast<uint8_t>(byte);
    }
    return true;
}

int32_t unpackAxis(const uint8_t *data) {
    const int32_t raw = data[0] | (static_cast<int32_t>(data[1]) << 8);
    return raw < 0x8000 ? raw : raw - 0x10000;
}
}  // namespace

bool windifySrcKitCompassBegin() {
    using namespace WindifySrcKitPins;
    ready = false;
    heading = InvalidHeading;
    if (I2cSda == Unassigned || I2cScl == Unassigned) return false;

    uint8_t id;
    if (!readRegisters(ChipIdRegister, &id, 1) || id != ChipId) return false;
    if (!writeRegister(Control2, 0x80)) return false;
    delay(10);

    // QST normal-mode example, with automatic set/reset and an 8 gauss range.
    ready = writeRegister(AxisSignRegister, 0x06) &&
        writeRegister(Control2, 0x08) &&
        writeRegister(Control1, 0xCD);
    lastAttemptMs = millis() - SampleIntervalMs;
    return ready;
}

float windifySrcKitCompassHeading() {
    if (!ready) return InvalidHeading;
    const unsigned long now = millis();
    if (now - lastAttemptMs < SampleIntervalMs) return heading;
    lastAttemptMs = now;

    uint8_t status;
    if (!readRegisters(StatusRegister, &status, 1) || (status & Overflow)) {
        return heading = InvalidHeading;
    }
    if (!(status & DataReady)) return heading;

    uint8_t data[6];
    if (!readRegisters(DataRegister, data, sizeof(data))) return heading = InvalidHeading;
    const auto x = unpackAxis(data);
    const auto y = unpackAxis(data + 2);
    if (x == 0 && y == 0) return heading = InvalidHeading;

    heading = atan2f(static_cast<float>(y), static_cast<float>(x)) * DegreesPerRadian;
    if (heading < 0) heading += 360.0f;
    if (heading >= 360.0f) heading = 0.0f;
    return heading;
}
