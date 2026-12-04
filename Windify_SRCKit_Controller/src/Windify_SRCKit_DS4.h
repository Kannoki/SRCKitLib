#pragma once

#include <stdint.h>
#include <stddef.h>

// Parsing of the reports of a DualShock 4.
//
// The report of a DualShock 4 has the report id 0x01 over USB and 0x11 over
// Bluetooth. The Bluetooth report carries two extra bytes after the report
// id, so the payload starts two bytes later.
//
// The parsing lives in its own header so it can be tested on a host, without
// the Bluetooth stack of the ESP32.

// The report id of a DualShock 4 over USB.
constexpr uint8_t WINDIFY_DS4_REPORT_ID_USB = 0x01;

// The report id of a DualShock 4 over Bluetooth.
constexpr uint8_t WINDIFY_DS4_REPORT_ID_BT = 0x11;

// The dead band around the centre of a stick, in raw counts.
constexpr int WINDIFY_DS4_STICK_DEAD_BAND = 8;

// The buttons of the controller, in the standard PS2 mask:
// PSB_SELECT 0x0001, PSB_L3 0x0002, PSB_R3 0x0004, PSB_START 0x0008,
// PSB_UP 0x0010, PSB_RIGHT 0x0020, PSB_DOWN 0x0040, PSB_LEFT 0x0080,
// PSB_L2 0x0100, PSB_R2 0x0200, PSB_L1 0x0400, PSB_R1 0x0800,
// PSB_TRIANGLE 0x1000, PSB_CIRCLE 0x2000, PSB_CROSS 0x4000,
// PSB_SQUARE 0x8000.
struct WindifyDs4Report {
    // Buttons that are held.
    uint16_t buttons;
    // The two analog sticks, 0..255 with 128 as the centre.
    uint8_t leftX, leftY, rightX, rightY;
};

/**
 * Translate the D-pad hat of a report into the button mask of the editor.
 *
 * The hat value is a compass reading: 0 is up, 1 is up and right, 2 is right
 * and so on, 8 means released.
 * @param hat Hat value of the report.
 * @return The mask of the direction buttons.
 */
inline uint16_t windifyDs4DpadMask(uint8_t hat) {
    switch (hat) {
        case 0:
            return 0x0010;
        case 1:
            return 0x0010 | 0x0020;
        case 2:
            return 0x0020;
        case 3:
            return 0x0020 | 0x0040;
        case 4:
            return 0x0040;
        case 5:
            return 0x0040 | 0x0080;
        case 6:
            return 0x0080;
        case 7:
            return 0x0080 | 0x0010;
        default:
            return 0;
    }
}

/**
 * Translate the face buttons of a report into the button mask of the editor.
 * @param face Byte that carries the D-pad and the face buttons.
 * @return The mask of the face buttons.
 */
inline uint16_t windifyDs4FaceMask(uint8_t face) {
    uint16_t mask = 0;
    if (face & 0x10) mask |= 0x8000;  // Square
    if (face & 0x20) mask |= 0x4000;  // Cross
    if (face & 0x40) mask |= 0x2000;  // Circle
    if (face & 0x80) mask |= 0x1000;  // Triangle
    return mask;
}

/**
 * Translate the shoulder buttons of a report into the button mask of the
 * editor.
 * @param system Byte that carries L1, R1, Share, Options and the stick
 * clicks.
 * @return The mask of the shoulder buttons.
 */
inline uint16_t windifyDs4SystemMask(uint8_t system) {
    uint16_t mask = 0;
    if (system & 0x01) mask |= 0x0400;  // L1
    if (system & 0x02) mask |= 0x0800;  // R1
    if (system & 0x04) mask |= 0x0100;  // L2
    if (system & 0x08) mask |= 0x0200;  // R2
    if (system & 0x10) mask |= 0x0001;  // Share
    if (system & 0x20) mask |= 0x0008;  // Options
    if (system & 0x40) mask |= 0x0002;  // L3
    if (system & 0x80) mask |= 0x0004;  // R3
    return mask;
}

/**
 * Parse a report of a DualShock 4.
 * @param data Received report.
 * @param size Length of the report.
 * @param report Parsed report; only written when the report is understood.
 * @return True when the report was understood.
 */
inline bool windifyDs4ParseReport(const uint8_t *data, size_t size, WindifyDs4Report &report) {
    if (!data || size == 0) return false;

    size_t payload;
    if (data[0] == WINDIFY_DS4_REPORT_ID_USB && size >= 10) {
        payload = 1;
    } else if (data[0] == WINDIFY_DS4_REPORT_ID_BT && size >= 78) {
        payload = 3;
    } else {
        return false;
    }

    report.leftX = data[payload];
    report.leftY = data[payload + 1];
    report.rightX = data[payload + 2];
    report.rightY = data[payload + 3];
    const uint8_t face = data[payload + 4];
    const uint8_t system = data[payload + 5];

    report.buttons = static_cast<uint16_t>(windifyDs4DpadMask(face & 0x0f) |
                                           windifyDs4FaceMask(face) | windifyDs4SystemMask(system));
    return true;
}

/**
 * Convert a raw stick value into a percentage.
 *
 * A stick inside the dead band around the centre reads as centred.
 * @param raw Raw value of the stick, 0..255.
 * @param deadBand Dead band around the centre, in raw counts.
 * @return The offset from the centre, in percent.
 */
inline int windifyDs4StickPercent(int raw, int deadBand) {
    const int centre = 128;
    const int delta = raw - centre;
    const int span = centre - deadBand;
    if (span <= 0) return 0;
    if (delta < -deadBand) {
        return -((-delta) * 100 / span);
    }
    if (delta > deadBand) {
        return (delta * 100) / span;
    }
    return 0;
}
