// Host test for the parsing of the DualShock 4 reports.
//
// The parsing is the part of the controller that decides whether a button is
// pressed and where the analog sticks point, so it is checked on a host
// without the Bluetooth stack of the ESP32.
#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "Windify_SRCKit_DS4.h"

namespace {

// The value of the D-pad hat that means the D-pad is released.
constexpr uint8_t HatReleased = 8;

/**
 * Build a report of a DualShock 4 over USB.
 * @param report Report to fill.
 * @param size Length of the report.
 * @param leftX Raw value of the left stick, X.
 * @param leftY Raw value of the left stick, Y.
 * @param rightX Raw value of the right stick, X.
 * @param rightY Raw value of the right stick, Y.
 * @param face Byte with the D-pad and the face buttons.
 * @param system Byte with the shoulder buttons.
 */
void fillUsbReport(uint8_t *report, size_t size, uint8_t leftX, uint8_t leftY, uint8_t rightX,
                   uint8_t rightY, uint8_t face, uint8_t system) {
    memset(report, 0, size);
    report[0] = WINDIFY_DS4_REPORT_ID_USB;
    report[1] = leftX;
    report[2] = leftY;
    report[3] = rightX;
    report[4] = rightY;
    report[5] = face;
    report[6] = system;
}

/**
 * Parse a report and return the button mask.
 * @param report Report to parse.
 * @param size Length of the report.
 * @return The button mask of the report.
 */
uint16_t buttonsOf(const uint8_t *report, size_t size) {
    WindifyDs4Report parsed;
    assert(windifyDs4ParseReport(report, size, parsed));
    return parsed.buttons;
}

}  // namespace

int main() {
    uint8_t report[78];
    WindifyDs4Report parsed;

    // A report that is too short or carries an unknown report id is
    // rejected, so a partial report never changes the state.
    fillUsbReport(report, 10, 128, 128, 128, 128, HatReleased, 0x00);
    assert(windifyDs4ParseReport(report, 10, parsed));

    fillUsbReport(report, 9, 128, 128, 128, 128, HatReleased, 0x00);
    assert(!windifyDs4ParseReport(report, 9, parsed));

    report[0] = 0x42;
    assert(!windifyDs4ParseReport(report, 78, parsed));
    assert(!windifyDs4ParseReport(nullptr, 78, parsed));

    // The Bluetooth report carries the report id 0x11 and two extra bytes.
    memset(report, 0, sizeof(report));
    report[0] = WINDIFY_DS4_REPORT_ID_BT;
    report[3] = 200;  // Left stick X.
    report[4] = 100;  // Left stick Y.
    report[5] = 50;   // Right stick X.
    report[6] = 250;  // Right stick Y.
    report[7] = HatReleased;
    report[8] = 0x00; // Shoulder buttons.
    assert(windifyDs4ParseReport(report, 78, parsed));
    assert(parsed.leftX == 200);
    assert(parsed.leftY == 100);
    assert(parsed.rightX == 50);
    assert(parsed.rightY == 250);
    assert(parsed.buttons == 0);

    // A Bluetooth report that is too short is rejected.
    assert(!windifyDs4ParseReport(report, 77, parsed));

    // The face buttons carry the standard PS2 mask.
    fillUsbReport(report, 10, 128, 128, 128, 128, 0x20 | HatReleased, 0x00);
    assert(buttonsOf(report, 10) == 0x4000);  // Cross.

    fillUsbReport(report, 10, 128, 128, 128, 128, 0x40 | HatReleased, 0x00);
    assert(buttonsOf(report, 10) == 0x2000);  // Circle.

    fillUsbReport(report, 10, 128, 128, 128, 128, 0x80 | HatReleased, 0x00);
    assert(buttonsOf(report, 10) == 0x1000);  // Triangle.

    fillUsbReport(report, 10, 128, 128, 128, 128, 0x10 | HatReleased, 0x00);
    assert(buttonsOf(report, 10) == 0x8000);  // Square.

    // The D-pad is a compass reading in the low nibble of the face byte.
    fillUsbReport(report, 10, 128, 128, 128, 128, 0x00, 0x00);
    assert(buttonsOf(report, 10) == 0x0010);  // Up.

    fillUsbReport(report, 10, 128, 128, 128, 128, 0x02, 0x00);
    assert(buttonsOf(report, 10) == 0x0020);  // Right.

    fillUsbReport(report, 10, 128, 128, 128, 128, 0x04, 0x00);
    assert(buttonsOf(report, 10) == 0x0040);  // Down.

    fillUsbReport(report, 10, 128, 128, 128, 128, 0x06, 0x00);
    assert(buttonsOf(report, 10) == 0x0080);  // Left.

    // A released D-pad carries the value 8.
    fillUsbReport(report, 10, 128, 128, 128, 128, HatReleased, 0x00);
    assert(buttonsOf(report, 10) == 0);

    // A diagonal D-pad reports both directions.
    fillUsbReport(report, 10, 128, 128, 128, 128, 0x01, 0x00);
    assert(buttonsOf(report, 10) == (0x0010 | 0x0020));

    // The shoulder buttons carry the shoulder, the share and the options
    // button and the stick clicks.
    fillUsbReport(report, 10, 128, 128, 128, 128, HatReleased, 0x01);
    assert(buttonsOf(report, 10) == 0x0400);  // L1.

    fillUsbReport(report, 10, 128, 128, 128, 128, HatReleased, 0x02);
    assert(buttonsOf(report, 10) == 0x0800);  // R1.

    fillUsbReport(report, 10, 128, 128, 128, 128, HatReleased, 0x04);
    assert(buttonsOf(report, 10) == 0x0100);  // L2.

    fillUsbReport(report, 10, 128, 128, 128, 128, HatReleased, 0x08);
    assert(buttonsOf(report, 10) == 0x0200);  // R2.

    fillUsbReport(report, 10, 128, 128, 128, 128, HatReleased, 0x10);
    assert(buttonsOf(report, 10) == 0x0001);  // Share.

    fillUsbReport(report, 10, 128, 128, 128, 128, HatReleased, 0x20);
    assert(buttonsOf(report, 10) == 0x0008);  // Options.

    fillUsbReport(report, 10, 128, 128, 128, 128, HatReleased, 0x40);
    assert(buttonsOf(report, 10) == 0x0002);  // L3.

    fillUsbReport(report, 10, 128, 128, 128, 128, HatReleased, 0x80);
    assert(buttonsOf(report, 10) == 0x0004);  // R3.

    // Several buttons at once are combined.
    fillUsbReport(report, 10, 128, 128, 128, 128, 0x20 | HatReleased, 0x01);
    assert(buttonsOf(report, 10) == (0x4000 | 0x0400));

    // The sticks read as centred around the value 128, and the dead band
    // swallows a small movement.
    assert(windifyDs4StickPercent(128, WINDIFY_DS4_STICK_DEAD_BAND) == 0);
    assert(windifyDs4StickPercent(130, WINDIFY_DS4_STICK_DEAD_BAND) == 0);
    assert(windifyDs4StickPercent(120, WINDIFY_DS4_STICK_DEAD_BAND) == 0);
    assert(windifyDs4StickPercent(255, WINDIFY_DS4_STICK_DEAD_BAND) > 90);
    assert(windifyDs4StickPercent(0, WINDIFY_DS4_STICK_DEAD_BAND) < -90);
    assert(windifyDs4StickPercent(255, WINDIFY_DS4_STICK_DEAD_BAND) > 0);
    assert(windifyDs4StickPercent(0, WINDIFY_DS4_STICK_DEAD_BAND) < 0);

    printf("ok: SRC Kit DualShock 4 report parsing host test passed\n");
    return 0;
}
