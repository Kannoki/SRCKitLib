// Host test for the SRC Kit line sensor.
//
// Builds the library against a stubbed Arduino core and checks the five
// TCRT5000 eyes: per-eye readings, the digital mask and the PID error.
#include <assert.h>
#include <stdio.h>

#include "Windify_SRCKit_LineSensor.h"

int mock_digital_levels[16] = {};
int mock_analog_values[16] = {};
unsigned long g_mock_millis = 0;

namespace {
// Pins used by the test, one per eye.
constexpr int EyePins[WINDIFY_SRCKIT_LINE_SENSOR_EYE_COUNT] = {10, 11, 12, 13, 14};

/**
 * Set the level of every eye.
 * @param levels Level of the five eyes, outer left first.
 */
void setEyes(const int levels[WINDIFY_SRCKIT_LINE_SENSOR_EYE_COUNT]) {
    for (int index = 0; index < WINDIFY_SRCKIT_LINE_SENSOR_EYE_COUNT; ++index) {
        mock_digital_levels[EyePins[index]] = levels[index];
    }
}
}  // namespace

int main() {
    WindifySrcKitLineSensorConfig config;
    for (int index = 0; index < WINDIFY_SRCKIT_LINE_SENSOR_EYE_COUNT; ++index) {
        config.eyePins[index] = EyePins[index];
    }
    config.calibrationDistanceMm = 2.5f;

    // The wiring must be usable.
    assert(windifySrcKitLineSensorBegin(config));
    assert(windifySrcKitLineSensorReady());

    // A calibration distance outside the range of the TCRT5000 is rejected.
    WindifySrcKitLineSensorConfig bad = config;
    bad.calibrationDistanceMm = 20.0f;
    assert(!windifySrcKitLineSensorBegin(bad));

    // Two eyes on the same pin are rejected.
    WindifySrcKitLineSensorConfig duplicate = config;
    duplicate.eyePins[1] = duplicate.eyePins[0];
    assert(!windifySrcKitLineSensorBegin(duplicate));

    // Start again: the failed calls above must not have broken the sensor.
    assert(windifySrcKitLineSensorBegin(config));

    // The line sits under the centre eye.
    const int centre[WINDIFY_SRCKIT_LINE_SENSOR_EYE_COUNT] = {LOW, LOW, HIGH, LOW, LOW};
    setEyes(centre);
    g_mock_millis += 10;
    assert(windifySrcKitLineSensorReadEye(2));
    assert(!windifySrcKitLineSensorReadEye(1));
    assert(windifySrcKitLineSensorMask() == 0b00100);
    assert(windifySrcKitLineSensorActiveCount() == 1);
    assert(windifySrcKitLineSensorError() == 0.0f);
    assert(!windifySrcKitLineSensorLineLost());

    // The line sits under the outer left eye.
    const int outerLeft[WINDIFY_SRCKIT_LINE_SENSOR_EYE_COUNT] = {HIGH, LOW, LOW, LOW, LOW};
    setEyes(outerLeft);
    g_mock_millis += 10;
    assert(windifySrcKitLineSensorMask() == 0b00001);
    assert(windifySrcKitLineSensorError() == -2.0f);
    assert(windifySrcKitLineSensorErrorNormalized() == -2.0f);

    // The line sits under the right eye.
    const int right[WINDIFY_SRCKIT_LINE_SENSOR_EYE_COUNT] = {LOW, LOW, LOW, HIGH, LOW};
    setEyes(right);
    g_mock_millis += 10;
    assert(windifySrcKitLineSensorMask() == 0b01000);
    assert(windifySrcKitLineSensorError() == 1.0f);

    // Two eyes see the line: the error is the sum of the weights.
    const int twoEyes[WINDIFY_SRCKIT_LINE_SENSOR_EYE_COUNT] = {LOW, HIGH, LOW, HIGH, LOW};
    setEyes(twoEyes);
    g_mock_millis += 10;
    assert(windifySrcKitLineSensorMask() == 0b01010);
    assert(windifySrcKitLineSensorActiveCount() == 2);
    assert(windifySrcKitLineSensorError() == 0.0f);
    assert(windifySrcKitLineSensorErrorNormalized() == 0.0f);

    // The line is lost: the last error is kept so a PID keeps driving.
    const int none[WINDIFY_SRCKIT_LINE_SENSOR_EYE_COUNT] = {LOW, LOW, LOW, LOW, LOW};
    setEyes(none);
    g_mock_millis += 10;
    assert(windifySrcKitLineSensorMask() == 0);
    assert(windifySrcKitLineSensorActiveCount() == 0);
    assert(windifySrcKitLineSensorLineLost());
    assert(windifySrcKitLineSensorError() == 0.0f);

    // The calibration distance moves the analog threshold.
    assert(windifySrcKitLineSensorCalibrationDistance() == 2.5f);
    const int thresholdAtPeak = windifySrcKitLineSensorThreshold();
    assert(windifySrcKitLineSensorSetCalibrationDistance(10.0f));
    assert(windifySrcKitLineSensorCalibrationDistance() == 10.0f);
    // A larger distance means less reflected light, so the reading falls and
    // the threshold has to fall with it.
    assert(windifySrcKitLineSensorThreshold() < thresholdAtPeak);
    assert(!windifySrcKitLineSensorSetCalibrationDistance(0.05f));
    assert(!windifySrcKitLineSensorSetCalibrationDistance(16.0f));

    // Analog mode: the threshold decides whether an eye sees the line.
    WindifySrcKitLineSensorConfig analog = config;
    analog.mode = WindifySrcKitLineSensorModeAnalog;
    analog.calibrationDistanceMm = 2.5f;
    assert(windifySrcKitLineSensorBegin(analog));
    const int threshold = windifySrcKitLineSensorThreshold();
    assert(threshold > 0);

    // The white ground reflects more light than the black line, so the ground
    // reads above the threshold and the line reads below it.
    for (int index = 0; index < WINDIFY_SRCKIT_LINE_SENSOR_EYE_COUNT; ++index) {
        mock_analog_values[EyePins[index]] = threshold + 100;
    }
    mock_analog_values[EyePins[2]] = threshold - 100;
    g_mock_millis += 10;
    assert(windifySrcKitLineSensorReadEye(2));
    assert(!windifySrcKitLineSensorReadEye(1));
    assert(windifySrcKitLineSensorMask() == 0b00100);
    assert(windifySrcKitLineSensorReadRaw(2) == threshold - 100);

    // Back to the digital wiring for the rest of the test.
    assert(windifySrcKitLineSensorBegin(config));

    printf("ok: SRC Kit line sensor host test passed\n");
    return 0;
}
