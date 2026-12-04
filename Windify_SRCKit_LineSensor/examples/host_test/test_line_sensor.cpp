// Host test for the SRC Kit line sensor.
//
// Builds the library against a stubbed Arduino core and checks the five
// TCRT5000 eyes that are read through the analog mux: per-eye readings, the
// digital mask and the PID error.
#include <assert.h>
#include <stdio.h>

#include "Windify_SRCKit_LineSensor.h"
#include "Windify_SRCKit_Expander.h"

int mock_analog_values[16] = {};
unsigned long g_mock_millis = 0;
unsigned long g_mock_micros = 0;
int (*g_mock_analog_hook)(uint8_t pin) = nullptr;

namespace {

/**
 * Reading the ADC returns for the mux common pin.
 * @param pin Pin that is read.
 * @return The reading of the selected channel of the mux.
 */
int readMuxCommon(uint8_t pin) {
    (void)pin;
    return mockExpanderReadSelectedChannel();
}

/**
 * Move the mock clock forward.
 * @param millis Number of milliseconds to advance.
 */
void advanceClock(unsigned long millis) {
    g_mock_millis += millis;
    g_mock_micros += millis * 1000UL;
}

}  // namespace

int main() {
    g_mock_analog_hook = &readMuxCommon;

    WindifySrcKitLineSensorConfig config;
    config.adcPin = 32;
    config.calibrationDistanceMm = 2.5f;

    // The wiring must be usable.
    assert(windifySrcKitLineSensorBegin(config));
    assert(windifySrcKitLineSensorReady());

    // A calibration distance outside the range of the TCRT5000 is rejected.
    WindifySrcKitLineSensorConfig bad = config;
    bad.calibrationDistanceMm = 20.0f;
    assert(!windifySrcKitLineSensorBegin(bad));

    // A mux common that is not wired is rejected.
    WindifySrcKitLineSensorConfig unassigned = config;
    unassigned.adcPin = -1;
    assert(!windifySrcKitLineSensorBegin(unassigned));

    // A channel count outside the range of the mux is rejected.
    WindifySrcKitLineSensorConfig tooManyChannels = config;
    tooManyChannels.channelCount = 9;
    assert(!windifySrcKitLineSensorBegin(tooManyChannels));

    // Start again: the failed calls above must not have broken the sensor.
    assert(windifySrcKitLineSensorBegin(config));

    const int threshold = windifySrcKitLineSensorThreshold();
    assert(threshold > 0);

    // The white ground reflects more light than the black line, so the ground
    // reads above the threshold and the line reads below it.
    for (uint8_t channel = 0; channel < 5; ++channel) {
        setMockMuxChannelValue(channel, threshold + 100);
    }

    // The line sits under the centre eye.
    setMockMuxChannelValue(2, threshold - 100);
    advanceClock(10);
    assert(windifySrcKitLineSensorReadEye(2));
    assert(!windifySrcKitLineSensorReadEye(1));
    assert(windifySrcKitLineSensorMask() == 0b00100);
    assert(windifySrcKitLineSensorActiveCount() == 1);
    assert(windifySrcKitLineSensorError() == 0.0f);
    assert(!windifySrcKitLineSensorLineLost());
    assert(windifySrcKitLineSensorReadRaw(2) == threshold - 100);

    // The line sits under the outer left eye.
    for (uint8_t channel = 0; channel < 5; ++channel) {
        setMockMuxChannelValue(channel, threshold + 100);
    }
    setMockMuxChannelValue(0, threshold - 100);
    advanceClock(10);
    assert(windifySrcKitLineSensorMask() == 0b00001);
    assert(windifySrcKitLineSensorError() == -2.0f);
    assert(windifySrcKitLineSensorErrorNormalized() == -2.0f);

    // The line sits under the right eye.
    for (uint8_t channel = 0; channel < 5; ++channel) {
        setMockMuxChannelValue(channel, threshold + 100);
    }
    setMockMuxChannelValue(3, threshold - 100);
    advanceClock(10);
    assert(windifySrcKitLineSensorMask() == 0b01000);
    assert(windifySrcKitLineSensorError() == 1.0f);

    // Two eyes see the line: the error is the sum of the weights.
    for (uint8_t channel = 0; channel < 5; ++channel) {
        setMockMuxChannelValue(channel, threshold + 100);
    }
    setMockMuxChannelValue(1, threshold - 100);
    setMockMuxChannelValue(3, threshold - 100);
    advanceClock(10);
    assert(windifySrcKitLineSensorMask() == 0b01010);
    assert(windifySrcKitLineSensorActiveCount() == 2);
    assert(windifySrcKitLineSensorError() == 0.0f);
    assert(windifySrcKitLineSensorErrorNormalized() == 0.0f);

    // The line is lost: the last error is kept so a PID keeps driving.
    for (uint8_t channel = 0; channel < 5; ++channel) {
        setMockMuxChannelValue(channel, threshold + 100);
    }
    advanceClock(10);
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

    // The scan walks the channels of the mux and counts the cycles.
    assert(windifySrcKitLineSensorBegin(config));
    const unsigned long cyclesBefore = windifySrcKitLineSensorScanCount();
    advanceClock(10);
    assert(windifySrcKitLineSensorMask() == 0);
    assert(windifySrcKitLineSensorScanCount() == cyclesBefore + 1);
    assert(windifySrcKitLineSensorLastScanMicros() > 0);

    // The expander comes up in its safe state: every output LOW.
    assert(g_mock_expander_outputs == 0);

    // A bus failure leaves the sensor not ready, so a broken expander never
    // produces readings that mix channels.
    g_mock_expander_ready = false;
    assert(!windifySrcKitLineSensorBegin(config));
    g_mock_expander_ready = true;

    printf("ok: SRC Kit line sensor host test passed\n");
    return 0;
}
