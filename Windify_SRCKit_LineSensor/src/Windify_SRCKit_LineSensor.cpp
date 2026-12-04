#include "Windify_SRCKit_LineSensor.h"

#include <Arduino.h>
#include <math.h>
#include <Windify_SRCKit_Core.h>
#include <Windify_SRCKit_Expander.h>

namespace {

using namespace WindifySrcKitPins;

// The TCRT5000 is specified for a working distance of 0.2 mm to 15 mm, with
// the peak operating distance at 2.5 mm. A distance outside that range
// cannot be compensated.
constexpr float MinDistanceMm = 0.2f;
constexpr float MaxDistanceMm = 15.0f;
constexpr float PeakDistanceMm = 2.5f;

// ADC count of the white ground at the peak operating distance. The board
// reads the collector current of the phototransistor through a resistor, so
// the reading rises with the amount of reflected light.
constexpr int PeakDistanceCounts = 512;

// Exponent of the empirical fall-off of the collector current with the
// distance, taken from the relative collector current curve of the datasheet.
// The collector current falls roughly with the inverse of the distance.
constexpr float DistanceExponent = 1.4f;

constexpr unsigned long DefaultSampleIntervalMillis = 2;

// The mux has eight channels, five of them carry an eye.
constexpr int MaxChannelCount = 8;

// The ADC of the ESP32 classic is 12 bit wide.
constexpr int MaxAdcCounts = 4095;

struct LineSensorState {
    bool ready = false;
    WindifySrcKitLineSensorConfig config;

    // Latest state of every eye, true when the eye sees the line.
    bool eyeState[WINDIFY_SRCKIT_LINE_SENSOR_EYE_COUNT] = {};
    // Latest raw reading of every eye, in ADC counts.
    int eyeRaw[WINDIFY_SRCKIT_LINE_SENSOR_EYE_COUNT] = {};

    // Detection threshold, in ADC counts.
    int threshold = PeakDistanceCounts;

    // Last error that was computed while at least one eye saw the line.
    float lastError = 0.0f;
    // Same, for the normalised error.
    float lastNormalizedError = 0.0f;

    unsigned long lastSampleMs = 0;

    // Number of completed scan cycles.
    unsigned long scanCount = 0;
    // Duration of the last scan cycle, in microseconds.
    unsigned long lastScanMicros = 0;
    // True when the last scan cycle failed because the mux could not be
    // addressed.
    bool muxFailed = false;
};

LineSensorState sensor;
bool pollRegistered = false;

/**
 * Clamp a float into a range.
 * @param value Value to clamp.
 * @param low Lower bound.
 * @param high Upper bound.
 * @return The clamped value.
 */
float clampFloat(float value, float low, float high) {
    if (value < low) return low;
    if (value > high) return high;
    return value;
}

/**
 * Compute the detection threshold from the calibration distance.
 *
 * The collector current of the TCRT5000 falls off with the distance to the
 * reflecting surface, so a sensor that hangs too high sees less reflected
 * light and reads a lower value. The threshold follows the same power law,
 * referenced to the peak operating distance, so the detection stays sharp
 * over the whole range of the sensor.
 * @param distanceMm Calibration distance in millimetres.
 * @return The detection threshold in ADC counts.
 */
int thresholdForDistance(float distanceMm) {
    if (distanceMm <= 0.0f) return PeakDistanceCounts;
    const float ratio = PeakDistanceMm / distanceMm;
    const float scaled = PeakDistanceCounts * powf(ratio, DistanceExponent);
    const float clamped = clampFloat(scaled, 0.0f, static_cast<float>(MaxAdcCounts));
    return static_cast<int>(lroundf(clamped));
}

/**
 * Decide whether a raw reading means the eye sees the line.
 *
 * The black line reflects much less light than the white ground, so the line
 * is detected by a reading below the threshold.
 * @param raw Raw reading of the eye.
 * @return True when the eye sees the line.
 */
bool rawMeansLine(int raw) {
    const bool line = raw < sensor.threshold;
    return sensor.config.inverted ? !line : line;
}

/**
 * Run one scan cycle over every eye.
 *
 * Every eye is read through the common output of the mux, so a cycle walks
 * the channels of the mux: select the channel, wait for the mux to settle,
 * read the ADC and move on. A channel that cannot be selected leaves the
 * cycle broken, so the previous readings are kept and the failure is
 * reported through the ready flag.
 */
void scanEyes() {
    const unsigned long startedAt = micros();
    const int channels = sensor.config.channelCount;

    for (int index = 0; index < channels; ++index) {
        if (!windifySrcKitExpanderSelectMuxChannel(static_cast<uint8_t>(index))) {
            // The mux could not be addressed, so the readings of this cycle
            // would be a mix of channels. The last known state is kept.
            sensor.muxFailed = true;
            sensor.lastScanMicros = micros() - startedAt;
            return;
        }
        delayMicroseconds(sensor.config.settleMicros);
        const int raw = analogRead(sensor.config.adcPin);
        sensor.eyeRaw[index] = raw;
        sensor.eyeState[index] = rawMeansLine(raw);
    }

    sensor.muxFailed = false;
    sensor.scanCount++;
    sensor.lastScanMicros = micros() - startedAt;
}

/**
 * Sample every eye when the sampling period has passed.
 */
void sampleEyes() {
    if (!sensor.ready) return;
    const unsigned long now = millis();
    if (now - sensor.lastSampleMs < sensor.config.sampleIntervalMillis) return;
    sensor.lastSampleMs = now;
    scanEyes();
}

/**
 * Register the sampling poll once.
 */
void registerPollOnce() {
    if (pollRegistered) return;
    windifySrcKitAddInputPoll(sampleEyes);
    pollRegistered = true;
}

/**
 * Check that the wiring of the sensor is usable.
 * @param config Configuration to check.
 * @return True when the configuration can be used.
 */
bool wiringUsable(const WindifySrcKitLineSensorConfig &config) {
    if (config.adcPin == Unassigned) return false;
    if (config.channelCount <= 0 || config.channelCount > MaxChannelCount) return false;
    if (config.channelCount > WINDIFY_SRCKIT_LINE_SENSOR_EYE_COUNT) return false;
    return true;
}

}  // namespace

bool windifySrcKitLineSensorBegin(const WindifySrcKitLineSensorConfig &config) {
    if (!wiringUsable(config)) return false;
    if (config.calibrationDistanceMm < MinDistanceMm ||
        config.calibrationDistanceMm > MaxDistanceMm) {
        return false;
    }

    sensor.config = config;
    if (sensor.config.sampleIntervalMillis == 0) {
        sensor.config.sampleIntervalMillis = DefaultSampleIntervalMillis;
    }

    analogReadResolution(12);
    analogSetPinAttenuation(config.adcPin, ADC_11db);

    for (int index = 0; index < WINDIFY_SRCKIT_LINE_SENSOR_EYE_COUNT; ++index) {
        sensor.eyeState[index] = false;
        sensor.eyeRaw[index] = 0;
    }

    sensor.threshold = thresholdForDistance(sensor.config.calibrationDistanceMm);
    sensor.lastError = 0.0f;
    sensor.lastNormalizedError = 0.0f;
    sensor.lastSampleMs = 0;
    sensor.scanCount = 0;
    sensor.lastScanMicros = 0;
    sensor.muxFailed = false;
    sensor.ready = true;

    // The expander drives the select lines of the mux, so it has to be up
    // before the first scan.
    if (!windifySrcKitExpanderBegin()) {
        sensor.ready = false;
        return false;
    }

    scanEyes();
    registerPollOnce();
    return true;
}

bool windifySrcKitLineSensorBegin(float calibrationDistanceMm) {
    WindifySrcKitLineSensorConfig config;
    config.calibrationDistanceMm = calibrationDistanceMm;
    return windifySrcKitLineSensorBegin(config);
}

bool windifySrcKitLineSensorBegin(float calibrationDistanceMm, uint32_t settleMicros) {
    WindifySrcKitLineSensorConfig config;
    config.calibrationDistanceMm = calibrationDistanceMm;
    config.settleMicros = settleMicros;
    return windifySrcKitLineSensorBegin(config);
}

bool windifySrcKitLineSensorSetCalibrationDistance(float distanceMm) {
    if (distanceMm < MinDistanceMm || distanceMm > MaxDistanceMm) return false;
    sensor.config.calibrationDistanceMm = distanceMm;
    sensor.threshold = thresholdForDistance(distanceMm);
    return true;
}

float windifySrcKitLineSensorCalibrationDistance() {
    return sensor.config.calibrationDistanceMm;
}

int windifySrcKitLineSensorThreshold() {
    return sensor.threshold;
}

void windifySrcKitLineSensorSetThreshold(int counts) {
    sensor.threshold = counts < 0 ? 0 : (counts > MaxAdcCounts ? MaxAdcCounts : counts);
}

bool windifySrcKitLineSensorReadEye(int index) {
    if (index < 0 || index >= WINDIFY_SRCKIT_LINE_SENSOR_EYE_COUNT) return false;
    if (!sensor.ready) return false;
    sampleEyes();
    return sensor.eyeState[index];
}

int windifySrcKitLineSensorReadRaw(int index) {
    if (index < 0 || index >= WINDIFY_SRCKIT_LINE_SENSOR_EYE_COUNT) return 0;
    if (!sensor.ready) return 0;
    sampleEyes();
    return sensor.eyeRaw[index];
}

uint32_t windifySrcKitLineSensorMask() {
    if (!sensor.ready) return 0;
    sampleEyes();
    uint32_t mask = 0;
    for (int index = 0; index < WINDIFY_SRCKIT_LINE_SENSOR_EYE_COUNT; ++index) {
        if (sensor.eyeState[index]) {
            mask |= (1UL << index);
        }
    }
    return mask;
}

int windifySrcKitLineSensorActiveCount() {
    if (!sensor.ready) return 0;
    sampleEyes();
    int count = 0;
    for (int index = 0; index < WINDIFY_SRCKIT_LINE_SENSOR_EYE_COUNT; ++index) {
        if (sensor.eyeState[index]) count++;
    }
    return count;
}

float windifySrcKitLineSensorError() {
    if (!sensor.ready) return 0.0f;
    sampleEyes();

    float error = 0.0f;
    int active = 0;
    for (int index = 0; index < WINDIFY_SRCKIT_LINE_SENSOR_EYE_COUNT; ++index) {
        if (!sensor.eyeState[index]) continue;
        error += WINDIFY_SRCKIT_LINE_SENSOR_EYE_WEIGHTS[index];
        active++;
    }

    if (active == 0) {
        // The line is lost. The last known error is kept so a PID controller
        // keeps driving towards the side the line was last seen on.
        return sensor.lastError;
    }

    sensor.lastError = error;
    return error;
}

float windifySrcKitLineSensorErrorNormalized() {
    if (!sensor.ready) return 0.0f;
    sampleEyes();

    float error = 0.0f;
    int active = 0;
    for (int index = 0; index < WINDIFY_SRCKIT_LINE_SENSOR_EYE_COUNT; ++index) {
        if (!sensor.eyeState[index]) continue;
        error += WINDIFY_SRCKIT_LINE_SENSOR_EYE_WEIGHTS[index];
        active++;
    }

    if (active == 0) return sensor.lastNormalizedError;

    const float normalized = error / active;
    sensor.lastNormalizedError = normalized;
    return normalized;
}

bool windifySrcKitLineSensorLineLost() {
    return windifySrcKitLineSensorActiveCount() == 0;
}

bool windifySrcKitLineSensorReady() {
    return sensor.ready && !sensor.muxFailed;
}

unsigned long windifySrcKitLineSensorScanCount() {
    return sensor.scanCount;
}

unsigned long windifySrcKitLineSensorLastScanMicros() {
    return sensor.lastScanMicros;
}
