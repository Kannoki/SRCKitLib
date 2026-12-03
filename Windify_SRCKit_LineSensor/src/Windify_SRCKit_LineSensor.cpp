#include "Windify_SRCKit_LineSensor.h"

#include <Arduino.h>
#include <math.h>
#include <Windify_SRCKit_Core.h>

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

struct LineSensorState {
    bool ready = false;
    WindifySrcKitLineSensorConfig config;

    // Latest state of every eye, true when the eye sees the line.
    bool eyeState[WINDIFY_SRCKIT_LINE_SENSOR_EYE_COUNT] = {};
    // Latest raw reading of every eye, in ADC counts.
    int eyeRaw[WINDIFY_SRCKIT_LINE_SENSOR_EYE_COUNT] = {};

    // Detection threshold of the analog mode, in ADC counts.
    int threshold = PeakDistanceCounts;

    // Last error that was computed while at least one eye saw the line.
    float lastError = 0.0f;
    // Same, for the normalised error.
    float lastNormalizedError = 0.0f;

    unsigned long lastSampleMs = 0;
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
 * Compute the detection threshold of the analog mode from the calibration
 * distance.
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
    const float clamped = clampFloat(scaled, 0.0f, 4095.0f);
    return static_cast<int>(lroundf(clamped));
}

/**
 * Read the raw value of a single eye.
 * @param index Index of the eye, 0 to 4.
 * @return The reading in ADC counts, 0 in digital mode.
 */
int readRawEye(int index) {
    if (index < 0 || index >= WINDIFY_SRCKIT_LINE_SENSOR_EYE_COUNT) return 0;
    const int pin = sensor.config.eyePins[index];
    if (pin == Unassigned) return 0;
    if (sensor.config.mode == WindifySrcKitLineSensorModeAnalog) {
        return analogRead(pin);
    }
    return digitalRead(pin) == HIGH ? 1 : 0;
}

/**
 * Decide whether a raw reading means the eye sees the line.
 *
 * In analog mode the black line reflects much less light than the white
 * ground, so the line is detected by a reading below the threshold. In
 * digital mode the board has already compared the phototransistor against
 * its own reference, so any level of the configured polarity means the line.
 * @param raw Raw reading of the eye.
 * @return True when the eye sees the line.
 */
bool rawMeansLine(int raw) {
    bool line;
    if (sensor.config.mode == WindifySrcKitLineSensorModeAnalog) {
        line = raw < sensor.threshold;
    } else {
        line = raw != 0;
    }
    return sensor.config.inverted ? !line : line;
}

/**
 * Sample every eye.
 */
void sampleEyes() {
    const unsigned long now = millis();
    if (now - sensor.lastSampleMs < sensor.config.sampleIntervalMillis) return;
    sensor.lastSampleMs = now;

    for (int index = 0; index < WINDIFY_SRCKIT_LINE_SENSOR_EYE_COUNT; ++index) {
        const int raw = readRawEye(index);
        sensor.eyeRaw[index] = raw;
        sensor.eyeState[index] = rawMeansLine(raw);
    }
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
 * Check that the wiring of the eyes is usable.
 * @param config Configuration to check.
 * @return True when the configuration can be used.
 */
bool pinsUsable(const WindifySrcKitLineSensorConfig &config) {
    for (int index = 0; index < WINDIFY_SRCKIT_LINE_SENSOR_EYE_COUNT; ++index) {
        const int pin = config.eyePins[index];
        if (pin == Unassigned) return false;
        for (int other = 0; other < index; ++other) {
            if (config.eyePins[other] == pin) return false;
        }
    }
    return true;
}

}  // namespace

bool windifySrcKitLineSensorBegin(const WindifySrcKitLineSensorConfig &config) {
    if (!pinsUsable(config)) return false;
    if (config.calibrationDistanceMm < MinDistanceMm ||
        config.calibrationDistanceMm > MaxDistanceMm) {
        return false;
    }

    sensor.config = config;
    if (sensor.config.sampleIntervalMillis == 0) {
        sensor.config.sampleIntervalMillis = DefaultSampleIntervalMillis;
    }

    for (int index = 0; index < WINDIFY_SRCKIT_LINE_SENSOR_EYE_COUNT; ++index) {
        pinMode(sensor.config.eyePins[index], INPUT_PULLUP);
        sensor.eyeState[index] = false;
        sensor.eyeRaw[index] = 0;
    }

    sensor.threshold = thresholdForDistance(sensor.config.calibrationDistanceMm);
    sensor.lastError = 0.0f;
    sensor.lastNormalizedError = 0.0f;
    sensor.lastSampleMs = 0;
    sensor.ready = true;

    sampleEyes();
    registerPollOnce();
    return true;
}

bool windifySrcKitLineSensorBegin(float calibrationDistanceMm) {
    WindifySrcKitLineSensorConfig config;
    config.calibrationDistanceMm = calibrationDistanceMm;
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
    sensor.threshold = counts < 0 ? 0 : (counts > 4095 ? 4095 : counts);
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
    return sensor.ready;
}
