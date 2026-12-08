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

// Sum of the darkness of all eyes below which the analog position counts the
// line as lost.
constexpr float MinDarknessSum = 0.35f;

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

    // True when every eye is read from its own pin instead of the mux.
    bool direct = false;

    // Detection threshold of every eye, in ADC counts.
    int threshold[WINDIFY_SRCKIT_LINE_SENSOR_EYE_COUNT] = {};

    // Calibration: extremes of every eye and the polarity reference.
    bool calibrating = false;
    bool calibrated = false;
    int calMin[WINDIFY_SRCKIT_LINE_SENSOR_EYE_COUNT] = {};
    int calMax[WINDIFY_SRCKIT_LINE_SENSOR_EYE_COUNT] = {};
    int calCentreStart = 0;

    // Last analog position computed while the line was seen.
    float lastPosition = 0.0f;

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
bool rawMeansLine(int index, int raw) {
    const bool line = raw < sensor.threshold[index];
    return sensor.config.inverted ? !line : line;
}

/**
 * Set the same threshold on every eye.
 * @param counts Threshold in ADC counts.
 */
void setAllThresholds(int counts) {
    for (int &threshold : sensor.threshold) threshold = counts;
}

/**
 * Store one reading of an eye and feed the running calibration.
 * @param index Eye index.
 * @param raw Raw reading of the eye.
 */
void storeReading(int index, int raw) {
    sensor.eyeRaw[index] = raw;
    sensor.eyeState[index] = rawMeansLine(index, raw);
    if (!sensor.calibrating) return;
    if (raw < sensor.calMin[index]) sensor.calMin[index] = raw;
    if (raw > sensor.calMax[index]) sensor.calMax[index] = raw;
}

/**
 * Run one scan cycle with every eye on its own ADC pin.
 */
void scanEyesDirect() {
    const unsigned long startedAt = micros();
    for (int index = 0; index < sensor.config.channelCount; ++index) {
        storeReading(index, analogRead(sensor.config.eyePins[index]));
    }
    sensor.scanCount++;
    sensor.lastScanMicros = micros() - startedAt;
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
    if (sensor.direct) {
        scanEyesDirect();
        return;
    }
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
        storeReading(index, analogRead(sensor.config.adcPin));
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
    if (config.channelCount <= 0 || config.channelCount > MaxChannelCount) return false;
    if (config.channelCount > WINDIFY_SRCKIT_LINE_SENSOR_EYE_COUNT) return false;
    if (config.adcPin != Unassigned) return true;
    // Direct wiring: every eye that is read needs its own, distinct pin.
    for (int index = 0; index < config.channelCount; ++index) {
        if (config.eyePins[index] == Unassigned) return false;
        for (int other = 0; other < index; ++other) {
            if (config.eyePins[other] == config.eyePins[index]) return false;
        }
    }
    return true;
}

/**
 * Darkness of an eye after calibration: 0 over the ground, 1 over the line.
 * @param index Eye index.
 * @return Darkness, clamped to 0..1.
 */
float eyeDarkness(int index) {
    const float span = static_cast<float>(sensor.calMax[index] - sensor.calMin[index]);
    if (span <= 0.0f) return 0.0f;
    const float high = (sensor.eyeRaw[index] - sensor.calMin[index]) / span;
    // A line that reads low is dark when the reading is close to the minimum.
    return clampFloat(sensor.config.inverted ? high : 1.0f - high, 0.0f, 1.0f);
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

    sensor.direct = config.adcPin == Unassigned;
    analogReadResolution(12);
    if (sensor.direct) {
        for (int index = 0; index < config.channelCount; ++index) {
            analogSetPinAttenuation(config.eyePins[index], ADC_11db);
        }
    } else {
        analogSetPinAttenuation(config.adcPin, ADC_11db);
    }

    for (int index = 0; index < WINDIFY_SRCKIT_LINE_SENSOR_EYE_COUNT; ++index) {
        sensor.eyeState[index] = false;
        sensor.eyeRaw[index] = 0;
    }

    setAllThresholds(thresholdForDistance(sensor.config.calibrationDistanceMm));
    sensor.calibrating = false;
    sensor.calibrated = false;
    sensor.lastPosition = 0.0f;
    sensor.lastError = 0.0f;
    sensor.lastNormalizedError = 0.0f;
    sensor.lastSampleMs = 0;
    sensor.scanCount = 0;
    sensor.lastScanMicros = 0;
    sensor.muxFailed = false;
    sensor.ready = true;

    // In mux wiring the expander drives the select lines, so it has to be up
    // before the first scan.
    if (!sensor.direct && !windifySrcKitExpanderBegin()) {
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
    setAllThresholds(thresholdForDistance(distanceMm));
    sensor.calibrated = false;
    return true;
}

float windifySrcKitLineSensorCalibrationDistance() {
    return sensor.config.calibrationDistanceMm;
}

int windifySrcKitLineSensorThreshold() {
    return sensor.threshold[0];
}

int windifySrcKitLineSensorEyeThreshold(int index) {
    if (index < 0 || index >= WINDIFY_SRCKIT_LINE_SENSOR_EYE_COUNT) return 0;
    return sensor.threshold[index];
}

void windifySrcKitLineSensorSetThreshold(int counts) {
    setAllThresholds(counts < 0 ? 0 : (counts > MaxAdcCounts ? MaxAdcCounts : counts));
    sensor.calibrated = false;
}

void windifySrcKitLineSensorCalibrationBegin() {
    if (!sensor.ready) return;
    for (int index = 0; index < WINDIFY_SRCKIT_LINE_SENSOR_EYE_COUNT; ++index) {
        sensor.calMin[index] = MaxAdcCounts;
        sensor.calMax[index] = 0;
    }
    sensor.calibrating = true;
    scanEyes();
    sensor.calCentreStart = sensor.eyeRaw[WindifySrcKitLineSensorEyeCentre];
}

bool windifySrcKitLineSensorCalibrationEnd(int minContrastCounts) {
    if (!sensor.calibrating) return false;
    sensor.calibrating = false;

    const int count = sensor.config.channelCount;
    for (int index = 0; index < count; ++index) {
        if (sensor.calMax[index] - sensor.calMin[index] < minContrastCounts) return false;
    }

    // The centre eye started over the line: the side of its range it started
    // on tells whether the line reads low or high.
    const int centre = WindifySrcKitLineSensorEyeCentre;
    if (centre < count) {
        sensor.config.inverted = (sensor.calCentreStart - sensor.calMin[centre]) >
                                 (sensor.calMax[centre] - sensor.calCentreStart);
    }
    for (int index = 0; index < count; ++index) {
        sensor.threshold[index] = (sensor.calMin[index] + sensor.calMax[index]) / 2;
    }
    sensor.calibrated = true;
    sensor.lastPosition = 0.0f;
    scanEyes();
    return true;
}

bool windifySrcKitLineSensorCalibrated() {
    return sensor.calibrated;
}

bool windifySrcKitLineSensorCalibrating() {
    return sensor.calibrating;
}

int windifySrcKitLineSensorCalibrationMin(int index) {
    if (index < 0 || index >= WINDIFY_SRCKIT_LINE_SENSOR_EYE_COUNT) return 0;
    return sensor.calMin[index];
}

int windifySrcKitLineSensorCalibrationMax(int index) {
    if (index < 0 || index >= WINDIFY_SRCKIT_LINE_SENSOR_EYE_COUNT) return 0;
    return sensor.calMax[index];
}

bool windifySrcKitLineSensorInverted() {
    return sensor.config.inverted;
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

float windifySrcKitLineSensorPosition() {
    if (!sensor.ready) return 0.0f;
    if (!sensor.calibrated) return windifySrcKitLineSensorErrorNormalized();
    sampleEyes();

    float weighted = 0.0f;
    float total = 0.0f;
    for (int index = 0; index < sensor.config.channelCount; ++index) {
        const float darkness = eyeDarkness(index);
        weighted += darkness * WINDIFY_SRCKIT_LINE_SENSOR_EYE_WEIGHTS[index];
        total += darkness;
    }
    if (total < MinDarknessSum) return sensor.lastPosition;
    sensor.lastPosition = weighted / total;
    return sensor.lastPosition;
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
