#include "line_follow.h"

#include <Arduino.h>
#include <Windify_SRCKit_LineSensor.h>

#include "config.h"
#include "drive.h"

namespace line_follow {
namespace {

constexpr uint32_t ALL_EYES = (1UL << WINDIFY_SRCKIT_LINE_SENSOR_EYE_COUNT) - 1;
constexpr size_t SWEEP_COUNT = sizeof(cfg::CALIBRATION_SWEEP_MS) / sizeof(cfg::CALIBRATION_SWEEP_MS[0]);

// Calibration state.
size_t sweep = 0;
uint32_t sweepStartMs = 0;

// Follower state.
float base = cfg::LINE_BASE_SPEED;
float lastPosition = 0.0f;
uint32_t lineSeenMs = 0;
uint32_t finishBarSinceMs = 0;
bool blocked = false;
const char *reason = "";

float clampPercent(float value) {
    if (value > 100.0f) return 100.0f;
    if (value < -100.0f) return -100.0f;
    return value;
}

}  // namespace

bool begin() {
    // Direct wiring: one ADC1 pin per eye, from Windify_SRCKit_Pins.h. The
    // digital outputs of the module are read through analogRead, and the
    // calibration puts each threshold halfway between low and high.
    WindifySrcKitLineSensorConfig config;
    config.calibrationDistanceMm = cfg::LINE_SENSOR_HEIGHT_MM;
    config.sampleIntervalMillis = 2;
    for (int eye = 0; eye < WINDIFY_SRCKIT_LINE_SENSOR_EYE_COUNT; ++eye) {
        config.eyePins[eye] = cfg::LINE_EYE_PINS[eye];
    }
    // Core 3.x only accepts analogSetPinAttenuation (called by the library)
    // on a pin that is already an ADC channel; one read attaches it.
    for (int eye = 0; eye < WINDIFY_SRCKIT_LINE_SENSOR_EYE_COUNT; ++eye) {
        analogRead(config.eyePins[eye]);
    }
    return windifySrcKitLineSensorBegin(config);
}

void startCalibration(uint32_t nowMs) {
    windifySrcKitLineSensorCalibrationBegin();
    sweep = 0;
    sweepStartMs = nowMs;
}

Result stepCalibration(uint32_t nowMs, float dtSeconds) {
    if (sweep < SWEEP_COUNT && nowMs - sweepStartMs >= cfg::CALIBRATION_SWEEP_MS[sweep]) {
        ++sweep;
        sweepStartMs = nowMs;
    }
    if (sweep < SWEEP_COUNT) {
        // Even sweeps spin right, odd sweeps spin left.
        const float direction = (sweep % 2 == 0) ? 1.0f : -1.0f;
        drive::tank(direction * cfg::CALIBRATION_SPEED, -direction * cfg::CALIBRATION_SPEED,
                    dtSeconds);
        return Result::Running;
    }

    drive::brake();
    const bool ok = windifySrcKitLineSensorCalibrationEnd();
    for (int eye = 0; eye < WINDIFY_SRCKIT_LINE_SENSOR_EYE_COUNT; ++eye) {
        Serial.printf("eye %d min %4d max %4d thr %4d\n", eye,
                      windifySrcKitLineSensorCalibrationMin(eye),
                      windifySrcKitLineSensorCalibrationMax(eye),
                      windifySrcKitLineSensorEyeThreshold(eye));
    }
    return ok ? Result::Done : Result::Failed;
}

bool calibrated() {
    return windifySrcKitLineSensorCalibrated();
}

bool start(uint32_t nowMs) {
    if (!calibrated()) return false;
    drive::resetOdometry();
    lastPosition = windifySrcKitLineSensorPosition();
    lineSeenMs = nowMs;
    finishBarSinceMs = 0;
    blocked = false;
    reason = "";
    return true;
}

Result step(uint32_t nowMs, float dtSeconds) {
    // Obstacle: stop and wait, with hysteresis, then carry on.
    if (drive::guardOn()) {
        const int mm = drive::distanceMm();
        const bool near = mm >= 0 && mm <= cfg::OBSTACLE_STOP_MM;
        const bool clear = mm < 0 || mm >= cfg::OBSTACLE_RESUME_MM;
        if (!blocked && near) {
            blocked = true;
            Serial.println("line: obstacle, waiting");
        } else if (blocked && clear) {
            blocked = false;
            Serial.println("line: obstacle cleared");
        }
    } else {
        blocked = false;
    }
    if (blocked) {
        drive::brake();
        lineSeenMs = nowMs;  // Waiting does not count as losing the line.
        return Result::Running;
    }

    const uint32_t mask = windifySrcKitLineSensorMask();

    // Finish marker: every eye on black for a while. A crossing line passes
    // under the sensor faster than LINE_FINISH_BAR_MS.
    if (cfg::LINE_STOP_AT_FINISH_BAR && mask == ALL_EYES) {
        if (finishBarSinceMs == 0) finishBarSinceMs = nowMs;
        if (nowMs - finishBarSinceMs >= cfg::LINE_FINISH_BAR_MS) {
            reason = "finish bar";
            return Result::Done;
        }
    } else {
        finishBarSinceMs = 0;
    }

    if (mask == 0) {
        // Line lost: spin towards the side it was last seen on.
        if (nowMs - lineSeenMs >= cfg::LINE_LOST_STOP_MS) {
            reason = "line lost";
            return Result::Failed;
        }
        const float side = lastPosition >= 0.0f ? 1.0f : -1.0f;
        drive::tank(side * cfg::LINE_SEARCH_SPEED, -side * cfg::LINE_SEARCH_SPEED, dtSeconds);
        return Result::Running;
    }
    lineSeenMs = nowMs;

    // Positive position: the line is to the right, so the left wheel speeds up.
    const float pos = windifySrcKitLineSensorPosition();
    const float derivative = dtSeconds > 0.0f ? (pos - lastPosition) / dtSeconds : 0.0f;
    lastPosition = pos;

    const float turn = cfg::LINE_KP * pos + cfg::LINE_KD * derivative;
    const float speed = base * (1.0f - cfg::LINE_CORNER_SLOWDOWN * fabsf(pos) / 2.0f) *
                        drive::obstacleFactor();
    drive::tank(clampPercent(speed + turn), clampPercent(speed - turn), dtSeconds);
    return Result::Running;
}

const char *stopReason() {
    return reason;
}

float baseSpeed() {
    return base;
}

void adjustBaseSpeed(float delta) {
    base = constrain(base + delta, cfg::LINE_BASE_SPEED_MIN, cfg::LINE_BASE_SPEED_MAX);
}

float position() {
    return windifySrcKitLineSensorPosition();
}

void printRaw() {
    Serial.printf("raw %4d %4d %4d %4d %4d  mask %02lx pos %+.2f\n",
                  windifySrcKitLineSensorReadRaw(0), windifySrcKitLineSensorReadRaw(1),
                  windifySrcKitLineSensorReadRaw(2), windifySrcKitLineSensorReadRaw(3),
                  windifySrcKitLineSensorReadRaw(4),
                  static_cast<unsigned long>(windifySrcKitLineSensorMask()),
                  windifySrcKitLineSensorPosition());
}

}  // namespace line_follow
