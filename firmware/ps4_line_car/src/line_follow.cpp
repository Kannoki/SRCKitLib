#include "line_follow.h"

#include <Arduino.h>
#include <Windify_SRCKit_LineSensor.h>
#include <Windify_SRCKit_PID.h>

#include "config.h"
#include "drive.h"

namespace line_follow {
namespace {

constexpr int EYES = WINDIFY_SRCKIT_LINE_SENSOR_EYE_COUNT;
constexpr uint32_t ALL_EYES = (1UL << EYES) - 1;
constexpr int ADC_MAX = 4095;
constexpr size_t SWEEP_COUNT = sizeof(cfg::CALIBRATION_SWEEP_MS) / sizeof(cfg::CALIBRATION_SWEEP_MS[0]);

// Position of the centre eye in weight units; error is -2..2.
constexpr float CENTRE = (EYES - 1) / 2.0f;

// Calibration state.
size_t sweep = 0;
uint32_t sweepStartMs = 0;

WindifySrcKitPid pid;
float base = cfg::LINE_BASE_SPEED;
float lastPosition = 0.0f;   // Last known position, kept for the search direction.
uint32_t lineSeenMs = 0;
uint32_t finishBarSinceMs = 0;
bool blocked = false;
const char *reason = "";
float heldLeft = 0.0f;
float heldRight = 0.0f;
uint32_t heldSinceMs = 0;
bool commandHeld = false;

void driveFollowing(float left, float right, uint32_t nowMs, float dtSeconds) {
    if (!commandHeld || nowMs - heldSinceMs >= cfg::LINE_MOTOR_HOLD_MS) {
        heldLeft = left;
        heldRight = right;
        heldSinceMs = nowMs;
        commandHeld = true;
    }
    drive::autonomousTank(heldLeft, heldRight, dtSeconds);
}

struct LineSample {
    int raw[EYES];
    uint32_t mask;
    float position;
};

float eyeStrength(int eye, int raw) {
    if (cfg::LINE_SENSOR_DIGITAL) {
        return (raw == HIGH) == cfg::LINE_EYE_ACTIVE_HIGH ? 1.0f : 0.0f;
    }
    const int threshold = windifySrcKitLineSensorEyeThreshold(eye);
    const bool highMeansLine = windifySrcKitLineSensorInverted();
    const int delta = highMeansLine ? raw - threshold : threshold - raw;
    if (delta < 0) return 0.0f;
    const int span = highMeansLine ? ADC_MAX - threshold : threshold;
    if (span == 0) return 1.0f;
    return constrain(static_cast<float>(delta) / span, cfg::LINE_STRENGTH_MIN, 1.0f);
}

LineSample readLine() {
    LineSample sample = {};
    float weighted = 0.0f;
    float total = 0.0f;
    for (int eye = 0; eye < EYES; ++eye) {
        sample.raw[eye] = cfg::LINE_SENSOR_DIGITAL ? digitalRead(cfg::LINE_EYE_PINS[eye])
                                                  : windifySrcKitLineSensorReadRaw(eye);
        const float strength = eyeStrength(eye, sample.raw[eye]);
        if (strength > 0.0f) sample.mask |= (1UL << eye);
        weighted += (eye - CENTRE) * strength;
        total += strength;
    }
    if (total > 0.0f) sample.position = weighted / total;
    return sample;
}

}  // namespace

bool begin() {
    windifySrcKitPidInit(pid, cfg::LINE_KP, cfg::LINE_KI, cfg::LINE_KD,
                         -cfg::LINE_TURN_LIMIT, cfg::LINE_TURN_LIMIT);
    pid.integralLimit = cfg::LINE_INTEGRAL_LIMIT;

    if (cfg::LINE_SENSOR_DIGITAL) {
        for (int eye = 0; eye < EYES; ++eye) pinMode(cfg::LINE_EYE_PINS[eye], INPUT);
        return true;
    }

    WindifySrcKitLineSensorConfig config;
    config.calibrationDistanceMm = cfg::LINE_SENSOR_HEIGHT_MM;
    config.inverted = !cfg::LINE_ADC_INVERTED;
    for (int eye = 0; eye < EYES; ++eye) {
        config.eyePins[eye] = cfg::LINE_EYE_PINS[eye];
        // Core 3.1.3 needs the pin attached before the library sets its attenuation.
        analogRead(config.eyePins[eye]);
    }
    if (!windifySrcKitLineSensorBegin(config)) return false;
    windifySrcKitLineSensorSetThreshold(cfg::LINE_ADC_THRESHOLD);
    return true;
}

bool startCalibration(uint32_t nowMs) {
    if (cfg::LINE_SENSOR_DIGITAL || !windifySrcKitLineSensorReady()) return false;
    windifySrcKitLineSensorCalibrationBegin();
    sweep = 0;
    sweepStartMs = nowMs;
    return true;
}

void cancelCalibration() {
    // Reject the unfinished sweep so the previous thresholds stay in use.
    windifySrcKitLineSensorCalibrationEnd(ADC_MAX + 1);
}

Result stepCalibration(uint32_t nowMs, float dtSeconds) {
    if (sweep < SWEEP_COUNT && nowMs - sweepStartMs >= cfg::CALIBRATION_SWEEP_MS[sweep]) {
        ++sweep;
        sweepStartMs = nowMs;
    }
    if (sweep < SWEEP_COUNT) {
        // Even sweeps spin right, odd sweeps spin left.
        const float direction = (sweep % 2 == 0) ? 1.0f : -1.0f;
        drive::autonomousTank(direction * cfg::CALIBRATION_SPEED,
                              -direction * cfg::CALIBRATION_SPEED, dtSeconds);
        return Result::Running;
    }

    drive::brake();
    const bool ok = windifySrcKitLineSensorCalibrationEnd();
    for (int eye = 0; eye < EYES; ++eye) {
        Serial.printf("eye %d min %4d max %4d thr %4d\n", eye,
                      windifySrcKitLineSensorCalibrationMin(eye),
                      windifySrcKitLineSensorCalibrationMax(eye),
                      windifySrcKitLineSensorEyeThreshold(eye));
    }
    return ok ? Result::Done : Result::Failed;
}

bool start(uint32_t nowMs, bool resetOdometry) {
    if (!cfg::LINE_SENSOR_DIGITAL && !windifySrcKitLineSensorReady()) return false;
    if (resetOdometry) drive::resetOdometry();
    lastPosition = 0.0f;
    windifySrcKitPidReset(pid);
    lineSeenMs = nowMs;
    finishBarSinceMs = 0;
    blocked = false;
    commandHeld = false;
    reason = "";
    return true;
}

Result step(uint32_t nowMs, float dtSeconds, bool stopAtFinish, bool reverse) {
    // Obstacle: stop and wait, with hysteresis, then carry on.
    if (drive::guardOn() && !reverse) {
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
        commandHeld = false;
        lineSeenMs = nowMs;  // Waiting does not count as losing the line.
        finishBarSinceMs = 0;
        windifySrcKitPidReset(pid);
        return Result::Running;
    }

    const LineSample sample = readLine();

    // Finish marker: every eye on black for a while. A crossing line passes
    // under the sensor faster than LINE_FINISH_BAR_MS.
    if (stopAtFinish && cfg::LINE_STOP_AT_FINISH_BAR && sample.mask == ALL_EYES) {
        if (finishBarSinceMs == 0) finishBarSinceMs = nowMs;
        if (nowMs - finishBarSinceMs >= cfg::LINE_FINISH_BAR_MS) {
            reason = "finish bar";
            return Result::Done;
        }
    } else {
        finishBarSinceMs = 0;
    }

    if (sample.mask == 0) {
        if (nowMs - lineSeenMs >= cfg::LINE_LOST_STOP_MS) {
            reason = "line lost";
            return Result::Failed;
        }
        windifySrcKitPidReset(pid);
        // Spin in place towards the side the line was last seen on.
        const float side = lastPosition >= 0.0f ? 1.0f : -1.0f;
        driveFollowing(side * cfg::LINE_SEARCH_SPEED, -side * cfg::LINE_SEARCH_SPEED,
                       nowMs, dtSeconds);
        return Result::Running;
    }
    lineSeenMs = nowMs;
    const float pos = cfg::LINE_STEER_INVERT ? -sample.position : sample.position;
    lastPosition = pos;
    pid.derivativeSmoothing = dtSeconds / (cfg::LINE_DERIVATIVE_TAU_S + dtSeconds);
    const float speed = base * (1.0f - cfg::LINE_CORNER_SLOWDOWN * fabsf(pos) / CENTRE) *
                        (reverse ? 1.0f : drive::obstacleFactor());
    const float turn = constrain(-windifySrcKitPidUpdate(pid, 0.0f, pos, dtSeconds),
                                 -speed, speed);
    const float direction = reverse ? -1.0f : 1.0f;
    driveFollowing(direction * (speed + turn), direction * (speed - turn), nowMs, dtSeconds);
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
    return readLine().position;
}

uint32_t mask() {
    return readLine().mask;
}

void printRaw() {
    const LineSample sample = readLine();
    Serial.printf("raw %4d %4d %4d %4d %4d  mask %02lx pos %+.2f\n",
                  sample.raw[0], sample.raw[1], sample.raw[2], sample.raw[3], sample.raw[4],
                  static_cast<unsigned long>(sample.mask), sample.position);
}

}  // namespace line_follow
