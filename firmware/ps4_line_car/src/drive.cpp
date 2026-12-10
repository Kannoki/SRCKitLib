#include "drive.h"

#include <Arduino.h>
#include <Windify_SRCKit_Encoder.h>
#include <Windify_SRCKit_MHSensor.h>

#include "config.h"

namespace drive {
namespace {

float output[2] = {0.0f, 0.0f};  // Last applied duty after slew, percent.
bool braked = true;
bool guard = cfg::OBSTACLE_GUARD_DEFAULT_ON;

float clampPercent(float value) {
    if (value > 100.0f) return 100.0f;
    if (value < -100.0f) return -100.0f;
    return value;
}

float slewTowards(float current, float target, float maxStep) {
    if (target > current + maxStep) return current + maxStep;
    if (target < current - maxStep) return current - maxStep;
    return target;
}

void apply(float left, float right) {
    windifySrcKitMotorSetSpeed(LEFT, cfg::INVERT_LEFT_MOTOR ? -left : left);
    windifySrcKitMotorSetSpeed(RIGHT, cfg::INVERT_RIGHT_MOTOR ? -right : right);
}

WindifySrcKitMotorConfig motorConfig(int index, bool invertEncoder) {
    // Pins from Windify_SRCKit_Pins.h: DRV8871 IN1/IN2 and quadrature A/B.
    WindifySrcKitMotorConfig config = windifySrcKitMotorDefaultConfig(index);
    config.maxRpm = cfg::MOTOR_MAX_RPM;
    config.pulsesPerRevolution = cfg::ENCODER_COUNTS_PER_MOTOR_REV;
    config.gearRatio = cfg::GEAR_RATIO;
    config.encoderOnOutputShaft = false;
    config.maxDutyPercent = 100.0f;  // 12 V motors on a 3S pack.
    config.invertEncoder = invertEncoder;
    return config;
}

}  // namespace

bool begin() {
    const bool left = windifySrcKitMotorBegin(LEFT, motorConfig(LEFT, cfg::INVERT_LEFT_ENCODER));
    const bool right =
        windifySrcKitMotorBegin(RIGHT, motorConfig(RIGHT, cfg::INVERT_RIGHT_ENCODER));
    if (cfg::SONAR_ENABLED) windifySrcKitHcSr04Begin();
    brake();
    return left && right;
}

void tank(float leftPercent, float rightPercent, float dtSeconds) {
    const float step = cfg::DRIVE_SLEW_PERCENT_PER_S * dtSeconds;
    output[LEFT] = slewTowards(output[LEFT], clampPercent(leftPercent), step);
    output[RIGHT] = slewTowards(output[RIGHT], clampPercent(rightPercent), step);

    if (output[LEFT] == 0.0f && output[RIGHT] == 0.0f) {
        // Hold still with the short brake instead of coasting.
        if (!braked) brake();
        return;
    }
    braked = false;
    apply(output[LEFT], output[RIGHT]);
}

void arcade(float throttle, float turn, float capPercent, float dtSeconds) {
    // The guard only limits forward motion: reversing away and turning in
    // place stay possible next to an obstacle.
    if (throttle > 0.0f) throttle *= obstacleFactor();

    float left = throttle + cfg::TURN_GAIN * turn;
    float right = throttle - cfg::TURN_GAIN * turn;
    const float larger = fmaxf(fabsf(left), fabsf(right));
    if (larger > 1.0f) {
        left /= larger;
        right /= larger;
    }
    tank(left * capPercent, right * capPercent, dtSeconds);
}

void autonomousTank(float leftPercent, float rightPercent, float dtSeconds) {
    tank(cfg::LINE_INVERT_LEFT_MOTOR ? -leftPercent : leftPercent,
         cfg::LINE_INVERT_RIGHT_MOTOR ? -rightPercent : rightPercent, dtSeconds);
}

void brake() {
    output[LEFT] = output[RIGHT] = 0.0f;
    windifySrcKitMotorBrake(LEFT);
    windifySrcKitMotorBrake(RIGHT);
    braked = true;
}

int distanceMm() {
    return cfg::SONAR_ENABLED ? windifySrcKitHcSr04DistanceMm() : -1;
}

float obstacleFactor() {
    if (!guard) return 1.0f;
    const int mm = distanceMm();
    // -1: no echo in range, so the way is clear.
    if (mm < 0 || mm >= cfg::OBSTACLE_SLOW_MM) return 1.0f;
    if (mm <= cfg::OBSTACLE_STOP_MM) return 0.0f;
    return static_cast<float>(mm - cfg::OBSTACLE_STOP_MM) /
           (cfg::OBSTACLE_SLOW_MM - cfg::OBSTACLE_STOP_MM);
}

void setGuard(bool on) { guard = on && cfg::SONAR_ENABLED; }
bool guardOn() { return guard; }

float rpm(int side) {
    return windifySrcKitMotorRpm(side);
}

float travelledCm(int side) {
    const float counts = static_cast<float>(windifySrcKitMotorCount(side));
    const float countsPerTurn = windifySrcKitMotorCountsPerWheelRevolution(side);
    if (countsPerTurn <= 0.0f) return 0.0f;
    return counts / countsPerTurn * PI * cfg::WHEEL_DIAMETER_MM / 10.0f;
}

float travelledCm() {
    return (travelledCm(LEFT) + travelledCm(RIGHT)) * 0.5f;
}

float autonomousTravelledCm(int side) {
    const bool inverted = side == LEFT ? cfg::LINE_INVERT_LEFT_MOTOR
                                       : cfg::LINE_INVERT_RIGHT_MOTOR;
    return inverted ? -travelledCm(side) : travelledCm(side);
}

void resetOdometry() {
    windifySrcKitMotorResetCount(LEFT);
    windifySrcKitMotorResetCount(RIGHT);
}

}  // namespace drive
