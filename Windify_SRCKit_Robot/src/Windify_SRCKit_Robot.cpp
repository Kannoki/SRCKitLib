#include "Windify_SRCKit_Robot.h"

#include <Windify_SRCKit_Encoder.h>
#include <Windify_SRCKit_LineSensor.h>
#include <math.h>

namespace {
constexpr unsigned long LineLostTimeoutMs = 200;
constexpr unsigned long EncoderStallTimeoutMs = 750;
constexpr unsigned long BrakeHoldMs = 50;
constexpr unsigned long ControlPeriodMs = 25;
constexpr uint32_t AllLineEyes = (1UL << WINDIFY_SRCKIT_LINE_SENSOR_EYE_COUNT) - 1;
constexpr float Pi = 3.14159265f;
constexpr float SlowdownDistanceCm = 5.0f;
constexpr float YawRadiansPerSecondPerError = 0.4f;
constexpr float RpmPerRadianPerSecond = 60.0f / (2.0f * Pi);
const float MaxSpeedRpm = WindifySrcKitMotorConfig{}.maxRpm;

bool beginMotor(int index) {
    if (windifySrcKitMotorReady(index)) return true;
    return windifySrcKitMotorBegin(index, windifySrcKitMotorDefaultConfig(index));
}
}  // namespace

bool WindifySrcKitRobot::begin(int leftPort, int rightPort) {
    if (moving_) return false;
    if (ready_) stop();
    ready_ = false;
    if (leftPort < 1 || leftPort > 2 || rightPort < 1 || rightPort > 2 || leftPort == rightPort) return false;

    leftMotor_ = leftPort - 1;
    rightMotor_ = rightPort - 1;
    ready_ = beginMotor(leftMotor_) && beginMotor(rightMotor_);
    return ready_;
}

bool WindifySrcKitRobot::begin(const WindifySrcKitMotorConfig &left,
                               const WindifySrcKitMotorConfig &right) {
    if (moving_) return false;
    if (ready_) stop();
    ready_ = false;
    leftMotor_ = 0;
    rightMotor_ = 1;
    ready_ = windifySrcKitMotorBegin(leftMotor_, left) && windifySrcKitMotorBegin(rightMotor_, right);
    return ready_;
}

void WindifySrcKitRobot::setDimensions(float wheelDiameterMm, float trackWidthMm) {
    if (!isfinite(wheelDiameterMm) || wheelDiameterMm <= 0.0f ||
        !isfinite(trackWidthMm) || trackWidthMm <= 0.0f) return;
    wheelDiameterMm_ = wheelDiameterMm;
    trackWidthMm_ = trackWidthMm;
}

void WindifySrcKitRobot::setSpeed(float speedRpm, float minSpeedRpm) {
    if (!isfinite(speedRpm) || !isfinite(minSpeedRpm)) return;
    speedRpm_ = fminf(MaxSpeedRpm, fmaxf(0.0f, speedRpm));
    minSpeedRpm_ = fminf(speedRpm_, fmaxf(0.0f, minSpeedRpm));
}

void WindifySrcKitRobot::moveCentimeters(float distanceCm, bool brake) {
    if (!ready_ || moving_ || speedRpm_ <= 0.0f || !isfinite(distanceCm) || distanceCm <= 0.0f) return;

    struct WheelTravel {
        int motor;
        float countsPerCm;
        uint32_t startCount;
        float furthestCount;
        unsigned long lastProgress;
        bool reached;
    };
    const float circumferenceCm = Pi * (wheelDiameterMm_ / 10.0f);
    const unsigned long start = millis();
    WheelTravel wheels[] = {
        {leftMotor_, windifySrcKitMotorCountsPerWheelRevolution(leftMotor_) / circumferenceCm,
         static_cast<uint32_t>(windifySrcKitMotorCount(leftMotor_)), 0.0f, start, false},
        {rightMotor_, windifySrcKitMotorCountsPerWheelRevolution(rightMotor_) / circumferenceCm,
         static_cast<uint32_t>(windifySrcKitMotorCount(rightMotor_)), 0.0f, start, false},
    };
    for (const auto &wheel : wheels) {
        const float targetCount = distanceCm * wheel.countsPerCm;
        // Read the signed change from the starting count across rollover.
        if (!isfinite(targetCount) || targetCount <= 0.0f || targetCount >= 2147483648.0f) return;
    }

    moving_ = true;
    unsigned long lastControl = start - ControlPeriodMs;
    while (speedRpm_ > 0.0f) {
        const unsigned long now = millis();
        const bool updateSpeed = now - lastControl >= ControlPeriodMs;
        if (updateSpeed) lastControl = now;
        bool stalled = false;
        for (auto &wheel : wheels) {
            if (wheel.reached) continue;
            const uint32_t count = windifySrcKitMotorCount(wheel.motor);
            const float travelCount = fabsf(static_cast<int32_t>(count - wheel.startCount));
            const float remainingCount = distanceCm * wheel.countsPerCm - travelCount;
            if (remainingCount <= 0.0f) {
                windifySrcKitMotorStop(wheel.motor);
                wheel.reached = true;
                continue;
            }
            if (travelCount > wheel.furthestCount) {
                wheel.furthestCount = travelCount;
                wheel.lastProgress = now;
            }
            if (now - wheel.lastProgress >= EncoderStallTimeoutMs) {
                stalled = true;
                break;
            }
            if (updateSpeed) {
                const float pace = fminf(1.0f, remainingCount / (wheel.countsPerCm * SlowdownDistanceCm));
                // A zero minimum disables the ramp so the target RPM never
                // tapers down to a duty too small to move the last counts.
                const float rpm = minSpeedRpm_ > 0.0f ? minSpeedRpm_ + (speedRpm_ - minSpeedRpm_) * pace : speedRpm_;
                windifySrcKitMotorSetRpm(wheel.motor, rpm);
            }
        }
        if (stalled || (wheels[0].reached && wheels[1].reached)) break;
        windifySrcKitDelay(1);
    }
    finishMove(brake);
}

void WindifySrcKitRobot::moveForSeconds(float seconds, bool brake) {
    const double durationMs = static_cast<double>(seconds) * 1000.0;
    if (!ready_ || moving_ || speedRpm_ <= 0.0f ||
        !isfinite(durationMs) || durationMs <= 0.0 || durationMs > UINT32_MAX) return;

    moving_ = true;
    const unsigned long start = millis();
    unsigned long lastControl = start - ControlPeriodMs;
    while (speedRpm_ > 0.0f) {
        const unsigned long now = millis();
        if (now - start >= durationMs) break;
        if (now - lastControl >= ControlPeriodMs) {
            lastControl = now;
            windifySrcKitMotorSetRpm(leftMotor_, speedRpm_);
            windifySrcKitMotorSetRpm(rightMotor_, speedRpm_);
        }
        windifySrcKitDelay(1);
    }
    finishMove(brake);
}

void WindifySrcKitRobot::followLineUntilEnd() {
    if (!ready_ || moving_ || !windifySrcKitLineSensorReady()) return;
    moving_ = true;
    unsigned long lastLine = millis();
    unsigned long lastControl = lastLine - ControlPeriodMs;
    while (speedRpm_ > 0.0f && windifySrcKitLineSensorReady()) {
        const unsigned long now = millis();
        const uint32_t mask = windifySrcKitLineSensorMask();
        if (!windifySrcKitLineSensorReady()) break;
        if (mask == AllLineEyes) {
            finishMove(true);
            return;
        }
        if (mask == 0) {
            stop();
            if (now - lastLine >= LineLostTimeoutMs) break;
        } else {
            lastLine = now;
            if (now - lastControl >= ControlPeriodMs) {
                lastControl = now;
                // Convert the requested turn rate to a wheel RPM difference
                // using the track width and wheel radius.
                const float turnRpm = windifySrcKitLineSensorPosition() *
                    YawRadiansPerSecondPerError * RpmPerRadianPerSecond * trackWidthMm_ / wheelDiameterMm_;
                windifySrcKitMotorSetRpm(leftMotor_, fminf(MaxSpeedRpm, fmaxf(minSpeedRpm_, speedRpm_ + turnRpm)));
                windifySrcKitMotorSetRpm(rightMotor_, fminf(MaxSpeedRpm, fmaxf(minSpeedRpm_, speedRpm_ - turnRpm)));
            }
        }
        windifySrcKitDelay(1);
    }
    finishMove(false);
}

void WindifySrcKitRobot::finishMove(bool brake) {
    if (brake) {
        windifySrcKitMotorBrake(leftMotor_);
        windifySrcKitMotorBrake(rightMotor_);
        windifySrcKitDelay(BrakeHoldMs);
    }
    stop();
    moving_ = false;
}

void WindifySrcKitRobot::stop() {
    windifySrcKitMotorStop(leftMotor_);
    windifySrcKitMotorStop(rightMotor_);
}
