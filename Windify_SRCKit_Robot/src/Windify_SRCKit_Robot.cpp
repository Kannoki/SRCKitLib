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
}  // namespace

bool WindifySrcKitRobot::begin(int leftPort, int rightPort) {
    if (moving_) return false;
    if (ready_) stop();
    ready_ = false;
    if (leftPort < 1 || leftPort > 2 || rightPort < 1 || rightPort > 2 || leftPort == rightPort) return false;

    leftMotor_ = leftPort - 1;
    rightMotor_ = rightPort - 1;
    ready_ = windifySrcKitMotorBeginOnBoard(leftMotor_) && windifySrcKitMotorBeginOnBoard(rightMotor_);
    if (!ready_) {
        stop();
        Serial.println("Robot: motor initialization failed");
        return false;
    }
    const float leftCpr = windifySrcKitMotorCountsPerWheelRevolution(leftMotor_);
    const float rightCpr = windifySrcKitMotorCountsPerWheelRevolution(rightMotor_);
    if (!isfinite(leftCpr) || !isfinite(rightCpr) || leftCpr <= 0.0f || rightCpr <= 0.0f) {
        stop();
        ready_ = false;
        Serial.println("Robot: both encoders must be configured");
        return false;
    }
    pose_ = {};
    headingRadians_ = 0.0f;
    lastLeftCount_ = static_cast<uint32_t>(windifySrcKitMotorCount(leftMotor_));
    lastRightCount_ = static_cast<uint32_t>(windifySrcKitMotorCount(rightMotor_));
    return ready_;
}

void WindifySrcKitRobot::setDimensions(float wheelDiameterMm, float trackWidthMm) {
    if (!isfinite(wheelDiameterMm) || wheelDiameterMm <= 0.0f ||
        !isfinite(trackWidthMm) || trackWidthMm <= 0.0f) return;
    update();
    wheelDiameterMm_ = wheelDiameterMm;
    trackWidthMm_ = trackWidthMm;
}

void WindifySrcKitRobot::setSpeed(float speedRpm, float minSpeedRpm) {
    if (!isfinite(speedRpm) || !isfinite(minSpeedRpm)) return;
    speedRpm_ = fminf(MaxSpeedRpm, fmaxf(0.0f, speedRpm));
    minSpeedRpm_ = fminf(speedRpm_, fmaxf(0.0f, minSpeedRpm));
}

void WindifySrcKitRobot::setSpeedRatio(float leftPercent, float rightPercent) {
    if (!isfinite(leftPercent) || !isfinite(rightPercent)) return;
    leftRatio_ = fminf(100.0f, fmaxf(-100.0f, leftPercent)) / 100.0f;
    rightRatio_ = fminf(100.0f, fmaxf(-100.0f, rightPercent)) / 100.0f;
}

void WindifySrcKitRobot::update() {
    if (!ready_) return;
    const uint32_t left = static_cast<uint32_t>(windifySrcKitMotorCount(leftMotor_));
    const uint32_t right = static_cast<uint32_t>(windifySrcKitMotorCount(rightMotor_));
    const int32_t leftCounts = static_cast<int32_t>(left - lastLeftCount_);
    const int32_t rightCounts = static_cast<int32_t>(right - lastRightCount_);
    if (leftCounts == 0 && rightCounts == 0) return;
    const float leftCpr = windifySrcKitMotorCountsPerWheelRevolution(leftMotor_);
    const float rightCpr = windifySrcKitMotorCountsPerWheelRevolution(rightMotor_);
    if (!isfinite(leftCpr) || !isfinite(rightCpr) || leftCpr <= 0.0f || rightCpr <= 0.0f) return;
    lastLeftCount_ = left;
    lastRightCount_ = right;
    const float circumferenceCm = Pi * wheelDiameterMm_ / 10.0f;
    const float leftCm = leftCounts * circumferenceCm / leftCpr;
    const float rightCm = rightCounts * circumferenceCm / rightCpr;
    const float angle = (rightCm - leftCm) / (trackWidthMm_ / 10.0f);
    const float distance = (leftCm + rightCm) * 0.5f;
    const float chord = fabsf(angle) < 0.00001f ? distance : distance * 2.0f * sinf(angle * 0.5f) / angle;
    pose_.xCm += chord * cosf(headingRadians_ + angle * 0.5f);
    pose_.yCm += chord * sinf(headingRadians_ + angle * 0.5f);
    headingRadians_ = fmodf(headingRadians_ + angle, 2.0f * Pi);
    if (headingRadians_ < 0.0f) headingRadians_ += 2.0f * Pi;
    pose_.headingDegrees = headingRadians_ * 180.0f / Pi;
}

WindifySrcKitRobotPose WindifySrcKitRobot::pose() {
    update();
    return pose_;
}

void WindifySrcKitRobot::moveCentimeters(float distanceCm, bool brake) {
    if (!ready_ || moving_ || speedRpm_ <= 0.0f || !isfinite(distanceCm) || distanceCm <= 0.0f) return;

    const float meanRatio = fabsf((leftRatio_ + rightRatio_) * 0.5f);
    if (meanRatio < 0.00001f) {
        stop();
        Serial.println("Robot: a distance move needs nonzero average wheel speed; use an angle turn to spin");
        return;
    }
    moving_ = true;
    moveWheels(distanceCm * leftRatio_ / meanRatio, distanceCm * rightRatio_ / meanRatio);
    finishMove(brake);
}

bool WindifySrcKitRobot::moveWheels(float leftCm, float rightCm) {
    struct WheelTravel {
        int motor;
        float distanceCm;
        float countsPerCm = 0.0f;
        float targetCount = 0.0f;
        float speedScale = 1.0f;
        float remainingCount = 0.0f;
        uint32_t startCount = 0;
        float furthestCount = 0.0f;
        unsigned long lastProgress = 0;
        bool reached = false;
    };
    const float circumferenceCm = Pi * (wheelDiameterMm_ / 10.0f);
    const unsigned long start = millis();
    WheelTravel wheels[] = {{leftMotor_, leftCm}, {rightMotor_, rightCm}};
    const float longestCm = fmaxf(fabsf(leftCm), fabsf(rightCm));
    if (longestCm <= 0.0f) return true;
    for (auto &wheel : wheels) {
        wheel.countsPerCm = windifySrcKitMotorCountsPerWheelRevolution(wheel.motor) / circumferenceCm;
        wheel.targetCount = fabsf(wheel.distanceCm) * wheel.countsPerCm;
        // Read the signed change from the starting count across rollover.
        if (!isfinite(wheel.countsPerCm) || wheel.countsPerCm <= 0.0f ||
            !isfinite(wheel.targetCount) || wheel.targetCount >= 2147483648.0f) {
            return false;
        }
        wheel.speedScale = fabsf(wheel.distanceCm) / longestCm;
        wheel.reached = wheel.targetCount == 0.0f;
        if (wheel.reached) windifySrcKitMotorStop(wheel.motor);
        wheel.startCount = windifySrcKitMotorCount(wheel.motor);
        wheel.lastProgress = start;
    }

    unsigned long lastControl = start - ControlPeriodMs;
    while (speedRpm_ > 0.0f) {
        update();
        const unsigned long now = millis();
        const bool updateSpeed = now - lastControl >= ControlPeriodMs;
        if (updateSpeed) lastControl = now;
        float remainingCm = 0.0f;
        for (auto &wheel : wheels) {
            if (wheel.reached) continue;
            const uint32_t count = windifySrcKitMotorCount(wheel.motor);
            const float travelCount = static_cast<int32_t>(count - wheel.startCount) *
                (wheel.distanceCm < 0.0f ? -1.0f : 1.0f);
            wheel.remainingCount = wheel.targetCount - travelCount;
            if (wheel.remainingCount <= 0.0f) {
                windifySrcKitMotorStop(wheel.motor);
                wheel.reached = true;
                continue;
            }
            remainingCm = fmaxf(remainingCm, wheel.remainingCount / (wheel.countsPerCm * wheel.speedScale));
            if (travelCount > wheel.furthestCount) {
                wheel.furthestCount = travelCount;
                wheel.lastProgress = now;
            }
            if (now - wheel.lastProgress >= EncoderStallTimeoutMs) return false;
        }
        if (updateSpeed) {
            const float pace = fminf(1.0f, remainingCm / SlowdownDistanceCm);
            for (auto &wheel : wheels) {
                if (wheel.reached) continue;
                // A zero minimum disables the ramp so the target RPM never
                // tapers down to a duty too small to move the last counts.
                const float rpm = minSpeedRpm_ > 0.0f ? minSpeedRpm_ + (speedRpm_ - minSpeedRpm_) * pace : speedRpm_;
                windifySrcKitMotorSetRpm(wheel.motor, copysignf(rpm * wheel.speedScale, wheel.distanceCm));
            }
        }
        if (wheels[0].reached && wheels[1].reached) return true;
        windifySrcKitDelay(1);
    }
    return false;
}

void WindifySrcKitRobot::moveForSeconds(float seconds, bool brake) {
    runForSeconds(seconds, leftRatio_, rightRatio_, brake);
}

void WindifySrcKitRobot::turnForSeconds(float seconds, bool left, bool brake) {
    runForSeconds(seconds, left ? -1.0f : 1.0f, left ? 1.0f : -1.0f, brake);
}

void WindifySrcKitRobot::runForSeconds(float seconds, float leftRatio, float rightRatio, bool brake) {
    const double durationMs = static_cast<double>(seconds) * 1000.0;
    if (!ready_ || moving_ || speedRpm_ <= 0.0f ||
        !isfinite(durationMs) || durationMs <= 0.0 || durationMs > UINT32_MAX) return;

    moving_ = true;
    const unsigned long start = millis();
    unsigned long lastControl = start - ControlPeriodMs;
    while (speedRpm_ > 0.0f) {
        update();
        const unsigned long now = millis();
        if (now - start >= durationMs) break;
        if (now - lastControl >= ControlPeriodMs) {
            lastControl = now;
            windifySrcKitMotorSetRpm(leftMotor_, speedRpm_ * leftRatio);
            windifySrcKitMotorSetRpm(rightMotor_, speedRpm_ * rightRatio);
        }
        windifySrcKitDelay(1);
    }
    finishMove(brake);
}

bool WindifySrcKitRobot::turnDegrees(float degrees, bool brake) {
    if (!ready_ || moving_ || speedRpm_ <= 0.0f || !isfinite(degrees)) return false;
    update();
    if (fabsf(degrees) < 0.00001f) return true;
    moving_ = true;
    const float arcCm = degrees * Pi / 180.0f * trackWidthMm_ / 20.0f;
    const bool reached = moveWheels(-arcCm, arcCm);
    finishMove(brake);
    return reached;
}

bool WindifySrcKitRobot::turnToDegrees(float targetDegrees, bool brake) {
    if (!ready_ || moving_ || !isfinite(targetDegrees)) return false;
    update();
    const float target = fmodf(fmodf(targetDegrees, 360.0f) + 360.0f, 360.0f);
    const float delta = fmodf(target - pose_.headingDegrees + 540.0f, 360.0f) - 180.0f;
    if (fabsf(delta) <= 0.5f) return true;
    return turnDegrees(delta, brake);
}

void WindifySrcKitRobot::followLineUntilEnd(bool turnBack) {
    if (!ready_ || moving_ || !windifySrcKitLineSensorReady()) return;
    moving_ = true;
    unsigned long lastLine = millis();
    unsigned long lastControl = lastLine - ControlPeriodMs;
    bool markerArmed = true;
    while (speedRpm_ > 0.0f && windifySrcKitLineSensorReady()) {
        update();
        const unsigned long now = millis();
        const uint32_t mask = windifySrcKitLineSensorMask();
        if (!windifySrcKitLineSensorReady()) break;
        if (mask == AllLineEyes && markerArmed) {
            if (!turnBack) {
                finishMove(true);
                return;
            }
            brakeMotors();

            // A half turn traces pi times half the track width on each wheel.
            const float arcCm = Pi * (trackWidthMm_ / 20.0f);
            const bool turned = moveWheels(arcCm, -arcCm);
            brakeMotors();
            if (!turned) break;

            // Wait until we see the line again before accepting a new marker.
            markerArmed = false;
            lastLine = millis();
            lastControl = lastLine - ControlPeriodMs;
            continue;
        }
        if (mask == 0) {
            stop();
            if (now - lastLine >= LineLostTimeoutMs) break;
        } else {
            if (mask != AllLineEyes) markerArmed = true;
            lastLine = now;
            if (now - lastControl >= ControlPeriodMs) {
                lastControl = now;
                // Convert the requested turn rate to a wheel RPM difference
                // using the track width and wheel radius.
                const float turnRpm = windifySrcKitLineSensorErrorNormalized() *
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
    if (brake) brakeMotors();
    else stop();
    update();
    moving_ = false;
}

void WindifySrcKitRobot::brakeMotors() {
    windifySrcKitMotorBrake(leftMotor_);
    windifySrcKitMotorBrake(rightMotor_);
    windifySrcKitDelay(BrakeHoldMs);
    stop();
}

void WindifySrcKitRobot::stop() {
    windifySrcKitMotorStop(leftMotor_);
    windifySrcKitMotorStop(rightMotor_);
}
