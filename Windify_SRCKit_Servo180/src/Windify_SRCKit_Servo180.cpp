#include "Windify_SRCKit_Servo180.h"

#include <Windify_SRCKit_Core.h>
#include <algorithm>
#include <cmath>

namespace {
float angleToPulse(float angle) { return 500.0f + angle * (2000.0f / 180.0f); }
float pulseToAngle(float pulse) { return (pulse - 500.0f) * (180.0f / 2000.0f); }
}

bool WindifySrcKitServo180::begin(WindifySrcKitServoPort port) {
    ++motion_;
    const float pulse = std::min(angleToPulse(maxAngle_), std::max(angleToPulse(minAngle_), pulseUs_));
    if (!pwm_.begin(port, pulse)) return false;
    return writePulse(pulse);
}

void WindifySrcKitServo180::setLimits(float minAngle, float maxAngle) {
    if (!std::isfinite(minAngle) || !std::isfinite(maxAngle)) return;
    ++motion_;
    minAngle_ = std::min(180.0f, std::max(0.0f, std::min(minAngle, maxAngle)));
    maxAngle_ = std::min(180.0f, std::max(0.0f, std::max(minAngle, maxAngle)));
    writePulse(pulseUs_);
}

void WindifySrcKitServo180::writeMicroseconds(float pulseUs) {
    if (!std::isfinite(pulseUs)) return;
    ++motion_;
    writePulse(pulseUs);
}

void WindifySrcKitServo180::moveTo(float angle, float degreesPerSecond) {
    if (!std::isfinite(angle) || !std::isfinite(degreesPerSecond) || degreesPerSecond <= 0) return;
    const uint32_t motion = ++motion_;
    const float start = pulseToAngle(pulseUs_);
    const float target = std::min(maxAngle_, std::max(minAngle_, angle));
    const float distance = std::abs(target - start);
    const unsigned long startedAt = millis();
    while (motion == motion_) {
        const float elapsed = (millis() - startedAt) * 0.001f;
        const float traveled = elapsed * degreesPerSecond;
        if (traveled >= distance) {
            writePulse(angleToPulse(target));
            return;
        }
        if (!writePulse(angleToPulse(start + std::copysign(traveled, target - start)))) return;
        windifySrcKitDelay(20);
    }
}

void WindifySrcKitServo180::moveBy(float angleDelta) {
    if (!std::isfinite(angleDelta)) return;
    ++motion_;
    const float angle = std::min(maxAngle_, std::max(minAngle_, pulseToAngle(pulseUs_) + angleDelta));
    writePulse(angleToPulse(angle));
}

bool WindifySrcKitServo180::writePulse(float pulseUs) {
    const float bounded = std::min(angleToPulse(maxAngle_), std::max(angleToPulse(minAngle_), pulseUs));
    if (!pwm_.writeMicroseconds(bounded)) return false;
    pulseUs_ = bounded;
    return true;
}
