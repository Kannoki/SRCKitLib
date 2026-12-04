#pragma once

#include <Windify_SRCKit_ServoPwm.h>

class WindifySrcKitServo180 {
public:
    bool begin(WindifySrcKitServoPort port);
    void setLimits(float minAngle, float maxAngle);
    void writeMicroseconds(float pulseUs);
    // Ramp the commanded angle at the given speed in degrees per second.
    void moveTo(float angle, float degreesPerSecond);
    void moveBy(float angleDelta);

private:
    bool writePulse(float pulseUs);
    WindifySrcKitServoPwm pwm_;
    float minAngle_ = 0;
    float maxAngle_ = 180;
    float pulseUs_ = 1500;
    uint32_t motion_ = 0;
};
