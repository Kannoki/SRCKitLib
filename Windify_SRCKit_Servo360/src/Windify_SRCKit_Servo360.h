#pragma once

#include <Windify_SRCKit_ServoPwm.h>

enum class WindifySrcKitServoPulse { Low, High };

class WindifySrcKitServo360 {
public:
    bool begin(WindifySrcKitServoPort port);
    void setPulse(WindifySrcKitServoPulse pulse);
    void writeMicroseconds(float pulseUs);

private:
    WindifySrcKitServoPwm pwm_;
};
