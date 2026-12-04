#include "Windify_SRCKit_Servo360.h"

#include <algorithm>
#include <cmath>

bool WindifySrcKitServo360::begin(WindifySrcKitServoPort port) {
    return pwm_.begin(port);
}

void WindifySrcKitServo360::setPulse(WindifySrcKitServoPulse pulse) {
    writeMicroseconds(pulse == WindifySrcKitServoPulse::Low ? 500 : 2400);
}

void WindifySrcKitServo360::writeMicroseconds(float pulseUs) {
    if (std::isfinite(pulseUs)) pwm_.writeMicroseconds(std::min(2400.0f, pulseUs));
}
