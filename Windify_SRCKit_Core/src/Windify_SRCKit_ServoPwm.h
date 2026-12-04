#pragma once

#include <stdint.h>

enum class WindifySrcKitServoPort : uint8_t { S1, S2, S3, S4 };

// 50 Hz pulse output for the SRC Kit servo ports.
class WindifySrcKitServoPwm {
public:
    WindifySrcKitServoPwm() = default;
    ~WindifySrcKitServoPwm();
    WindifySrcKitServoPwm(const WindifySrcKitServoPwm &) = delete;
    WindifySrcKitServoPwm &operator=(const WindifySrcKitServoPwm &) = delete;

    bool begin(WindifySrcKitServoPort port, float pulseUs = 1500);
    bool writeMicroseconds(float pulseUs);

private:
    void release();
    int port_ = -1;
};
