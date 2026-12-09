#include "Windify_SRCKit_Servo360.h"

#include <Windify_SRCKit_Core.h>
#include <algorithm>
#include <cmath>

namespace {
constexpr float NeutralPulseUs = 1500.0f;

struct TimedBrake {
    WindifySrcKitServo360 &servo;
    const uint32_t &currentCommand;
    uint32_t command;
    uint32_t startedAt;
    uint32_t duration;
    TimedBrake *previous;

    bool active() const { return command == currentCommand; }
    bool expired(uint32_t now) const { return now - startedAt >= duration; }
};

TimedBrake *pendingBrakes = nullptr;
bool brakePollRegistered = false;

void pollBrakes() {
    const auto now = static_cast<uint32_t>(millis());
    for (auto *brake = pendingBrakes; brake; brake = brake->previous) {
        if (brake->active() && brake->expired(now)) {
            brake->servo.writeMicroseconds(NeutralPulseUs);
        }
    }
}
}  // namespace

bool WindifySrcKitServo360::begin(WindifySrcKitServoPort port) {
    return pwm_.begin(port);
}

void WindifySrcKitServo360::setPulse(WindifySrcKitServoPulse pulse) {
    writeMicroseconds(pulse == WindifySrcKitServoPulse::Low ? 500 : 2400);
}

void WindifySrcKitServo360::writeMicroseconds(float pulseUs) {
    if (std::isfinite(pulseUs) && pwm_.writeMicroseconds(std::min(2400.0f, pulseUs))) {
        ++command_;
    }
}

void WindifySrcKitServo360::writeMicrosecondsFor(float pulseUs, double seconds) {
    if (!std::isfinite(pulseUs) || !std::isfinite(seconds) || seconds < 0.001) {
        writeMicroseconds(NeutralPulseUs);
        return;
    }
    if (!pwm_.writeMicroseconds(std::min(2400.0f, pulseUs))) return;

    if (!brakePollRegistered) {
        windifySrcKitAddInputPoll(pollBrakes);
        brakePollRegistered = true;
    }
    const auto duration = static_cast<uint32_t>(std::min(seconds * 1000.0, static_cast<double>(UINT32_MAX)));
    const auto command = ++command_;
    TimedBrake brake{*this, command_, command, static_cast<uint32_t>(millis()), duration, pendingBrakes};
    // The scheduler can run other scripts inside this wait. Poll this timer
    // during their waits too, so a second servo cannot delay this stop.
    pendingBrakes = &brake;
    while (brake.active() && !brake.expired(millis())) {
        windifySrcKitDelay(1);
    }
    if (brake.active()) writeMicroseconds(NeutralPulseUs);
    pendingBrakes = brake.previous;
}
