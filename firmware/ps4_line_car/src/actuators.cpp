#include "actuators.h"

#include <Arduino.h>
#include <Windify_SRCKit_ServoPwm.h>

#include "config.h"

namespace actuators {
namespace {

// WindifySrcKitServoPwm is used directly instead of WindifySrcKitServo180:
// Servo180::begin always starts at 1500 us, which would half-pull the gun
// trigger at boot. ServoPwm::begin takes the boot pulse.
struct Servo {
    WindifySrcKitServoPwm pwm;
    const cfg::ServoSettings *settings = nullptr;
    WindifySrcKitServoPort port = WindifySrcKitServoPort::S1;
    float currentUs = 1500.0f;
    float targetUs = 1500.0f;
    // Continuous motion in us/s (stick or D-pad held); 0 when idle.
    float rateUsPerS = 0.0f;
    bool ready = false;
};

Servo servos[Count];
// Channel 6 uses a separate LEDC timer from the four drive motor channels.
constexpr uint8_t AUX_PWM_CHANNEL = 6;
constexpr uint8_t AUX_PWM_BITS = 16;
constexpr uint32_t SERVO_PERIOD_US = 20000;

bool writePulse(ServoId id, float pulseUs) {
    if (id != Auxiliary) return servos[id].pwm.writeMicroseconds(pulseUs);
    const uint32_t duty = lroundf(pulseUs * (1UL << AUX_PWM_BITS) / SERVO_PERIOD_US);
    return ledcWrite(cfg::AUX_SERVO_PIN, duty);
}

float clampTo(const cfg::ServoSettings &s, float us) {
    if (us < s.minUs) return s.minUs;
    if (us > s.maxUs) return s.maxUs;
    return us;
}

void setTarget(ServoId id, float us) {
    Servo &servo = servos[id];
    servo.rateUsPerS = 0.0f;
    servo.targetUs = clampTo(*servo.settings, us);
}

void configure(ServoId id, WindifySrcKitServoPort port, const cfg::ServoSettings &settings) {
    Servo &servo = servos[id];
    servo.settings = &settings;
    servo.port = port;
    servo.currentUs = servo.targetUs = clampTo(settings, settings.homeUs);
}

}  // namespace

bool begin() {
    // Gun and claw lift are on swapped ports: firing the gun moved the claw
    // lift servo, so the gun pulse goes to S2 (GPIO26) and the lift to S1
    // (GPIO27). S1 stays the quiet-at-boot pin either way.
    configure(Gun, WindifySrcKitServoPort::S2, cfg::GUN);
    configure(ClawLift, WindifySrcKitServoPort::S1, cfg::CLAW_LIFT);
    configure(Claw, WindifySrcKitServoPort::S3, cfg::CLAW);
    configure(Holder, WindifySrcKitServoPort::S4, cfg::HOLDER);
    configure(Auxiliary, WindifySrcKitServoPort::S4, cfg::AUX_SERVO);

    bool ok = true;
    for (int id = 0; id < Count; ++id) {
        Servo &servo = servos[id];
        if (id == Holder && !cfg::HOLDER_ENABLED) continue;  // Pin stays untouched.
        if (id == Auxiliary) {
            servo.ready = ledcAttachChannel(cfg::AUX_SERVO_PIN, 50, AUX_PWM_BITS, AUX_PWM_CHANNEL) &&
                          writePulse(Auxiliary, servo.currentUs);
        } else {
            servo.ready = servo.pwm.begin(servo.port, servo.currentUs);
        }
        ok = ok && servo.ready;
    }
    return ok;
}

void update(uint32_t, float dtSeconds) {
    for (int id = 0; id < Count; ++id) {
        Servo &servo = servos[id];
        if (!servo.ready) continue;
        const cfg::ServoSettings &s = *servo.settings;
        if (servo.rateUsPerS != 0.0f) {
            servo.targetUs = clampTo(s, servo.currentUs + servo.rateUsPerS * dtSeconds);
        }
        float next = servo.targetUs;
        if (s.rateUsPerS > 0.0f) {
            const float step = s.rateUsPerS * dtSeconds;
            const float delta = servo.targetUs - servo.currentUs;
            if (delta > step) next = servo.currentUs + step;
            else if (delta < -step) next = servo.currentUs - step;
        }
        if (next != servo.currentUs) {
            servo.currentUs = next;
            writePulse(static_cast<ServoId>(id), next);
        }
    }
}

bool fire() {
    if (!servos[Gun].ready) return false;
    const float next = servos[Gun].targetUs == cfg::GUN_FIRE_US ? cfg::GUN_REST_US
                                                             : cfg::GUN_FIRE_US;
    setTarget(Gun, next);
    return true;
}

void safeGun() {
    setTarget(Gun, cfg::GUN_REST_US);
}

void setClawLiftRate(float rate) {
    if (cfg::CLAW_LIFT_INVERT) rate = -rate;
    Servo &servo = servos[ClawLift];
    if (rate == 0.0f) {
        // Stop where the lift is now instead of finishing the slew.
        if (servo.rateUsPerS != 0.0f) {
            servo.rateUsPerS = 0.0f;
            servo.targetUs = servo.currentUs;
        }
        return;
    }
    servo.rateUsPerS = rate * cfg::CLAW_LIFT.rateUsPerS;
}

void setAuxiliaryRate(float rate) {
    Servo &servo = servos[Auxiliary];
    if (rate == 0.0f && servo.rateUsPerS != 0.0f) servo.targetUs = servo.currentUs;
    servo.rateUsPerS = constrain(rate, -1.0f, 1.0f) * cfg::AUX_SERVO.rateUsPerS;
}

void nudgeClaw(float rate) {
    Servo &servo = servos[Claw];
    // Opening moves the pulse towards CLAW_OPEN_US.
    const float openSign = cfg::CLAW_OPEN_US < cfg::CLAW_CLOSED_US ? -1.0f : 1.0f;
    if (rate == 0.0f) {
        if (servo.rateUsPerS != 0.0f) {
            servo.rateUsPerS = 0.0f;
            servo.targetUs = servo.currentUs;
        }
        return;
    }
    servo.rateUsPerS = rate * openSign * cfg::CLAW_NUDGE_US_PER_S;
}

void toggleClaw() {
    const Servo &servo = servos[Claw];
    // Whichever end the claw is closer to, go to the other one.
    const float toOpen = fabsf(servo.targetUs - cfg::CLAW_OPEN_US);
    const float toClosed = fabsf(servo.targetUs - cfg::CLAW_CLOSED_US);
    setTarget(Claw, toOpen <= toClosed ? cfg::CLAW_CLOSED_US : cfg::CLAW_OPEN_US);
}

void holderUp() { setTarget(Holder, cfg::HOLDER_DUMP_US); }
void holderDown() { setTarget(Holder, cfg::HOLDER_LOAD_US); }

void home() {
    safeGun();
    setTarget(ClawLift, cfg::CLAW_LIFT.homeUs);
    setTarget(Claw, cfg::CLAW.homeUs);
    setTarget(Holder, cfg::HOLDER.homeUs);
    setTarget(Auxiliary, cfg::AUX_SERVO.homeUs);
}

bool setPulse(ServoId id, float pulseUs) {
    if (id >= Count || !servos[id].ready) return false;
    setTarget(id, pulseUs);
    return true;
}

float pulse(ServoId id) {
    return id < Count ? servos[id].currentUs : 0.0f;
}

}  // namespace actuators
