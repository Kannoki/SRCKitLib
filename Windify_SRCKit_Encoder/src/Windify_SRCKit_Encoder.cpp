#include "Windify_SRCKit_Encoder.h"

#include <Arduino.h>
#include <Windify_SRCKit_Expander.h>

namespace {

using namespace WindifySrcKitPins;

// PWM configuration of the H-bridge enable inputs.
constexpr uint32_t PwmFrequency = 20000;
constexpr uint8_t PwmResolution = 8;
constexpr uint32_t PwmMaxDuty = (1UL << PwmResolution) - 1;

// Sampling window of the encoder, in milliseconds.
constexpr unsigned long EncoderSampleInterval = 20;

// Timestamp of the last encoder speed window. Shared by all motors so every
// motor reports a speed over the same window.
unsigned long lastEncoderSampleMs = 0;

struct MotorState {
    bool ready = false;
    WindifySrcKitMotorConfig config;

    // LEDC channel used for the PWM output.
    uint8_t pwmChannel = 0;
    bool pwmAttached = false;

    // True when the direction of the motor is driven through the I2C
    // expander instead of a GPIO.
    bool directionOnExpander = false;
    // Index of the motor on the expander that carries the direction inputs.
    int expanderMotorIndex = -1;

    // Encoder decoding state.
    bool encoderReady = false;
    uint8_t lastAB = 0;
    long count = 0;
    long lastSampleCount = 0;
    float rpm = 0.0f;
};

MotorState motors[WINDIFY_SRCKIT_MOTOR_COUNT];
bool pollRegistered = false;

// Balance controller state.
struct BalanceState {
    bool ready = false;
    WindifySrcKitBalanceConfig config;
    WindifySrcKitPid anglePid;
    WindifySrcKitPid speedPid;
    float filteredGyro = 0.0f;
    bool upright = true;
};

BalanceState balance;

// ---------------------------------------------------------------------------
// LEDC helpers
// ---------------------------------------------------------------------------

// Attach a PWM output. Arduino ESP32 core 3.x exposes ledcAttach, older
// cores need ledcSetup plus ledcAttachPin.
bool attachPwm(uint8_t &channel, int pin) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
    channel = static_cast<uint8_t>(ledcAttach(pin, PwmFrequency, PwmResolution));
    return true;
#else
    // ledcSetup returns the channel it assigned, which is not necessarily the
    // requested one. Channel 0 is a valid channel, so the result cannot be
    // compared against zero to detect a failure.
    const uint8_t assigned = ledcSetup(channel, PwmFrequency, PwmResolution);
    channel = assigned;
    ledcAttachPin(pin, channel);
    return true;
#endif
}

void writePwm(const MotorState &motor, uint32_t duty) {
    if (!motor.pwmAttached) return;
    ledcWrite(motor.pwmChannel, duty);
}

void setStandby(MotorState &motor, bool enable) {
    if (motor.config.standbyPin == Unassigned) return;
    // Most drivers use an active low standby input.
    digitalWrite(motor.config.standbyPin, enable ? LOW : HIGH);
}

// ---------------------------------------------------------------------------
// Encoder helpers
// ---------------------------------------------------------------------------

// Decode the quadrature transition table. Returns -1, 0 or 1 for the number
// of counts the transition represents.
int decodeQuadrature(uint8_t previous, uint8_t current) {
    // Bit 1 is channel A, bit 0 is channel B.
    static const int8_t table[16] = {
        0, -1, 1, 0,
        1, 0, 0, -1,
        -1, 0, 0, 1,
        0, 1, -1, 0,
    };
    return table[(previous << 2) | current];
}

void sampleEncoders() {
    const unsigned long now = millis();
    if (now - lastEncoderSampleMs < EncoderSampleInterval) {
        // Still update the transition state every tick so no pulse is missed
        // between the speed windows.
        for (int index = 0; index < WINDIFY_SRCKIT_MOTOR_COUNT; ++index) {
            MotorState &motor = motors[index];
            if (!motor.encoderReady) continue;
            const uint8_t state = static_cast<uint8_t>((digitalRead(motor.config.encoderAPin) << 1) |
                                                       (digitalRead(motor.config.encoderBPin) << 0));
            const int delta = decodeQuadrature(motor.lastAB, state);
            if (delta != 0) motor.count += delta;
            motor.lastAB = state;
        }
        return;
    }

    const unsigned long elapsed = now - lastEncoderSampleMs;
    lastEncoderSampleMs = now;

    for (int index = 0; index < WINDIFY_SRCKIT_MOTOR_COUNT; ++index) {
        MotorState &motor = motors[index];
        if (!motor.encoderReady) continue;

        const uint8_t state = static_cast<uint8_t>((digitalRead(motor.config.encoderAPin) << 1) |
                                                   (digitalRead(motor.config.encoderBPin) << 0));
        const int delta = decodeQuadrature(motor.lastAB, state);
        if (delta != 0) motor.count += delta;
        motor.lastAB = state;

        const long counted = motor.count - motor.lastSampleCount;
        motor.lastSampleCount = motor.count;

        const float seconds = elapsed / 1000.0f;
        if (seconds <= 0.0f) continue;
        // The encoder sits on the motor shaft, so the counts are scaled down by
        // the gearbox ratio to get the speed of the output shaft. That is the
        // shaft the 130 RPM rating refers to.
        float revolutions = counted / motor.config.pulsesPerRevolution;
        if (!motor.config.encoderOnOutputShaft) {
            revolutions /= motor.config.gearRatio;
        }
        float measured = revolutions * 60.0f / seconds;
        if (motor.config.invertEncoder) measured = -measured;
        motor.rpm = measured;
    }
}

void registerPollOnce() {
    if (pollRegistered) return;
    windifySrcKitAddInputPoll(sampleEncoders);
    pollRegistered = true;
}

}  // namespace

// ---------------------------------------------------------------------------
// Motor control
// ---------------------------------------------------------------------------

bool windifySrcKitMotorBegin(int index, const WindifySrcKitMotorConfig &config) {
    if (index < 0 || index >= WINDIFY_SRCKIT_MOTOR_COUNT) return false;
    if (config.pwmPin == Unassigned) return false;

    MotorState &motor = motors[index];

    // The direction inputs of the SRC Kit sit on the I2C expander, so a motor
    // either names a direction GPIO or an index on the expander.
    const bool directionOnExpander = config.directionPin == Unassigned;
    int expanderMotorIndex = config.expanderMotorIndex;
    if (directionOnExpander) {
        if (expanderMotorIndex < 0) expanderMotorIndex = index;
        // The expander of the SRC Kit carries two drivers.
        if (expanderMotorIndex < 0 || expanderMotorIndex >= 2) return false;
    }

    // Reject configurations that would fight another motor for the same pin.
    for (int other = 0; other < WINDIFY_SRCKIT_MOTOR_COUNT; ++other) {
        if (other == index) continue;
        if (!motors[other].ready) continue;
        const WindifySrcKitMotorConfig &used = motors[other].config;
        if (config.pwmPin == used.pwmPin || config.directionPin == used.directionPin ||
            config.standbyPin == used.standbyPin) {
            return false;
        }
        if (config.encoderAPin == used.encoderAPin || config.encoderBPin == used.encoderBPin) {
            return false;
        }
    }

    motor.config = config;
    motor.pwmChannel = static_cast<uint8_t>(index);
    motor.pwmAttached = attachPwm(motor.pwmChannel, config.pwmPin);
    motor.directionOnExpander = directionOnExpander;
    motor.expanderMotorIndex = expanderMotorIndex;

    if (directionOnExpander) {
        // The expander has to answer before the motor can run, and it comes up
        // in its safe state, so the drivers stay off until the first command.
        if (!windifySrcKitExpanderBegin()) return false;
        windifySrcKitExpanderSetMotorDirection(expanderMotorIndex, true);
    } else {
        pinMode(config.directionPin, OUTPUT);
        digitalWrite(config.directionPin, LOW);
    }
    if (config.standbyPin != Unassigned) {
        pinMode(config.standbyPin, OUTPUT);
        setStandby(motor, false);
    }

    if (config.encoderAPin != Unassigned && config.encoderBPin != Unassigned) {
        pinMode(config.encoderAPin, INPUT_PULLUP);
        pinMode(config.encoderBPin, INPUT_PULLUP);
        const uint8_t state = static_cast<uint8_t>((digitalRead(config.encoderAPin) << 1) |
                                                   (digitalRead(config.encoderBPin) << 0));
        motor.lastAB = state;
        motor.lastSampleCount = 0;
        motor.count = 0;
        motor.encoderReady = true;
        registerPollOnce();
    }

    motor.ready = true;
    setStandby(motor, true);
    return true;
}

void windifySrcKitMotorSetSpeed(int index, float percent) {
    if (index < 0 || index >= WINDIFY_SRCKIT_MOTOR_COUNT) return;
    MotorState &motor = motors[index];
    if (!motor.ready) return;

    if (percent > 100.0f) percent = 100.0f;
    if (percent < -100.0f) percent = -100.0f;

    const bool forward = percent >= 0.0f;
    if (motor.directionOnExpander) {
        // A bus failure leaves the last known direction in place, so the
        // motor coasts rather than changing direction halfway.
        if (!windifySrcKitExpanderSetMotorDirection(motor.expanderMotorIndex, forward)) return;
    } else {
        digitalWrite(motor.config.directionPin, forward ? HIGH : LOW);
    }

    const uint32_t magnitude = static_cast<uint32_t>((percent < 0.0f ? -percent : percent) *
                                                     PwmMaxDuty / 100.0f);
    writePwm(motor, magnitude);
}

void windifySrcKitMotorSetRpm(int index, float rpm) {
    if (index < 0 || index >= WINDIFY_SRCKIT_MOTOR_COUNT) return;
    const MotorState &motor = motors[index];
    if (!motor.ready) return;
    if (motor.config.maxRpm <= 0.0f) return;
    windifySrcKitMotorSetSpeed(index, rpm / motor.config.maxRpm * 100.0f);
}

void windifySrcKitMotorStop(int index) {
    if (index < 0 || index >= WINDIFY_SRCKIT_MOTOR_COUNT) return;
    MotorState &motor = motors[index];
    if (!motor.ready) return;
    writePwm(motor, 0);
}

void windifySrcKitMotorBrake(int index) {
    if (index < 0 || index >= WINDIFY_SRCKIT_MOTOR_COUNT) return;
    MotorState &motor = motors[index];
    if (!motor.ready) return;
    // Short brake: both direction inputs asserted.
    if (motor.directionOnExpander) {
        windifySrcKitExpanderSetMotorBrake(motor.expanderMotorIndex);
    } else {
        digitalWrite(motor.config.directionPin, HIGH);
    }
    writePwm(motor, PwmMaxDuty);
}

long windifySrcKitMotorCount(int index) {
    if (index < 0 || index >= WINDIFY_SRCKIT_MOTOR_COUNT) return 0;
    return motors[index].count;
}

float windifySrcKitMotorRpm(int index) {
    if (index < 0 || index >= WINDIFY_SRCKIT_MOTOR_COUNT) return 0.0f;
    return motors[index].rpm;
}

void windifySrcKitMotorResetCount(int index) {
    if (index < 0 || index >= WINDIFY_SRCKIT_MOTOR_COUNT) return;
    MotorState &motor = motors[index];
    motor.count = 0;
    motor.lastSampleCount = 0;
    motor.rpm = 0.0f;
}

bool windifySrcKitMotorReady(int index) {
    if (index < 0 || index >= WINDIFY_SRCKIT_MOTOR_COUNT) return false;
    return motors[index].ready;
}

// ---------------------------------------------------------------------------
// Balance controller
// ---------------------------------------------------------------------------

void windifySrcKitBalanceInit(const WindifySrcKitBalanceConfig &config) {
    balance.config = config;
    windifySrcKitPidInit(balance.anglePid, config.angleKp, config.angleKi, config.angleKd,
                          config.minRpm, config.maxRpm);
    windifySrcKitPidInit(balance.speedPid, config.speedKp, config.speedKi, 0.0f,
                          config.minRpm, config.maxRpm);
    balance.filteredGyro = 0.0f;
    balance.upright = true;
    balance.ready = true;
}

void windifySrcKitBalanceUpdate(float tiltDeg, float gyroRateDps, float dtSeconds,
                                float &leftRpm, float &rightRpm) {
    leftRpm = 0.0f;
    rightRpm = 0.0f;
    if (!balance.ready) return;

    if (dtSeconds < balance.anglePid.minDtSeconds) dtSeconds = balance.anglePid.minDtSeconds;

    // Low pass filter on the gyro rate. The smoothing factor follows the same
    // convention as the PID derivative filter: 0 disables the filter and
    // passes the rate through unchanged, 1 keeps only the oldest sample.
    const float smoothing = balance.config.gyroSmoothing > 1.0f ?
        1.0f : balance.config.gyroSmoothing;
    const float alpha = 1.0f - smoothing;
    if (alpha >= 1.0f) {
        balance.filteredGyro = gyroRateDps;
    } else if (alpha > 0.0f) {
        balance.filteredGyro += alpha * (gyroRateDps - balance.filteredGyro);
    }

    // Fall detection: stop driving the wheels once the chassis is past the
    // limit, otherwise the motors keep driving while the robot is on the floor.
    const float tiltError = balance.config.targetTiltDeg - tiltDeg;
    if (balance.config.fallAngleDeg > 0.0f &&
        (tiltError > balance.config.fallAngleDeg || tiltError < -balance.config.fallAngleDeg)) {
        balance.upright = false;
        windifySrcKitPidReset(balance.anglePid);
        windifySrcKitPidReset(balance.speedPid);
        return;
    }
    balance.upright = true;

    // Inner loop: keep the chassis upright. The derivative term comes from
    // the gyro rate, which reacts much faster than the tilt angle.
    //
    // The gyro rate is the negative of the tilt error rate, so it is negated
    // here: a chassis that is tipping over produces a gyro rate that damps
    // the correction instead of reinforcing it.
    const float tiltCorrection =
        windifySrcKitPidUpdateWithDerivative(balance.anglePid, balance.config.targetTiltDeg,
                                              tiltDeg, -balance.filteredGyro, dtSeconds);

    // Outer loop: hold the requested travel speed by correcting the tilt.
    const float leftMeasured = windifySrcKitMotorRpm(0);
    const float rightMeasured = windifySrcKitMotorRpm(1);
    const float averageSpeed = (leftMeasured + rightMeasured) * 0.5f;
    const float speedCorrection =
        windifySrcKitPidUpdate(balance.speedPid, 0.0f, averageSpeed, dtSeconds);

    // Both wheels get the tilt correction plus the shared speed correction.
    leftRpm = tiltCorrection - speedCorrection;
    rightRpm = tiltCorrection + speedCorrection;

    if (balance.config.maxRpm > balance.config.minRpm) {
        if (leftRpm > balance.config.maxRpm) leftRpm = balance.config.maxRpm;
        if (leftRpm < balance.config.minRpm) leftRpm = balance.config.minRpm;
        if (rightRpm > balance.config.maxRpm) rightRpm = balance.config.maxRpm;
        if (rightRpm < balance.config.minRpm) rightRpm = balance.config.minRpm;
    }
}

bool windifySrcKitBalanceUpright() {
    return balance.ready && balance.upright;
}

void windifySrcKitBalanceStop() {
    balance.ready = false;
    balance.upright = false;
    for (int index = 0; index < WINDIFY_SRCKIT_BALANCE_MOTOR_COUNT; ++index) {
        windifySrcKitMotorStop(index);
    }
}
