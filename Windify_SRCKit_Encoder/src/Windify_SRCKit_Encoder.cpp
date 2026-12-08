#include "Windify_SRCKit_Encoder.h"

#include <Arduino.h>
#include <Windify_SRCKit_Expander.h>

namespace {

using namespace WindifySrcKitPins;

// PWM configuration of the H-bridge inputs. 20 kHz is above the audible
// range and well inside the 200 kHz limit of the DRV8871.
constexpr uint32_t PwmFrequency = 20000;
constexpr uint8_t PwmResolution = 8;
constexpr uint32_t PwmMaxDuty = (1UL << PwmResolution) - 1;

// Sampling window of the encoder, in milliseconds.
constexpr unsigned long EncoderSampleInterval = 20;

// A single channel encoder that has not pulsed for this long reads 0 RPM.
constexpr uint32_t SingleChannelStallMicros = 500000;

// Timestamp of the last encoder speed window. Shared by all motors so every
// motor reports a speed over the same window.
unsigned long lastEncoderSampleMs = 0;

// Guards the pulse timing shared between the encoder ISR and the sampler.
portMUX_TYPE encoderMux = portMUX_INITIALIZER_UNLOCKED;

struct MotorState {
    bool ready = false;
    WindifySrcKitMotorConfig config;

    // True when the motor runs on a two-input bridge (IN1/IN2 PWM).
    bool twoInput = false;

    // LEDC channels used on Arduino ESP32 core 2.x. Core 3.x allocates the
    // channels by itself and addresses them by pin.
    uint8_t pwmChannel = 0;
    uint8_t in2Channel = 0;
    bool pwmAttached = false;

    // True when the direction of the motor is driven through the I2C
    // expander instead of a GPIO.
    bool directionOnExpander = false;
    // Index of the motor on the expander that carries the direction inputs.
    int expanderMotorIndex = -1;

    // Last requested duty, -100..100 percent.
    float lastPercent = 0.0f;
    // Sign of the last drive direction. The single channel encoder ISR uses
    // it to sign the pulses, so it keeps its value while the motor coasts.
    volatile int8_t direction = 1;

    // Encoder decoding state.
    bool encoderReady = false;
    bool singleChannel = false;
    uint8_t lastAB = 0;
    volatile uint32_t rawCount = 0;
    uint32_t countOffset = 0;
    uint32_t lastSampleCount = 0;
    float rpm = 0.0f;

    // Single channel pulse timing, written by the ISR.
    volatile bool edgeSeen = false;
    volatile uint32_t lastEdgeMicros = 0;
    volatile uint32_t periodMicros = 0;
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
bool attachPwm(uint8_t channel, int pin) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
    static_cast<void>(channel);
    return ledcAttach(pin, PwmFrequency, PwmResolution);
#else
    if (ledcSetup(channel, PwmFrequency, PwmResolution) == 0) return false;
    ledcAttachPin(pin, channel);
    return true;
#endif
}

void writePwmOutput(int pin, uint8_t channel, uint32_t duty) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
    static_cast<void>(channel);
    ledcWrite(pin, duty);
#else
    static_cast<void>(pin);
    ledcWrite(channel, duty);
#endif
}

void writePwm(const MotorState &motor, uint32_t duty) {
    if (!motor.pwmAttached || motor.twoInput) return;
    writePwmOutput(motor.config.pwmPin, motor.pwmChannel, duty);
}

// Drive both inputs of a two-input bridge.
void writeInputs(const MotorState &motor, uint32_t in1Duty, uint32_t in2Duty) {
    if (!motor.pwmAttached || !motor.twoInput) return;
    writePwmOutput(motor.config.in1Pin, motor.pwmChannel, in1Duty);
    writePwmOutput(motor.config.in2Pin, motor.in2Channel, in2Duty);
}

void setStandby(MotorState &motor, bool enable) {
    if (motor.config.standbyPin == Unassigned) return;
    // Most drivers use an active low standby input.
    digitalWrite(motor.config.standbyPin, enable ? LOW : HIGH);
}

// ---------------------------------------------------------------------------
// Encoder helpers
// ---------------------------------------------------------------------------

// Previous and current A/B states select one signed count per edge.
DRAM_ATTR const int8_t QuadratureDelta[16] = {
    0, -1, 1, 0,
    1, 0, 0, -1,
    -1, 0, 0, 1,
    0, 1, -1, 0,
};

void ARDUINO_ISR_ATTR captureEncoderEdge(void *arg) {
    auto &motor = *static_cast<MotorState *>(arg);
    const uint8_t state = static_cast<uint8_t>((digitalRead(motor.config.encoderAPin) << 1) |
                                               digitalRead(motor.config.encoderBPin));
    motor.rawCount = motor.rawCount + QuadratureDelta[(motor.lastAB << 2) | state];
    motor.lastAB = state;
}

// One rising edge of a single channel encoder: one pulse, signed by the
// direction the motor is driven in.
void ARDUINO_ISR_ATTR captureEncoderPulse(void *arg) {
    auto &motor = *static_cast<MotorState *>(arg);
    const uint32_t now = micros();
    portENTER_CRITICAL_ISR(&encoderMux);
    const uint32_t since = now - motor.lastEdgeMicros;
    if (!motor.edgeSeen || since >= motor.config.encoderDebounceMicros) {
        motor.periodMicros = motor.edgeSeen ? since : 0;
        motor.lastEdgeMicros = now;
        motor.edgeSeen = true;
        motor.rawCount = motor.rawCount + static_cast<int32_t>(motor.direction);
    }
    portEXIT_CRITICAL_ISR(&encoderMux);
}

float countsPerWheelRevolution(const WindifySrcKitMotorConfig &config) {
    return config.pulsesPerRevolution * (config.encoderOnOutputShaft ? 1.0f : config.gearRatio);
}

// Speed of a single channel encoder from the time between pulses. Counting
// pulses over a 20 ms window would only see one or two slots of a 20 slot
// disc, so the period gives a far finer reading.
float singleChannelRpm(MotorState &motor, float countsPerTurn) {
    portENTER_CRITICAL(&encoderMux);
    const bool seen = motor.edgeSeen;
    const uint32_t lastEdge = motor.lastEdgeMicros;
    uint32_t period = motor.periodMicros;
    portEXIT_CRITICAL(&encoderMux);

    if (!seen || period == 0) return 0.0f;
    const uint32_t sinceEdge = micros() - lastEdge;
    if (sinceEdge >= SingleChannelStallMicros) return 0.0f;
    // A wheel that slows down has not pulsed for longer than its last period,
    // so the elapsed time bounds the speed from above.
    if (sinceEdge > period) period = sinceEdge;
    const float rpm = 60000000.0f / (static_cast<float>(period) * countsPerTurn);
    return motor.direction < 0 ? -rpm : rpm;
}

void sampleEncoders() {
    const unsigned long now = millis();
    if (now - lastEncoderSampleMs < EncoderSampleInterval) return;
    const unsigned long elapsed = now - lastEncoderSampleMs;
    lastEncoderSampleMs = now;

    for (auto &motor : motors) {
        if (!motor.encoderReady) continue;
        const uint32_t count = motor.rawCount;
        const int32_t counted = static_cast<int32_t>(count - motor.lastSampleCount);
        motor.lastSampleCount = count;
        const float countsPerTurn = countsPerWheelRevolution(motor.config);
        if (countsPerTurn <= 0.0f) continue;
        const float measured = motor.singleChannel ?
            singleChannelRpm(motor, countsPerTurn) :
            (counted / countsPerTurn) * 60000.0f / elapsed;
        motor.rpm = motor.config.invertEncoder ? -measured : measured;
    }
}

void registerPollOnce() {
    if (pollRegistered) return;
    windifySrcKitAddInputPoll(sampleEncoders);
    pollRegistered = true;
}

// Every GPIO a motor configuration claims.
constexpr int ClaimedPinCount = 7;
void claimedPins(const WindifySrcKitMotorConfig &config, bool twoInput, int (&pins)[ClaimedPinCount]) {
    pins[0] = twoInput ? config.in1Pin : config.pwmPin;
    pins[1] = twoInput ? config.in2Pin : Unassigned;
    pins[2] = twoInput ? Unassigned : config.directionPin;
    pins[3] = config.standbyPin;
    pins[4] = config.encoderAPin;
    pins[5] = config.encoderBPin;
    pins[6] = Unassigned;
}

bool pinsOverlap(const int (&a)[ClaimedPinCount], const int (&b)[ClaimedPinCount]) {
    for (const int pin : a) {
        if (pin == Unassigned) continue;
        for (const int other : b) {
            if (pin == other) return true;
        }
    }
    return false;
}

bool pinsDistinct(const int (&pins)[ClaimedPinCount]) {
    for (int first = 0; first < ClaimedPinCount; ++first) {
        if (pins[first] == Unassigned) continue;
        for (int second = first + 1; second < ClaimedPinCount; ++second) {
            if (pins[first] == pins[second]) return false;
        }
    }
    return true;
}

// Duty in LEDC counts for a request of 0..100 percent, scaled by the duty
// limit of the motor.
uint32_t dutyFor(const MotorState &motor, float magnitudePercent) {
    float limit = motor.config.maxDutyPercent;
    if (!(limit > 0.0f) || limit > 100.0f) limit = 100.0f;
    const float duty = magnitudePercent * limit / 100.0f * PwmMaxDuty / 100.0f;
    if (duty <= 0.0f) return 0;
    if (duty >= PwmMaxDuty) return PwmMaxDuty;
    return static_cast<uint32_t>(duty + 0.5f);
}

}  // namespace

// ---------------------------------------------------------------------------
// Motor control
// ---------------------------------------------------------------------------

WindifySrcKitMotorConfig windifySrcKitMotorDefaultConfig(int index) {
    WindifySrcKitMotorConfig config;
    const bool left = index == 0;
    if (index != 0 && index != 1) return config;
    config.in1Pin = left ? MotorLeftIn1 : MotorRightIn1;
    config.in2Pin = left ? MotorLeftIn2 : MotorRightIn2;
    config.pwmPin = left ? MotorLeftPwm : MotorRightPwm;
    config.directionPin = left ? MotorLeftDirection : MotorRightDirection;
    config.standbyPin = MotorStandby;
    config.encoderAPin = left ? EncoderLeftA : EncoderRightA;
    config.encoderBPin = left ? EncoderLeftB : EncoderRightB;
    return config;
}

bool windifySrcKitMotorBegin(int index, const WindifySrcKitMotorConfig &config) {
    if (index < 0 || index >= WINDIFY_SRCKIT_MOTOR_COUNT) return false;

    const bool hasIn1 = config.in1Pin != Unassigned;
    const bool hasIn2 = config.in2Pin != Unassigned;
    if (hasIn1 != hasIn2) return false;
    const bool twoInput = hasIn1 && hasIn2;
    if (!twoInput && config.pwmPin == Unassigned) return false;
    if (config.encoderAPin == Unassigned && config.encoderBPin != Unassigned) return false;

    int pins[ClaimedPinCount];
    claimedPins(config, twoInput, pins);
    if (!pinsDistinct(pins)) return false;

    MotorState &motor = motors[index];

    // A legacy motor either names a direction GPIO or an index on the
    // expander that carries its direction inputs.
    const bool directionOnExpander = !twoInput && config.directionPin == Unassigned;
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
        const MotorState &used = motors[other];
        int usedPins[ClaimedPinCount];
        claimedPins(used.config, used.twoInput, usedPins);
        if (pinsOverlap(pins, usedPins)) return false;
        if (directionOnExpander && used.directionOnExpander &&
            expanderMotorIndex == used.expanderMotorIndex) {
            return false;
        }
    }

    // Check I2C before attaching PWM so a failed init can be retried.
    if (directionOnExpander &&
        (!windifySrcKitExpanderBegin() || !windifySrcKitExpanderSetMotorDirection(expanderMotorIndex, true))) {
        return false;
    }

    // Core 2.x channels: two per motor, so a two-input bridge never shares a
    // channel (and therefore a duty) with another motor.
    const uint8_t pwmChannel = static_cast<uint8_t>(index * 2);
    const uint8_t in2Channel = static_cast<uint8_t>(index * 2 + 1);
    if (twoInput) {
        if (!attachPwm(pwmChannel, config.in1Pin) || !attachPwm(in2Channel, config.in2Pin)) return false;
    } else if (!attachPwm(pwmChannel, config.pwmPin)) {
        return false;
    }

    if (motor.encoderReady) {
        detachInterrupt(motor.config.encoderAPin);
        if (!motor.singleChannel) detachInterrupt(motor.config.encoderBPin);
        motor.encoderReady = false;
    }
    motor.config = config;
    motor.twoInput = twoInput;
    motor.pwmChannel = pwmChannel;
    motor.in2Channel = in2Channel;
    motor.pwmAttached = true;
    motor.directionOnExpander = directionOnExpander;
    motor.expanderMotorIndex = expanderMotorIndex;
    motor.lastPercent = 0.0f;
    motor.direction = 1;

    if (twoInput) {
        // Both inputs low: the bridge coasts (and the DRV8871 sleeps).
        writeInputs(motor, 0, 0);
    } else if (!directionOnExpander) {
        pinMode(config.directionPin, OUTPUT);
        digitalWrite(config.directionPin, LOW);
    }
    if (config.standbyPin != Unassigned) {
        pinMode(config.standbyPin, OUTPUT);
        setStandby(motor, false);
    }

    motor.rawCount = 0;
    motor.countOffset = 0;
    motor.lastSampleCount = 0;
    motor.rpm = 0.0f;
    motor.edgeSeen = false;
    motor.periodMicros = 0;
    motor.singleChannel = config.encoderAPin != Unassigned && config.encoderBPin == Unassigned;

    if (motor.singleChannel) {
        pinMode(config.encoderAPin, INPUT_PULLUP);
        attachInterruptArg(config.encoderAPin, captureEncoderPulse, &motor, RISING);
        motor.encoderReady = true;
        registerPollOnce();
    } else if (config.encoderAPin != Unassigned) {
        pinMode(config.encoderAPin, INPUT_PULLUP);
        pinMode(config.encoderBPin, INPUT_PULLUP);
        motor.lastAB = static_cast<uint8_t>((digitalRead(config.encoderAPin) << 1) |
                                            (digitalRead(config.encoderBPin) << 0));
        attachInterruptArg(config.encoderAPin, captureEncoderEdge, &motor, CHANGE);
        attachInterruptArg(config.encoderBPin, captureEncoderEdge, &motor, CHANGE);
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

    if (!(percent == percent)) percent = 0.0f;  // NaN coasts.
    if (percent > 100.0f) percent = 100.0f;
    if (percent < -100.0f) percent = -100.0f;

    const bool forward = percent >= 0.0f;
    const uint32_t duty = dutyFor(motor, forward ? percent : -percent);
    motor.lastPercent = percent;
    if (percent > 0.0f) motor.direction = 1;
    if (percent < 0.0f) motor.direction = -1;

    if (motor.twoInput) {
        if (duty == 0) {
            writeInputs(motor, 0, 0);
        } else if (forward) {
            // Slow decay: IN1 high, IN2 low for the drive part of the period
            // and high (brake) for the rest.
            writeInputs(motor, PwmMaxDuty, PwmMaxDuty - duty);
        } else {
            writeInputs(motor, PwmMaxDuty - duty, PwmMaxDuty);
        }
        return;
    }

    if (motor.directionOnExpander) {
        // A bus failure leaves the last known direction in place, so the
        // motor coasts rather than changing direction halfway.
        if (!windifySrcKitExpanderSetMotorDirection(motor.expanderMotorIndex, forward)) return;
    } else {
        digitalWrite(motor.config.directionPin, forward ? HIGH : LOW);
    }
    writePwm(motor, duty);
}

float windifySrcKitMotorSpeed(int index) {
    if (index < 0 || index >= WINDIFY_SRCKIT_MOTOR_COUNT) return 0.0f;
    return motors[index].lastPercent;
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
    motor.lastPercent = 0.0f;
    if (motor.twoInput) {
        writeInputs(motor, 0, 0);
        return;
    }
    writePwm(motor, 0);
}

void windifySrcKitMotorBrake(int index) {
    if (index < 0 || index >= WINDIFY_SRCKIT_MOTOR_COUNT) return;
    MotorState &motor = motors[index];
    if (!motor.ready) return;
    motor.lastPercent = 0.0f;
    if (motor.twoInput) {
        // Both inputs high: the low side switches short the motor.
        writeInputs(motor, PwmMaxDuty, PwmMaxDuty);
        return;
    }
    writePwm(motor, 0);
    // Short brake: both direction inputs asserted.
    if (motor.directionOnExpander) {
        if (!windifySrcKitExpanderSetMotorBrake(motor.expanderMotorIndex)) return;
    } else {
        digitalWrite(motor.config.directionPin, HIGH);
    }
    writePwm(motor, PwmMaxDuty);
}

long windifySrcKitMotorCount(int index) {
    if (index < 0 || index >= WINDIFY_SRCKIT_MOTOR_COUNT) return 0;
    const MotorState &motor = motors[index];
    return static_cast<int32_t>(motor.rawCount - motor.countOffset);
}

float windifySrcKitMotorCountsPerWheelRevolution(int index) {
    if (index < 0 || index >= WINDIFY_SRCKIT_MOTOR_COUNT || !motors[index].encoderReady) return 0.0f;
    return countsPerWheelRevolution(motors[index].config);
}

float windifySrcKitMotorRpm(int index) {
    if (index < 0 || index >= WINDIFY_SRCKIT_MOTOR_COUNT) return 0.0f;
    return motors[index].rpm;
}

void windifySrcKitMotorResetCount(int index) {
    if (index < 0 || index >= WINDIFY_SRCKIT_MOTOR_COUNT) return;
    MotorState &motor = motors[index];
    motor.countOffset = motor.rawCount;
    motor.lastSampleCount = motor.countOffset;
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
