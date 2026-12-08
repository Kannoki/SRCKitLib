#pragma once

#include <Windify_SRCKit_Core.h>
#include <Windify_SRCKit_PID.h>
#include <Windify_SRCKit_Pins.h>

// Maximum number of motors this library can drive at the same time.
constexpr int WINDIFY_SRCKIT_MOTOR_COUNT = 4;

// Number of motors the 25GA370 / JGA25-370 balancing chassis uses.
constexpr int WINDIFY_SRCKIT_BALANCE_MOTOR_COUNT = 2;

// ---------------------------------------------------------------------------
// Motor configuration
// ---------------------------------------------------------------------------

// Wiring of a single DC motor with an optional speed encoder.
//
// Two driver wirings are supported:
//
// - Two-input bridge (DRV8871, DRV8833, ...): set in1Pin and in2Pin. Both
//   inputs carry PWM, so no enable or direction pin is needed. The bridge is
//   driven in slow decay (drive / brake), which gives a speed that follows
//   the duty cycle closely at low speed.
// - PWM + direction (legacy): set pwmPin, and either directionPin or leave it
//   Unassigned to drive the direction through the MCP23017 expander.
//
// Two encoder types are supported:
//
// - Quadrature: set encoderAPin and encoderBPin. Every edge of A and B is
//   counted with its sign.
// - Single channel (HC-020K, slotted optical disc): set encoderAPin only.
//   Every rising edge counts one pulse, signed by the direction the motor was
//   last driven in, and the speed is measured from the time between pulses.
//
// Use WindifySrcKitPins::Unassigned (-1) for any signal that is not wired.
struct WindifySrcKitMotorConfig {
    // Inputs of a two-input H-bridge such as the DRV8871. When both are set
    // they take precedence over pwmPin and directionPin.
    int in1Pin = WindifySrcKitPins::Unassigned;
    int in2Pin = WindifySrcKitPins::Unassigned;

    // ESP32 classic LEDC PWM output driving the H-bridge enable input.
    int pwmPin = WindifySrcKitPins::Unassigned;
    // Direction input of the H-bridge.
    //
    // The SRC Kit has no GPIO left for the direction inputs, so they sit on
    // the MCP23017 expander. Leave this at Unassigned to let the library
    // drive the direction through the expander, which is what the board of
    // the SRC Kit does.
    int directionPin = WindifySrcKitPins::Unassigned;
    // Optional standby input of the H-bridge, -1 when not wired.
    int standbyPin = WindifySrcKitPins::Unassigned;
    // Encoder inputs. Leave encoderBPin Unassigned for a single channel
    // encoder.
    int encoderAPin = WindifySrcKitPins::Unassigned;
    int encoderBPin = WindifySrcKitPins::Unassigned;

    // Free running speed of the motor in RPM at full duty. The 25GA370 /
    // JGA25-370 12V gearbox motor is rated at 130 RPM.
    float maxRpm = 130.0f;
    // Counts per revolution of the shaft the encoder sits on. The stock
    // quadrature encoder produces 11 cycles, each decoded on four edges. An
    // HC-020K with the usual 20 slot disc counts 20.
    float pulsesPerRevolution = 44.0f;
    // Gearbox ratio of the 25GA370 / JGA25-370 (1:30).
    float gearRatio = 30.0f;

    // True when the encoder is mounted on the gearbox output shaft instead of
    // the motor shaft. The 25GA370 / JGA25-370 ships with the encoder on the
    // motor shaft, so the measured speed has to be scaled down by the gear
    // ratio.
    bool encoderOnOutputShaft = false;

    // Highest duty cycle the driver ever applies, 1..100 percent. A request
    // of 100 percent maps to this duty. Use it to run low voltage motors from
    // a higher battery voltage, for example 6 V TT gear motors from a 3S
    // pack: 6 V / 12.6 V is roughly 50 percent.
    float maxDutyPercent = 100.0f;

    // Shortest time between two pulses of a single channel encoder, in
    // microseconds. Shorter pulses are taken as noise from the comparator of
    // the encoder board and ignored.
    uint32_t encoderDebounceMicros = 500;

    // Reverse the sign of the encoder count so a positive speed always means
    // the same rotation direction as a positive duty cycle.
    bool invertEncoder = false;

    // Index of the motor on the I2C expander, -1 to 2, that carries the
    // direction inputs of this motor.
    //
    // The SRC Kit has no GPIO left for the direction inputs, so they sit on
    // the MCP23017 expander. The default of -1 picks the motor index, so
    // motor 0 uses the left driver and motor 1 the right one.
    int expanderMotorIndex = -1;
};

// ---------------------------------------------------------------------------
// Motor control
// ---------------------------------------------------------------------------

// Default wiring of motor port 0 (left) or 1 (right) on the SRC Kit board,
// taken from Windify_SRCKit_Pins.h. Adjust the encoder and gearbox fields to
// the motor that is fitted before passing it to windifySrcKitMotorBegin.
WindifySrcKitMotorConfig windifySrcKitMotorDefaultConfig(int index);

// Configure and start a motor. Returns false when the configuration is
// unusable (missing pins, or the pins collide with another motor).
bool windifySrcKitMotorBegin(int index, const WindifySrcKitMotorConfig &config);

// Drive the motor at the given duty cycle, -100..100 percent.
void windifySrcKitMotorSetSpeed(int index, float percent);

// Apply the configured maximum RPM to the requested duty cycle and drive the
// motor at the given speed in RPM.
void windifySrcKitMotorSetRpm(int index, float rpm);

// Duty cycle last applied, -100..100 percent of the request.
float windifySrcKitMotorSpeed(int index);

// Coast: the motor is released and freewheels.
void windifySrcKitMotorStop(int index);

// Brake: the H-bridge short brakes the motor.
void windifySrcKitMotorBrake(int index);

// Signed encoder count since the last reset.
long windifySrcKitMotorCount(int index);

// Decoded counts per revolution of the wheel, or 0 if no encoder is ready.
float windifySrcKitMotorCountsPerWheelRevolution(int index);

// Measured speed in RPM, averaged over the last sampling window.
float windifySrcKitMotorRpm(int index);

// Reset the encoder count of a motor.
void windifySrcKitMotorResetCount(int index);

// True when the motor has been configured successfully.
bool windifySrcKitMotorReady(int index);

// ---------------------------------------------------------------------------
// Balance controller
// ---------------------------------------------------------------------------

// Gains of the two loop cascade that balances a two wheel chassis: an inner
// tilt PD loop and an outer wheel speed PI loop.
struct WindifySrcKitBalanceConfig {
    // Tilt angle that counts as upright, in degrees.
    float targetTiltDeg = 0.0f;
    // Inner tilt loop gains. The tilt error is measured in degrees, so these
    // are usually much larger than the speed loop gains.
    float angleKp = 18.0f;
    float angleKi = 0.0f;
    float angleKd = 0.6f;
    // Outer wheel speed loop gains.
    float speedKp = 1.4f;
    float speedKi = 4.0f;
    // Speed limits of the chassis in RPM.
    float minRpm = -160.0f;
    float maxRpm = 160.0f;
    // Tilt beyond this angle is considered a fall; the controller stops
    // driving the wheels. Set to 0 to disable the check.
    float fallAngleDeg = 35.0f;
    // Low pass factor applied to the gyro rate, 0..1. 0 disables the filter
    // and passes the rate through unchanged, 1 keeps only the oldest sample.
    float gyroSmoothing = 0.2f;
};

// Prepare the balance controller.
void windifySrcKitBalanceInit(const WindifySrcKitBalanceConfig &config);

// Run one balance step.
//
// tiltDeg is the current tilt of the chassis in degrees and gyroRateDps the
// measured rotation rate in degrees per second. The function returns the
// wheel speed targets in RPM for the left and right motor.
//
// The caller is responsible for feeding the tilt in (for example from
// Windify_SRCKit_MPU) and for applying the returned speeds with
// windifySrcKitMotorSetRpm.
void windifySrcKitBalanceUpdate(float tiltDeg, float gyroRateDps, float dtSeconds,
                                float &leftRpm, float &rightRpm);

// True when the last balance step considered the chassis upright.
bool windifySrcKitBalanceUpright();

// Stop the balance controller and release the motors.
void windifySrcKitBalanceStop();
