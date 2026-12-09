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

// Wiring of a single DC motor with an incremental quadrature encoder.
//
// The pin values are runtime configuration because the SRC Kit schematic is
// not part of the source tree. Use WindifySrcKitPins::Unassigned (-1) for any
// signal that is not wired.
struct WindifySrcKitMotorConfig {
    // ESP32 classic LEDC output: IN1 on a two-input bridge, enable on a legacy driver.
    int pwmPin = WindifySrcKitPins::Unassigned;
    // Direction input of the H-bridge.
    //
    // Used only by legacy PWM + direction drivers. Leave unassigned for a
    // two-input bridge, or to drive legacy direction through the MCP23017.
    int directionPin = WindifySrcKitPins::Unassigned;
    // Optional standby input of the H-bridge, -1 when not wired.
    int standbyPin = WindifySrcKitPins::Unassigned;
    // Quadrature encoder inputs.
    int encoderAPin = WindifySrcKitPins::Unassigned;
    int encoderBPin = WindifySrcKitPins::Unassigned;

    // Free running speed of the motor in RPM at full duty. The 25GA370 /
    // JGA25-370 12V gearbox motor is rated at 130 RPM.
    float maxRpm = 130.0f;
    // Quadrature counts per motor shaft revolution before the gearbox.
    // The stock encoder produces 11 cycles, each decoded on four edges.
    float pulsesPerRevolution = 44.0f;
    // Gearbox ratio of the 25GA370 / JGA25-370 (1:30).
    float gearRatio = 30.0f;

    // True when the encoder is mounted on the gearbox output shaft instead of
    // the motor shaft. The 25GA370 / JGA25-370 ships with the encoder on the
    // motor shaft, so the measured speed has to be scaled down by the gear
    // ratio.
    bool encoderOnOutputShaft = false;

    // Reverse the sign of the encoder count so a positive speed always means
    // the same rotation direction as a positive duty cycle.
    bool invertEncoder = false;

    // Index of the motor on the I2C expander, -1 to 2, that carries the
    // direction inputs of this motor.
    //
    // Used by legacy expander drivers. The default of -1 picks the motor
    // index. A two-input bridge does not use the expander.
    int expanderMotorIndex = -1;
    // Second PWM input for a two-input bridge such as the fitted DRV8871.
    // Appended to preserve the order of legacy aggregate initializers.
    int reversePwmPin = WindifySrcKitPins::Unassigned;
};

// ---------------------------------------------------------------------------
// Motor control
// ---------------------------------------------------------------------------

// Configure and start a motor. Returns false when the configuration is
// unusable (missing pins, or the pins collide with another motor).
bool windifySrcKitMotorBegin(int index, const WindifySrcKitMotorConfig &config);

// Calibrate an initialized motor. Pulses are decoded quadrature counts at the
// motor shaft. Existing encoder counts are retained.
void windifySrcKitMotorSetEncoder(int index, float maxRpm, float pulsesPerRevolution, float gearRatio);

// Drive the motor at the given duty cycle, -100..100 percent.
void windifySrcKitMotorSetSpeed(int index, float percent);

// Apply the configured maximum RPM to the requested duty cycle and drive the
// motor at the given speed in RPM.
void windifySrcKitMotorSetRpm(int index, float rpm);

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

// Start the onboard motor and encoder at M1 (0) or M2 (1).
inline bool windifySrcKitMotorBeginOnBoard(int index) {
    if (index != 0 && index != 1) return false;
    if (windifySrcKitMotorReady(index)) return true;

    using namespace WindifySrcKitPins;
    WindifySrcKitMotorConfig config;
    config.pwmPin = index == 0 ? MotorLeftIn1 : MotorRightIn1;
    config.reversePwmPin = index == 0 ? MotorLeftIn2 : MotorRightIn2;
    config.encoderAPin = index == 0 ? EncoderLeftA : EncoderRightA;
    config.encoderBPin = index == 0 ? EncoderLeftB : EncoderRightB;
    return windifySrcKitMotorBegin(index, config);
}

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
