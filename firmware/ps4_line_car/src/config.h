#pragma once

// Every tunable of the car lives here. Pins come from Windify_SRCKit_Pins.h
// (RC_Car pin map); see PLAN.md section 3.

#include <stdint.h>

namespace cfg {

// ---------------------------------------------------------------------------
// Chassis
// ---------------------------------------------------------------------------

constexpr float WHEEL_DIAMETER_MM = 65.0f;

// JGA25-370 12 V, 130 RPM at the wheel, Hall encoder on the motor shaft:
// 11 cycles x 4 edges = 44 counts per motor turn. Check GEAR_RATIO on the
// bench: 10 hand turns of a wheel must read 10 x 44 x GEAR_RATIO counts.
constexpr float MOTOR_MAX_RPM = 130.0f;
constexpr float ENCODER_COUNTS_PER_MOTOR_REV = 44.0f;
constexpr float GEAR_RATIO = 30.0f;

// Set when a wheel turns backwards for a positive command.
constexpr bool INVERT_LEFT_MOTOR = false;
constexpr bool INVERT_RIGHT_MOTOR = false;
// Set when the encoder count falls while the wheel drives forwards.
constexpr bool INVERT_LEFT_ENCODER = false;
constexpr bool INVERT_RIGHT_ENCODER = false;

// ---------------------------------------------------------------------------
// Loop timing
// ---------------------------------------------------------------------------

constexpr uint32_t CONTROL_PERIOD_MS = 5;
constexpr uint32_t TELEMETRY_PERIOD_MS = 200;
constexpr uint32_t WATCHDOG_TIMEOUT_MS = 2000;

// ---------------------------------------------------------------------------
// Manual drive (percent duty)
// ---------------------------------------------------------------------------

constexpr float SPEED_CAP_NORMAL = 60.0f;
constexpr float SPEED_CAP_BOOST = 100.0f;      // R2 held.
constexpr float SPEED_CAP_PRECISION = 30.0f;   // L2 held.
constexpr float TURN_GAIN = 0.7f;              // Share of the cap the turn axis gets.
constexpr float DRIVE_SLEW_PERCENT_PER_S = 400.0f;
// A stick past this fraction takes over from line following.
constexpr float STICK_OVERRIDE = 0.3f;

// ---------------------------------------------------------------------------
// Obstacle guard (HC-SR04)
// ---------------------------------------------------------------------------

// Optional parts. Off for the current build (no HC-SR04, no ball holder servo).
constexpr bool SONAR_ENABLED = false;   // HC-SR04 on GPIO15 / GPIO12.
constexpr bool HOLDER_ENABLED = false;  // Ball holder MG90S on S4 (GPIO13).

constexpr bool OBSTACLE_GUARD_DEFAULT_ON = SONAR_ENABLED;
constexpr int OBSTACLE_SLOW_MM = 300;   // Forward speed scales down below this.
constexpr int OBSTACLE_STOP_MM = 120;   // Forward drive stops below this.
constexpr int OBSTACLE_RESUME_MM = 160; // Line following resumes above this.

// ---------------------------------------------------------------------------
// Line following
// ---------------------------------------------------------------------------

constexpr float LINE_BASE_SPEED = 40.0f;       // Percent, D-pad up/down adjusts.
constexpr float LINE_BASE_SPEED_STEP = 5.0f;
constexpr float LINE_BASE_SPEED_MIN = 15.0f;
constexpr float LINE_BASE_SPEED_MAX = 90.0f;
constexpr float LINE_CORNER_SLOWDOWN = 0.4f;   // Share of base shed at |position| = 2.
constexpr float LINE_KP = 22.0f;               // Percent per eye of position error.
constexpr float LINE_KD = 0.12f;               // Percent per eye per second.
constexpr float LINE_SEARCH_SPEED = 35.0f;     // Spin speed while the line is lost.
constexpr uint32_t LINE_LOST_STOP_MS = 1500;
constexpr uint32_t LINE_FINISH_BAR_MS = 120;   // Every eye on black this long = finish.
constexpr bool LINE_STOP_AT_FINISH_BAR = true;

constexpr float CALIBRATION_SPEED = 35.0f;
// Spin right, left, right: every eye sweeps over line and ground.
constexpr uint32_t CALIBRATION_SWEEP_MS[] = {500, 1000, 500};
// TCRT5000 height above the floor, 0.2..15 mm. Only seeds the threshold
// until the first calibration.
constexpr float LINE_SENSOR_HEIGHT_MM = 3.0f;
// Eye pins, outer left first. Each eye: 10k series + 15k to GND. This board has
// no GPIO36/39 (VP/VN), so eyes 1 and 2 use GPIO33 (ADC1) and GPIO25 (ADC2,
// fine with Bluetooth Classic; only Wi-Fi blocks ADC2).
constexpr int LINE_EYE_PINS[5] = {33, 25, 34, 35, 32};

// ---------------------------------------------------------------------------
// Servos (pulse widths in microseconds, 500..2500)
// ---------------------------------------------------------------------------
// Ports: S1 GPIO27 gun, S2 GPIO26 claw lift, S3 GPIO14 claw, S4 GPIO13 ball
// holder. Claw and lift values are placeholders: find the real end stops
// on the bench with the serial command "s <servo> <us>".

struct ServoSettings {
    float minUs;      // Mechanical end stop.
    float maxUs;      // Mechanical end stop.
    float homeUs;     // Pulse at boot and on R3.
    float rateUsPerS; // Slew rate towards a target; 0 = jump.
};

// TD-8120MG gun trigger.
constexpr ServoSettings GUN = {500.0f, 2500.0f, 500.0f, 0.0f};
constexpr float GUN_REST_US = 500.0f;
constexpr float GUN_FIRE_US = 2500.0f;
constexpr uint32_t GUN_FIRE_HOLD_MS = 500;  // Full 180 deg sweep takes ~0.5 s.
constexpr uint32_t GUN_COOLDOWN_MS = 1200;  // From the trigger pull to the next shot.

// MG90S claw lift. Right stick Y drives it at up to the rate below.
constexpr ServoSettings CLAW_LIFT = {800.0f, 2200.0f, 1500.0f, 1200.0f};
// Set when stick up moves the lift down.
constexpr bool CLAW_LIFT_INVERT = false;

// MG90S claw.
constexpr ServoSettings CLAW = {900.0f, 2000.0f, 1000.0f, 2000.0f};
constexpr float CLAW_OPEN_US = 1000.0f;
constexpr float CLAW_CLOSED_US = 1900.0f;
constexpr float CLAW_NUDGE_US_PER_S = 1000.0f;  // D-pad left/right held.

// MG90S ball holder lift.
constexpr ServoSettings HOLDER = {800.0f, 2200.0f, 1000.0f, 1200.0f};
constexpr float HOLDER_LOAD_US = 1000.0f;
constexpr float HOLDER_DUMP_US = 2000.0f;

// ---------------------------------------------------------------------------
// Status LED (GPIO2, blue LED of the DevKit)
// ---------------------------------------------------------------------------

constexpr int STATUS_LED_PIN = 2;

}  // namespace cfg
