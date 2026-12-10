#pragma once

// Every tunable of the car lives here. Pins come from Windify_SRCKit_Pins.h
// (RC_Car pin map); see PLAN.md section 3.

#include <stdint.h>

namespace cfg {

// ---------------------------------------------------------------------------
// Chassis
// ---------------------------------------------------------------------------

constexpr float WHEEL_DIAMETER_MM = 65.0f;
// Distance between the centres of the two tyre contact patches (the track
// width), used to turn encoder travel into a heading angle. Measure it on
// the bench: car weight on the wheels, ruler between the centres of the two
// tyres. The value below is provisional.
constexpr float TRACK_WIDTH_MM = 180.0f;
// Scale for the encoder-derived turn angle (1.0 = ideal rolling). >1 turns
// less than commanded, <1 turns more. Calibrate with a measured 45 deg turn.
constexpr float TURN_ANGLE_CORRECTION = 1.0f;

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
constexpr bool LINE_RAW_LOG = true;     // Stream the eye readings on the serial console.
constexpr uint32_t LINE_RAW_LOG_MS = 100;  // Period of the eye log.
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
// Controller stick mapping
// ---------------------------------------------------------------------------
// The left stick reads rotated on this controller (pulling left reverses the
// car), so the horizontal axis drives throttle and the vertical drives turn.
// Flip INVERT_LEFT_X / INVERT_LEFT_Y when a direction still runs backwards:
// after SWAP, left/right is throttle and up/down is turn.

constexpr bool SWAP_LEFT_X_Y = true;
constexpr bool INVERT_LEFT_X = false;
constexpr bool INVERT_LEFT_Y = false;
// Right stick Y drives the claw lift. Flip when up moves the lift down.
constexpr bool INVERT_RIGHT_Y = false;
// The D-pad up/down also nudges the claw lift. Off: the D-pad only changes
// the line-follow base speed, so it never moves the lift by itself.
constexpr bool CLAW_LIFT_DPAD = false;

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

// Motor directions for line following and sensor calibration.
constexpr bool LINE_INVERT_LEFT_MOTOR = false;
constexpr bool LINE_INVERT_RIGHT_MOTOR = true;
// Keep each line-follow motor command for this long before updating it.
constexpr uint32_t LINE_MOTOR_HOLD_MS = 80;
constexpr float LINE_BASE_SPEED = 40.0f;       // Percent, D-pad up/down adjusts.
constexpr float LINE_BASE_SPEED_STEP = 5.0f;
constexpr float LINE_BASE_SPEED_MIN = 15.0f;
constexpr float LINE_BASE_SPEED_MAX = 90.0f;
constexpr float LINE_CORNER_SLOWDOWN = 0.4f;   // Share of base shed at |position| = 2.
// Line geometry: a 16 mm wide line under five eyes spaced 16 mm apart. One
// position unit is one eye pitch, so when two adjacent eyes see the line the
// position resolves to half a unit (8 mm).
constexpr float LINE_WIDTH_MM = 16.0f;
constexpr float LINE_EYE_PITCH_MM = 16.0f;

// PID gains on the position error (eye units, -2..2). The turn output is a
// percent of the speed cap, added to the left wheel and removed from the
// right one.
// P: 25 % per eye corrects a full 16 mm offset with a quarter-range turn.
// D: damps the 8 mm position steps; with TAU below it dominates near centre.
// I: small, only trims a steady sideways bias (wheel mismatch), limited.
constexpr float LINE_KP = 25.0f;   // Percent per eye.
constexpr float LINE_KI = 2.0f;    // Percent per eye-second.
constexpr float LINE_KD = 1.5f;    // Percent per (eye per second).
// Anti-windup limit of the integral, in eye-seconds.
constexpr float LINE_INTEGRAL_LIMIT = 0.5f;
// Steering output limit, percent.
constexpr float LINE_TURN_LIMIT = 100.0f;
// Flip when the car steers away from the line (eyes wired right to left, or
// motors swapped). Inverts the position sign for the whole follower.
constexpr bool LINE_STEER_INVERT = true;
constexpr float LINE_SEARCH_SPEED = 35.0f;     // Spin speed while the line is lost.
constexpr uint32_t LINE_LOST_STOP_MS = 1500;
constexpr uint32_t LINE_FINISH_BAR_MS = 120;   // Every eye on black this long = finish.
constexpr bool LINE_STOP_AT_FINISH_BAR = true;

// Longitudinal distance from the eye row to the drive-wheel axle.
// The route advances this encoder distance before turning at a detected junction.
constexpr float LINE_SENSOR_TO_AXLE_MM = 205.0f;
// Low-pass time of the position derivative, in seconds. Long enough to smooth
// the 8 mm steps of a 16 mm line over a 16 mm pitch.
constexpr float LINE_DERIVATIVE_TAU_S = 0.08f;

constexpr float CALIBRATION_SPEED = 35.0f;
// Spin right, left, right: every eye sweeps over line and ground.
constexpr uint32_t CALIBRATION_SWEEP_MS[] = {500, 1000, 500};
// TCRT5000 height above the floor, 0.2..15 mm. Only seeds the threshold
// until the first calibration.
constexpr float LINE_SENSOR_HEIGHT_MM = 3.0f;
// Read the eye outputs through the ADC. The eye output is compared with the
// fixed threshold below instead of calibrating first.
constexpr bool LINE_SENSOR_DIGITAL = false;
// ADC count above which an eye counts as seeing the line (black reads high on
// this board: the module output drives the ADC pin through its divider).
constexpr int LINE_ADC_THRESHOLD = 3200;
// Invert the ADC comparison when the line reads low instead of high.
constexpr bool LINE_ADC_INVERTED = false;
// Analog only: minimum normalized black strength an eye must show to count.
constexpr float LINE_STRENGTH_MIN = 0.05f;
// True when an eye reads HIGH over the black line. Most TCRT5000 modules
// read LOW over black (LED on), so this stays false unless yours differs.
constexpr bool LINE_EYE_ACTIVE_HIGH = false;
// Eye pins, outer left first. Each eye: 10k series + 15k to GND. This board has
// no GPIO36/39 (VP/VN), so eyes 1 and 2 use GPIO33 (ADC1) and GPIO25 (ADC2,
// fine with Bluetooth Classic; only Wi-Fi blocks ADC2).
constexpr int LINE_EYE_PINS[5] = {33, 25, 34, 35, 32};

// ---------------------------------------------------------------------------
// Heading limit and the programmed run
// ---------------------------------------------------------------------------

// Allow the car to drift up to this many degrees off the line heading before
// the follower pulls it back: keeps a tight line from being lost on noise.
constexpr float LINE_MAX_HEADING_DEG = 5.0f;
// Spin speed of the fixed turns in the programmed run, percent.
constexpr float PROGRAM_TURN_SPEED = 30.0f;
// Duty of the forward segments, percent.
constexpr float PROGRAM_FORWARD_SPEED = 30.0f;

// SRC1 autonomous route, L1 + Up. Positive angles turn right.
constexpr float PROGRAM_BRANCH_TURN_DEG = -90.0f;
constexpr float PROGRAM_DROP_TURN_DEG = 70.0f;
// The pickup object is at the branch line end. The claw tip leads the axle.
constexpr float PROGRAM_CLAW_TO_AXLE_MM = 250.0f;
constexpr uint8_t PROGRAM_DELIVERY_COUNT = 3;
constexpr uint32_t PROGRAM_BARRIER_EXTRA_MS = 500;
constexpr uint32_t PROGRAM_SENSOR_STABLE_MS = 40;
constexpr uint32_t PROGRAM_END_LINE_MS = 60;
constexpr uint32_t PROGRAM_SERVO_SETTLE_MS = 200;
constexpr uint32_t PROGRAM_STAGE_TIMEOUT_MS = 60000;
constexpr uint32_t PROGRAM_TURN_TIMEOUT_MS = 8000;
constexpr float PROGRAM_ANGLE_TOLERANCE_DEG = 2.0f;
constexpr float PROGRAM_DISTANCE_TOLERANCE_CM = 0.5f;
constexpr float PROGRAM_HEADING_KP = 1.5f;
constexpr float PROGRAM_CLAW_GRIP_US = 500.0f;
constexpr float PROGRAM_CLAW_RELEASE_US = 1500.0f;
constexpr float PROGRAM_LIFT_UP_US = 1500.0f;
constexpr float PROGRAM_LIFT_DOWN_US = 500.0f;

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
// End stops widened to the servo's full 0-180 sweep (500..2500 us): with
// 800..2200 it only travelled 90-180 degrees.
constexpr ServoSettings CLAW_LIFT = {500.0f, 2500.0f, 1000.0f, 1000.0f};
// Set when stick up moves the lift down.
constexpr bool CLAW_LIFT_INVERT = false;

// MG90S claw.
constexpr ServoSettings CLAW = {500.0f, 2000.0f, 1000.0f, 1000.0f};
constexpr float CLAW_OPEN_US = 1000.0f;
constexpr float CLAW_CLOSED_US = 1900.0f;
constexpr float CLAW_NUDGE_US_PER_S = 1000.0f;  // D-pad left/right held.

// MG90S ball holder lift.
constexpr ServoSettings HOLDER = {500.0f, 2200.0f, 1000.0f, 1200.0f};
constexpr float HOLDER_LOAD_US = 1000.0f;
constexpr float HOLDER_DUMP_US = 2000.0f;

// ---------------------------------------------------------------------------
// Status LED (GPIO2, blue LED of the DevKit)
// ---------------------------------------------------------------------------

constexpr int STATUS_LED_PIN = 2;

}  // namespace cfg
