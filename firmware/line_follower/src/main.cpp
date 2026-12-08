// Line following car for the Windify SRC Kit libraries.
//
// Hardware
//   ESP32-WROOM-32 DevKit
//   2x DRV8871 motor driver, IN1/IN2 PWM, slow decay
//   2x 6 V TT gear motor, 65 mm wheels, 150 mm track
//   2x HC-020K single channel speed encoder, 20 slot disc on the wheel shaft
//   1x 5 eye TCRT5000 module, analog outputs
//   3S 18650 pack (12.6 V full) -> DRV8871 VM directly, LM2596 -> 5 V -> ESP32
//
// Wiring (Windify_SRCKit_Pins.h)
//   Left  DRV8871  IN1 GPIO4    IN2 GPIO17
//   Right DRV8871  IN1 GPIO19   IN2 GPIO21
//   Left  HC-020K  D0  GPIO18          (VCC 3.3 V, GND)
//   Right HC-020K  D0  GPIO23          (VCC 3.3 V, GND)
//   TCRT5000 A1..A5 (outer left .. outer right)
//                  GPIO36, GPIO39, GPIO34, GPIO35, GPIO32  (VCC 3.3 V, GND)
//   Start button   GPIO0 (the BOOT button of the DevKit)
//
//   Power the TCRT5000 and HC-020K boards from 3.3 V: their outputs swing to
//   their supply and the ESP32 inputs are not 5 V tolerant. Tie every ground
//   together (battery, LM2596, both DRV8871, ESP32, sensor boards).
//
// Controls
//   BOOT button      idle: calibrate, ready: go, running: stop
//   Serial / app UART   c calibrate, g go, s stop, r toggle raw eye stream
//   App Control Pad  1 calibrate, 2 go, 3 stop, 4 raw stream,
//                    arrows drive by hand while held (stops line following)
//
// Use
//   1. Place the car with the centre eye over the line and calibrate: the car
//      spins in place so every eye sees line and ground.
//   2. Put the car back on the line and go. It stops on a full width bar
//      (finish marker), when the line stays lost, or on stop.
//
// Tuning
//   Start with KD = 0 and raise KP until the car follows the line with a
//   slight wobble, then raise KD until the wobble is damped. Raise BASE_SPEED
//   last.

#include <Arduino.h>
#include <stdarg.h>

#include <Windify_SRCKit_Core.h>
#include <Windify_SRCKit_Encoder.h>
#include <Windify_SRCKit_LineSensor.h>
#include <Windify_SRCKit_Robot.h>

#include "bluefruit_control.h"

#ifndef BLUEFRUIT_NAME
#define BLUEFRUIT_NAME "SRCKit-Car"
#endif

namespace {

// ---------------------------------------------------------------------------
// Car settings
// ---------------------------------------------------------------------------

constexpr float WHEEL_DIAMETER_MM = 65.0f;
constexpr float TRACK_WIDTH_MM = 150.0f;

// TT gear motors are rated 3..6 V and the 3S pack gives up to 12.6 V, so the
// duty is capped at about 6 V.
constexpr float MAX_DUTY_PERCENT = 50.0f;

// HC-020K: 20 slots per revolution, disc on the wheel (gearbox output) shaft.
constexpr float ENCODER_SLOTS = 20.0f;

// Set when a motor turns backwards for a positive speed.
constexpr bool INVERT_LEFT_MOTOR = false;
constexpr bool INVERT_RIGHT_MOTOR = false;

// ---------------------------------------------------------------------------
// Controller settings (percent of the capped duty)
// ---------------------------------------------------------------------------

constexpr float BASE_SPEED = 45.0f;      // Straight line speed.
constexpr float CORNER_SLOWDOWN = 0.4f;  // Fraction of BASE_SPEED shed at |position| = 2.
constexpr float KP = 22.0f;              // Percent per eye of position error.
constexpr float KD = 0.12f;              // Percent per eye per second.
constexpr float SEARCH_SPEED = 40.0f;    // Spin speed while the line is lost.
constexpr float CALIBRATION_SPEED = 35.0f;

constexpr float MANUAL_SPEED = 70.0f;  // Arrow up/down.
constexpr float MANUAL_TURN = 45.0f;   // Arrow left/right.

constexpr unsigned long CONTROL_PERIOD_MS = 5;
constexpr unsigned long LINE_LOST_STOP_MS = 1500;  // Give up after searching this long.
constexpr unsigned long FINISH_BAR_MS = 120;       // Full width bar this long = finish.
constexpr bool STOP_AT_FINISH_BAR = true;

constexpr int START_BUTTON_PIN = WindifySrcKitPins::BootFlash;

// ---------------------------------------------------------------------------

constexpr int LEFT = 0;
constexpr int RIGHT = 1;
constexpr uint32_t ALL_EYES = (1UL << WINDIFY_SRCKIT_LINE_SENSOR_EYE_COUNT) - 1;

enum class State { Idle, Ready, Running, Manual };

WindifySrcKitRobot robot;
State state = State::Idle;
bool streamRaw = false;

float lastPosition = 0.0f;
unsigned long lastControlMs = 0;
unsigned long lineSeenMs = 0;
unsigned long finishBarSinceMs = 0;
unsigned long lastTelemetryMs = 0;

// Arrow buttons held on the app's Control Pad.
bool heldUp = false;
bool heldDown = false;
bool heldLeft = false;
bool heldRight = false;

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

// printf to the serial console and, when connected, to the app's UART screen.
void logf(const char *format, ...) {
    char line[160];
    va_list args;
    va_start(args, format);
    vsnprintf(line, sizeof(line), format, args);
    va_end(args);
    Serial.print(line);
    bluefruit::print(line);
}

void drive(float left, float right) {
    windifySrcKitMotorSetSpeed(LEFT, INVERT_LEFT_MOTOR ? -left : left);
    windifySrcKitMotorSetSpeed(RIGHT, INVERT_RIGHT_MOTOR ? -right : right);
}

void brakeMotors() {
    windifySrcKitMotorBrake(LEFT);
    windifySrcKitMotorBrake(RIGHT);
    windifySrcKitDelay(80);
    windifySrcKitMotorStop(LEFT);
    windifySrcKitMotorStop(RIGHT);
}

float clampPercent(float value) {
    if (value > 100.0f) return 100.0f;
    if (value < -100.0f) return -100.0f;
    return value;
}

float travelledCm() {
    const float counts = (windifySrcKitMotorCount(LEFT) + windifySrcKitMotorCount(RIGHT)) * 0.5f;
    const float countsPerTurn = windifySrcKitMotorCountsPerWheelRevolution(LEFT);
    if (countsPerTurn <= 0.0f) return 0.0f;
    return counts / countsPerTurn * PI * WHEEL_DIAMETER_MM / 10.0f;
}

// Debounced press of the start button.
bool buttonPressed() {
    static bool lastLevel = HIGH;
    static unsigned long changedMs = 0;
    static bool reported = true;
    const bool level = digitalRead(START_BUTTON_PIN);
    const unsigned long now = millis();
    if (level != lastLevel) {
        lastLevel = level;
        changedMs = now;
        reported = false;
    }
    if (!reported && level == LOW && now - changedMs > 30) {
        reported = true;
        return true;
    }
    return false;
}

void printRaw() {
    logf("raw %4d %4d %4d %4d %4d  pos %+.2f\n", windifySrcKitLineSensorReadRaw(0),
         windifySrcKitLineSensorReadRaw(1), windifySrcKitLineSensorReadRaw(2),
         windifySrcKitLineSensorReadRaw(3), windifySrcKitLineSensorReadRaw(4),
         windifySrcKitLineSensorPosition());
}

// ---------------------------------------------------------------------------
// Line following
// ---------------------------------------------------------------------------

// Spin in place so every eye sweeps over the line and the ground.
void calibrate() {
    logf("calibrating: centre eye on the line\n");
    windifySrcKitLineSensorCalibrationBegin();
    const struct {
        float direction;
        unsigned long ms;
    } sweeps[] = {
        {1.0f, 500}, {-1.0f, 1000}, {1.0f, 500},
    };
    for (const auto &sweep : sweeps) {
        drive(sweep.direction * CALIBRATION_SPEED, -sweep.direction * CALIBRATION_SPEED);
        windifySrcKitDelay(sweep.ms);
    }
    brakeMotors();

    const bool ok = windifySrcKitLineSensorCalibrationEnd();
    for (int eye = 0; eye < WINDIFY_SRCKIT_LINE_SENSOR_EYE_COUNT; ++eye) {
        logf("eye %d min %4d max %4d thr %4d\n", eye, windifySrcKitLineSensorCalibrationMin(eye),
             windifySrcKitLineSensorCalibrationMax(eye), windifySrcKitLineSensorEyeThreshold(eye));
    }
    if (!ok) {
        logf("calibration failed: low contrast. Check sensor height (2-10 mm) and wiring.\n");
        state = State::Idle;
        return;
    }
    logf("calibrated, line reads %s. Place on line, then go.\n",
         windifySrcKitLineSensorInverted() ? "high" : "low");
    state = State::Ready;
}

void startRun() {
    if (!windifySrcKitLineSensorCalibrated()) {
        logf("calibrate first\n");
        return;
    }
    windifySrcKitMotorResetCount(LEFT);
    windifySrcKitMotorResetCount(RIGHT);
    lastPosition = windifySrcKitLineSensorPosition();
    const unsigned long now = millis();
    lastControlMs = now;
    lineSeenMs = now;
    finishBarSinceMs = 0;
    state = State::Running;
    logf("running\n");
}

void stopRun(const char *reason) {
    brakeMotors();
    state = windifySrcKitLineSensorCalibrated() ? State::Ready : State::Idle;
    logf("stopped: %s, %.1f cm\n", reason, travelledCm());
}

void followLine() {
    const unsigned long now = millis();
    if (now - lastControlMs < CONTROL_PERIOD_MS) return;
    const float dt = (now - lastControlMs) / 1000.0f;
    lastControlMs = now;

    const uint32_t mask = windifySrcKitLineSensorMask();

    // Finish marker: every eye on black for a while. A crossing line passes
    // under the sensor faster than FINISH_BAR_MS.
    if (STOP_AT_FINISH_BAR && mask == ALL_EYES) {
        if (finishBarSinceMs == 0) finishBarSinceMs = now;
        if (now - finishBarSinceMs >= FINISH_BAR_MS) {
            stopRun("finish bar");
            return;
        }
    } else {
        finishBarSinceMs = 0;
    }

    if (mask == 0) {
        // Line lost: spin towards the side it was last seen on.
        if (now - lineSeenMs >= LINE_LOST_STOP_MS) {
            stopRun("line lost");
            return;
        }
        const float side = lastPosition >= 0.0f ? 1.0f : -1.0f;
        drive(side * SEARCH_SPEED, -side * SEARCH_SPEED);
        return;
    }
    lineSeenMs = now;

    // Positive position: the line is to the right, so the left wheel speeds up.
    const float position = windifySrcKitLineSensorPosition();
    const float derivative = (position - lastPosition) / dt;
    lastPosition = position;

    const float turn = KP * position + KD * derivative;
    const float base = BASE_SPEED * (1.0f - CORNER_SLOWDOWN * fabsf(position) / 2.0f);
    drive(clampPercent(base + turn), clampPercent(base - turn));

    if (now - lastTelemetryMs >= 250) {
        lastTelemetryMs = now;
        logf("pos %+.2f turn %+5.1f rpm %5.1f %5.1f %.1fcm\n", position, turn,
             windifySrcKitMotorRpm(LEFT), windifySrcKitMotorRpm(RIGHT), travelledCm());
    }
}

// ---------------------------------------------------------------------------
// Manual driving (app arrows)
// ---------------------------------------------------------------------------

void applyManualDrive() {
    const float forward = (heldUp ? 1.0f : 0.0f) - (heldDown ? 1.0f : 0.0f);
    const float turn = (heldRight ? 1.0f : 0.0f) - (heldLeft ? 1.0f : 0.0f);
    if (forward == 0.0f && turn == 0.0f) {
        brakeMotors();
        state = windifySrcKitLineSensorCalibrated() ? State::Ready : State::Idle;
        return;
    }
    if (state == State::Running) logf("manual override\n");
    state = State::Manual;
    drive(clampPercent(forward * MANUAL_SPEED + turn * MANUAL_TURN),
          clampPercent(forward * MANUAL_SPEED - turn * MANUAL_TURN));
}

void releaseArrows() {
    const bool wasManual = state == State::Manual;
    heldUp = heldDown = heldLeft = heldRight = false;
    if (wasManual) applyManualDrive();
}

// ---------------------------------------------------------------------------
// Commands
// ---------------------------------------------------------------------------

void handleCommand(char command) {
    switch (command) {
        case 'c':
            if (state == State::Running) stopRun("user");
            if (state != State::Manual) calibrate();
            break;
        case 'g':
            if (state == State::Idle || state == State::Ready) startRun();
            break;
        case 's':
            if (state == State::Running) stopRun("user");
            if (state == State::Manual) releaseArrows();
            break;
        case 'r':
            streamRaw = !streamRaw;
            break;
        default:
            break;
    }
}

void handleBluefruit() {
    bluefruit::Event event;
    while (bluefruit::poll(event)) {
        using Type = bluefruit::Event::Type;
        using Button = bluefruit::Button;
        switch (event.type) {
            case Type::Connected:
                logf("app connected. Pad: 1 cal, 2 go, 3 stop, 4 raw, arrows drive\n");
                break;
            case Type::Disconnected:
                // Fail safe: a lost link must never leave the car driving.
                Serial.println("app disconnected");
                releaseArrows();
                break;
            case Type::Text:
                handleCommand(event.text);
                break;
            case Type::Button:
                switch (event.button) {
                    case Button::Up: heldUp = event.pressed; applyManualDrive(); break;
                    case Button::Down: heldDown = event.pressed; applyManualDrive(); break;
                    case Button::Left: heldLeft = event.pressed; applyManualDrive(); break;
                    case Button::Right: heldRight = event.pressed; applyManualDrive(); break;
                    default:
                        if (!event.pressed) break;
                        if (event.button == Button::One) handleCommand('c');
                        if (event.button == Button::Two) handleCommand('g');
                        if (event.button == Button::Three) handleCommand('s');
                        if (event.button == Button::Four) handleCommand('r');
                        break;
                }
                break;
        }
    }
}

WindifySrcKitMotorConfig motorConfig(int index) {
    WindifySrcKitMotorConfig config = windifySrcKitMotorDefaultConfig(index);
    config.encoderBPin = WindifySrcKitPins::Unassigned;  // HC-020K: one channel.
    config.pulsesPerRevolution = ENCODER_SLOTS;
    config.encoderOnOutputShaft = true;
    config.gearRatio = 1.0f;
    config.maxDutyPercent = MAX_DUTY_PERCENT;
    return config;
}

}  // namespace

void setup() {
    Serial.begin(115200);
    pinMode(START_BUTTON_PIN, INPUT_PULLUP);
    windifySrcKitBegin();

    robot.setDimensions(WHEEL_DIAMETER_MM, TRACK_WIDTH_MM);
    if (!robot.begin(motorConfig(LEFT), motorConfig(RIGHT))) {
        Serial.println("motor setup failed: check the pin table");
    }

    WindifySrcKitLineSensorConfig sensor;  // Direct wiring, pins from the pin table.
    sensor.sampleIntervalMillis = 2;
    if (!windifySrcKitLineSensorBegin(sensor)) {
        Serial.println("line sensor setup failed: check the pin table");
    }

    bluefruit::begin(BLUEFRUIT_NAME);
    Serial.println("Line follower ready. BOOT/'c' calibrate, BOOT/'g' go, 's' stop, 'r' raw.");
}

void loop() {
    windifySrcKitTick();

    while (Serial.available()) handleCommand(static_cast<char>(Serial.read()));
    handleBluefruit();

    if (buttonPressed()) {
        switch (state) {
            case State::Idle: calibrate(); break;
            case State::Ready: startRun(); break;
            case State::Running: stopRun("button"); break;
            case State::Manual: releaseArrows(); break;
        }
    }

    if (state == State::Running) {
        followLine();
    } else if (streamRaw && millis() - lastTelemetryMs >= 100) {
        lastTelemetryMs = millis();
        printRaw();
    }
}
