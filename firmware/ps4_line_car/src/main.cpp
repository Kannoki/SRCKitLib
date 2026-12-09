// PS4 controlled line tracking car for the Windify SRC Kit libraries.
//
// Hardware: NodeMCU ESP32 (WROOM-32), 2x DRV8871 + JGA25-370 12 V encoder
// motors, 5 eye TCRT5000 (digital outputs), HC-SR04, TD-8120MG gun servo,
// 2x MG90S (claw, claw lift), DualShock 4 over Bluetooth
// Classic. Pin map: Windify_SRCKit_Pins.h. Plan and controls: PLAN.md.
//
// Loop: windifySrcKitTick() runs the library polls (encoders, line sensor,
// HC-SR04, controller) on every pass; the control step runs every
// CONTROL_PERIOD_MS. Bluetooth runs on core 0, the loop on core 1.

#include <Arduino.h>
#include <esp_task_wdt.h>

#include <Windify_SRCKit_Core.h>

#include "actuators.h"
#include "config.h"
#include "drive.h"
#include "input.h"
#include "line_follow.h"

namespace {

enum class Mode : uint8_t { Manual, LineFollow, Calibrate };

Mode mode = Mode::Manual;
bool wasConnected = false;
uint32_t lastControlMs = 0;
uint32_t lastTelemetryMs = 0;
bool streamRaw = false;
bool streamTelemetry = false;

const char *modeName(Mode m) {
    switch (m) {
        case Mode::Manual: return "manual";
        case Mode::LineFollow: return "line";
        case Mode::Calibrate: return "calibrate";
    }
    return "?";
}

void enterMode(Mode next, const char *why) {
    if (mode == next) return;
    if (next == Mode::Manual) drive::brake();
    Serial.printf("mode %s -> %s (%s)\n", modeName(mode), modeName(next), why);
    mode = next;
}

// ---------------------------------------------------------------------------
// Watchdog
// ---------------------------------------------------------------------------

void startWatchdog() {
    esp_task_wdt_config_t config = {};
    config.timeout_ms = cfg::WATCHDOG_TIMEOUT_MS;
    config.idle_core_mask = 0;  // Only the loop task is watched.
    config.trigger_panic = true;
    // The core usually starts the task watchdog already; reconfigure it, or
    // start it when it is not running.
    if (esp_task_wdt_reconfigure(&config) != ESP_OK) esp_task_wdt_init(&config);
    esp_task_wdt_add(nullptr);
}

// ---------------------------------------------------------------------------
// Status LED: fast blink = no controller, solid = manual, slow blink = line
// following, flicker = calibrating.
// ---------------------------------------------------------------------------

void updateLed(uint32_t nowMs, bool connected) {
    uint32_t period = 0;
    if (!connected) period = 250;
    else if (mode == Mode::LineFollow) period = 1000;
    else if (mode == Mode::Calibrate) period = 100;
    const bool on = period == 0 || (nowMs % period) < period / 2;
    digitalWrite(cfg::STATUS_LED_PIN, on ? HIGH : LOW);
}

// ---------------------------------------------------------------------------
// Controller -> actions
// ---------------------------------------------------------------------------

bool sticksIdle(const input::State &in) {
    return fabsf(in.leftX) < cfg::STICK_OVERRIDE && fabsf(in.leftY) < cfg::STICK_OVERRIDE;
}

void handleButtons(const input::State &in, uint32_t nowMs) {
    using namespace input;

    if (in.wasPressed(Square)) {
        drive::brake();
        enterMode(Mode::Manual, "emergency stop");
    }

    if (in.wasPressed(Options)) {
        if (mode == Mode::LineFollow) {
            enterMode(Mode::Manual, "Options");
        } else if (mode == Mode::Manual) {
            if (line_follow::start(nowMs)) {
                enterMode(Mode::LineFollow, "Options");
            } else {
                Serial.println("line: calibrate first (Share)");
            }
        }
    }

    if (in.wasPressed(Share)) {
        if (mode == Mode::Manual && sticksIdle(in)) {
            Serial.println("calibrate: centre eye on the line, car spins in place");
            line_follow::startCalibration(nowMs);
            enterMode(Mode::Calibrate, "Share");
        } else {
            Serial.println("calibrate: only from manual with the sticks released");
        }
    }

    if (in.wasPressed(L3)) {
        drive::setGuard(!drive::guardOn());
        Serial.printf("obstacle guard %s\n", drive::guardOn() ? "on" : "off");
    }
    if (in.wasPressed(R3)) actuators::home();

    if (in.wasPressed(Circle)) actuators::toggleClaw();
    if (in.wasPressed(Triangle)) actuators::holderUp();
    if (in.wasPressed(Cross)) actuators::holderDown();

    // Two hands to shoot: L1 arms, R1 pulls the trigger.
    if (in.wasPressed(R1)) {
        if (!in.isHeld(L1)) {
            Serial.println("gun: hold L1 to arm");
        } else if (actuators::fire(nowMs)) {
            Serial.println("gun: fire");
        }
    }

    if (in.wasPressed(Up) || in.wasPressed(Down)) {
        line_follow::adjustBaseSpeed(in.wasPressed(Up) ? cfg::LINE_BASE_SPEED_STEP
                                                       : -cfg::LINE_BASE_SPEED_STEP);
        Serial.printf("line base speed %.0f%%\n", line_follow::baseSpeed());
    }
}

void controlStep(uint32_t nowMs, float dt) {
    const input::State &in = input::update();

    if (!in.connected) {
        // Fail safe: no controller, no motion. Servos hold where they are,
        // except the gun, which goes back to rest.
        if (wasConnected) {
            Serial.println("controller lost: braking");
            enterMode(Mode::Manual, "controller lost");
            actuators::safeGun();
        }
        drive::brake();
        actuators::setClawLiftRate(0.0f);
        actuators::nudgeClaw(0.0f);
        wasConnected = false;
        actuators::update(nowMs, dt);
        return;
    }
    if (!wasConnected) Serial.println("controller connected");
    wasConnected = true;

    handleButtons(in, nowMs);

    // Servos run in every mode.
    actuators::setClawLiftRate(in.rightY);
    const float clawRate = (in.isHeld(input::Right) ? 1.0f : 0.0f) -
                           (in.isHeld(input::Left) ? 1.0f : 0.0f);
    actuators::nudgeClaw(clawRate);
    actuators::update(nowMs, dt);

    // Any automatic mode gives way to the left stick.
    if (mode != Mode::Manual && !sticksIdle(in)) enterMode(Mode::Manual, "stick override");

    switch (mode) {
        case Mode::Manual: {
            float cap = cfg::SPEED_CAP_NORMAL;
            if (in.isHeld(input::R2)) cap = cfg::SPEED_CAP_BOOST;
            else if (in.isHeld(input::L2)) cap = cfg::SPEED_CAP_PRECISION;
            drive::arcade(in.leftY, in.leftX, cap, dt);
            break;
        }
        case Mode::LineFollow: {
            const line_follow::Result result = line_follow::step(nowMs, dt);
            if (result != line_follow::Result::Running) {
                enterMode(Mode::Manual, line_follow::stopReason());
                Serial.printf("line: %.1f cm\n", drive::travelledCm());
            }
            break;
        }
        case Mode::Calibrate: {
            const line_follow::Result result = line_follow::stepCalibration(nowMs, dt);
            if (result == line_follow::Result::Done) {
                enterMode(Mode::Manual, "calibrated, Options to start");
            } else if (result == line_follow::Result::Failed) {
                enterMode(Mode::Manual, "calibration failed: low contrast, check height and dividers");
            }
            break;
        }
    }
}

// ---------------------------------------------------------------------------
// Serial console (bench use)
// ---------------------------------------------------------------------------

void printHelp() {
    Serial.println(
        "commands:\n"
        "  r            toggle raw line sensor stream\n"
        "  t            toggle telemetry\n"
        "  s <n> <us>   servo n (0 gun, 1 claw lift, 2 claw, 3 holder) to pulse us\n"
        "  p            print servo pulses\n"
        "  ?            this help");
}

void handleCommand(char *line) {
    switch (line[0]) {
        case 'r': streamRaw = !streamRaw; break;
        case 't': streamTelemetry = !streamTelemetry; break;
        case 's': {
            int id = -1;
            float us = 0.0f;
            if (sscanf(line + 1, "%d %f", &id, &us) == 2 && id >= 0 && id < actuators::Count &&
                actuators::setPulse(static_cast<actuators::ServoId>(id), us)) {
                Serial.printf("servo %d -> %.0f us\n", id, us);
            } else {
                Serial.println("usage: s <0-3> <500-2500>");
            }
            break;
        }
        case 'p':
            for (int id = 0; id < actuators::Count; ++id) {
                Serial.printf("servo %d %.0f us\n", id,
                              actuators::pulse(static_cast<actuators::ServoId>(id)));
            }
            break;
        case '?': printHelp(); break;
        default: break;
    }
}

void pollSerial() {
    static char line[32];
    static size_t length = 0;
    while (Serial.available()) {
        const char c = static_cast<char>(Serial.read());
        if (c == '\r' || c == '\n') {
            if (length > 0) {
                line[length] = '\0';
                handleCommand(line);
                length = 0;
            }
        } else if (length < sizeof(line) - 1) {
            line[length++] = c;
        }
    }
}

void printTelemetry() {
    Serial.printf("%s dist %4d mm guard %d rpm %+6.1f %+6.1f pos %+.2f base %.0f %.1f cm\n",
                  modeName(mode), drive::distanceMm(), drive::guardOn(), drive::rpm(drive::LEFT),
                  drive::rpm(drive::RIGHT), line_follow::position(), line_follow::baseSpeed(),
                  drive::travelledCm());
}

}  // namespace

void setup() {
    Serial.begin(115200);
    pinMode(cfg::STATUS_LED_PIN, OUTPUT);

    // Servos first, so the gun is held at rest as early as possible.
    if (!actuators::begin()) Serial.println("servo setup failed");
    if (!drive::begin()) Serial.println("motor setup failed: check the pin table");
    if (!line_follow::begin()) Serial.println("line sensor setup failed");
    if (!input::begin()) Serial.println("Bluetooth failed to start");

    startWatchdog();
    lastControlMs = millis();
    Serial.println("ready. Pair the DS4: hold SHARE + PS. '?' for serial commands.");
}

void loop() {
    esp_task_wdt_reset();
    windifySrcKitTick();
    pollSerial();

    const uint32_t now = millis();
    if (now - lastControlMs >= cfg::CONTROL_PERIOD_MS) {
        const float dt = (now - lastControlMs) / 1000.0f;
        lastControlMs = now;
        controlStep(now, dt);
        updateLed(now, wasConnected);
    }

    if ((streamRaw || streamTelemetry) && now - lastTelemetryMs >= cfg::TELEMETRY_PERIOD_MS) {
        lastTelemetryMs = now;
        if (streamRaw) line_follow::printRaw();
        if (streamTelemetry) printTelemetry();
    }

    // Yield 1 ms: keeps the loop near 1 kHz (well above the 2 ms line
    // sensor sampling) and lets lower priority tasks on core 1 run.
    delay(1);
}
