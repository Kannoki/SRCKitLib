#pragma once

#include <stdint.h>

// Gun trigger, claw, claw lift and ball holder servos. Every move is
// non-blocking: targets are set from the controller and update() slews the
// pulses once per control step.

namespace actuators {

enum ServoId : uint8_t { Gun = 0, ClawLift = 1, Claw = 2, Holder = 3, Count = 4 };

// Start the four servo outputs at their home pulse. Returns false when a
// servo port could not start.
bool begin();

// Move every servo towards its target. dtSeconds is the control step.
void update(uint32_t nowMs, float dtSeconds);

// Gun: start a shot if the cooldown is over. Returns true when it fired.
bool fire(uint32_t nowMs);
// Gun: abandon a shot and return the trigger to rest.
void safeGun();
bool gunBusy(uint32_t nowMs);

// Claw lift: rate -1..1 of the configured slew rate, 0 holds.
void setClawLiftRate(float rate);
// Claw: rate -1 (close) .. 1 (open), 0 holds.
void nudgeClaw(float rate);
void toggleClaw();
void holderUp();
void holderDown();

// All servos back to their home pulse (gun to rest).
void home();

// Bench tuning: drive a servo straight to a pulse, inside its end stops.
bool setPulse(ServoId id, float pulseUs);
float pulse(ServoId id);

}  // namespace actuators
