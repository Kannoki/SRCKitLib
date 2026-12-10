#pragma once

#include <stdint.h>

// Two-wheel differential drive on the DRV8871s, with slew limiting and the
// HC-SR04 obstacle guard.

namespace drive {

constexpr int LEFT = 0;
constexpr int RIGHT = 1;

// Configure both motors and their encoders. Returns false on a pin problem.
bool begin();

// Arcade drive. throttle and turn are -1..1 (forward and right positive),
// capPercent the duty at full stick.
void arcade(float throttle, float turn, float capPercent, float dtSeconds);

// Direct wheel duty, -100..100 percent, slew limited. Used by line following.
void tank(float leftPercent, float rightPercent, float dtSeconds);
// Wheel directions used by the autonomous line route.
void autonomousTank(float leftPercent, float rightPercent, float dtSeconds);

// Short brake both wheels immediately (no slew).
void brake();

// Forward speed factor 0..1 from the obstacle guard (1 = clear or guard off).
float obstacleFactor();
// Latest distance in mm, -1 when nothing is in range.
int distanceMm();
void setGuard(bool on);
bool guardOn();

float rpm(int side);
float travelledCm();
// Distance one wheel has rolled since the last odometry reset, in cm.
float travelledCm(int side);
// Encoder distance with the autonomous motor direction normalized to forward.
float autonomousTravelledCm(int side);
void resetOdometry();

}  // namespace drive
