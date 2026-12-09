#pragma once

#include <stdint.h>

// Line sensor calibration and the PID line follower. Both run as
// non-blocking state machines driven from the control step.

namespace line_follow {

enum class Result : uint8_t {
    Running,    // Still busy, call step() again next control period.
    Done,       // Calibration finished, or the follower reached the finish bar.
    Failed,     // Calibration saw too little contrast, or the line was lost.
};

bool begin();

// Calibration: spin in place right, left, right while the sensor records
// the darkest and brightest reading of every eye.
void startCalibration(uint32_t nowMs);
Result stepCalibration(uint32_t nowMs, float dtSeconds);
bool calibrated();

// Follower. start() returns false when the sensor is not calibrated.
bool start(uint32_t nowMs);
Result step(uint32_t nowMs, float dtSeconds);
const char *stopReason();

float baseSpeed();
void adjustBaseSpeed(float delta);

float position();
void printRaw();

}  // namespace line_follow
