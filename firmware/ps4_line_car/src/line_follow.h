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
// the darkest and brightest reading of every ADC eye.
bool startCalibration(uint32_t nowMs);
void cancelCalibration();
Result stepCalibration(uint32_t nowMs, float dtSeconds);

// Follower. start() returns false when the sensor could not be initialized.
bool start(uint32_t nowMs, bool resetOdometry = true);
Result step(uint32_t nowMs, float dtSeconds, bool stopAtFinish = true, bool reverse = false);
const char *stopReason();

float baseSpeed();
void adjustBaseSpeed(float delta);

float position();
uint32_t mask();
void printRaw();

}  // namespace line_follow
