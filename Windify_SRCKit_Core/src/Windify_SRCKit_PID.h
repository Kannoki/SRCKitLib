#pragma once

// Reusable PID controller for Windify SRC Kit.
//
// Plain struct plus free functions so generated Scratch code can declare a
// global instance without pulling in a class hierarchy.

struct WindifySrcKitPid {
    float kp;
    float ki;
    float kd;
    float outputMin;
    float outputMax;
    // Upper bound on the accumulated integral term, in output units.
    float integralLimit;
    // Low-pass factor applied to the derivative term, 0..1. 0 disables
    // filtering, 1 keeps only the newest sample.
    float derivativeSmoothing;
    // Lower bound on the sampling period used to scale the derivative term,
    // in seconds. Guards against a division by zero on the first update.
    float minDtSeconds;

    float integral;
    float lastMeasurement;
    float lastDerivative;
    float lastOutput;
    bool hasHistory;
};

// Prepare a controller for use with the given gains.
void windifySrcKitPidInit(WindifySrcKitPid &pid, float kp, float ki, float kd,
                          float outputMin, float outputMax);

// Clear the accumulated state without touching the gains.
void windifySrcKitPidReset(WindifySrcKitPid &pid);

// Run one control step and return the clamped controller output.
float windifySrcKitPidUpdate(WindifySrcKitPid &pid, float setpoint,
                             float measurement, float dtSeconds);

// Run one control step using an externally measured derivative term instead
// of differentiating the measurement. Use this when a better derivative
// source exists, for example a gyro rate.
float windifySrcKitPidUpdateWithDerivative(WindifySrcKitPid &pid, float setpoint,
                                            float measurement, float derivative,
                                            float dtSeconds);
