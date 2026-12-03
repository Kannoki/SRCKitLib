#include "Windify_SRCKit_PID.h"

namespace {

float clampValue(float value, float low, float high) {
    if (value < low) return low;
    if (value > high) return high;
    return value;
}

// Shared control step. `derivative` is either measured from the measurement
// signal or supplied by the caller.
float step(WindifySrcKitPid &pid, float setpoint, float measurement,
           float derivative, bool useExternalDerivative, float dtSeconds) {
    if (dtSeconds < pid.minDtSeconds) dtSeconds = pid.minDtSeconds;

    const float error = setpoint - measurement;

    if (!useExternalDerivative) {
        // Derivative on measurement instead of on error: a step in the
        // setpoint then produces no derivative kick.
        derivative = 0.0f;
        if (pid.hasHistory) {
            derivative = -(measurement - pid.lastMeasurement) / dtSeconds;
            if (pid.derivativeSmoothing > 0.0f) {
                const float smoothing = clampValue(pid.derivativeSmoothing, 0.0f, 1.0f);
                derivative = pid.lastDerivative + smoothing * (derivative - pid.lastDerivative);
            }
        }
    }
    pid.lastDerivative = derivative;

    // Conditional integration: stop winding up when the output is already
    // saturated in the direction the error would push it.
    const float candidate = pid.integral + error * dtSeconds;
    const float proportional = pid.kp * error;
    const float unclamped = proportional + pid.ki * candidate + pid.kd * derivative;
    const bool saturatedHigh = unclamped > pid.outputMax && error > 0.0f;
    const bool saturatedLow = unclamped < pid.outputMin && error < 0.0f;
    if (!saturatedHigh && !saturatedLow) {
        pid.integral = candidate;
    }
    if (pid.integralLimit > 0.0f) {
        pid.integral = clampValue(pid.integral, -pid.integralLimit, pid.integralLimit);
    }

    const float output = proportional + pid.ki * pid.integral + pid.kd * derivative;
    const float clamped = clampValue(output, pid.outputMin, pid.outputMax);

    pid.lastMeasurement = measurement;
    pid.lastOutput = clamped;
    pid.hasHistory = true;
    return clamped;
}

}  // namespace

void windifySrcKitPidInit(WindifySrcKitPid &pid, float kp, float ki, float kd,
                          float outputMin, float outputMax) {
    pid.kp = kp;
    pid.ki = ki;
    pid.kd = kd;
    pid.outputMin = outputMin;
    pid.outputMax = outputMax;
    pid.integralLimit = 0.0f;
    pid.derivativeSmoothing = 0.0f;
    pid.minDtSeconds = 0.001f;
    windifySrcKitPidReset(pid);
}

void windifySrcKitPidReset(WindifySrcKitPid &pid) {
    pid.integral = 0.0f;
    pid.lastMeasurement = 0.0f;
    pid.lastDerivative = 0.0f;
    pid.lastOutput = 0.0f;
    pid.hasHistory = false;
}

float windifySrcKitPidUpdate(WindifySrcKitPid &pid, float setpoint,
                             float measurement, float dtSeconds) {
    return step(pid, setpoint, measurement, 0.0f, false, dtSeconds);
}

float windifySrcKitPidUpdateWithDerivative(WindifySrcKitPid &pid, float setpoint,
                                            float measurement, float derivative,
                                            float dtSeconds) {
    return step(pid, setpoint, measurement, derivative, true, dtSeconds);
}
