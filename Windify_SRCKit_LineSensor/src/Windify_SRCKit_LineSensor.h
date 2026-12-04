#pragma once

#include <Arduino.h>
#include <stdint.h>
#include <Windify_SRCKit_Pins.h>

// Number of TCRT5000 eyes of the SRC Kit line sensor.
constexpr int WINDIFY_SRCKIT_LINE_SENSOR_EYE_COUNT = 5;

// Eye indices, from the outer left eye to the outer right eye.
enum WindifySrcKitLineSensorEye : int {
    WindifySrcKitLineSensorEyeOuterLeft = 0,
    WindifySrcKitLineSensorEyeLeft = 1,
    WindifySrcKitLineSensorEyeCentre = 2,
    WindifySrcKitLineSensorEyeRight = 3,
    WindifySrcKitLineSensorEyeOuterRight = 4,
};

// Weight of each eye when the PID error is built. The outer eyes carry the
// biggest weight so the robot reacts early when it drifts off the line.
constexpr float WINDIFY_SRCKIT_LINE_SENSOR_EYE_WEIGHTS[WINDIFY_SRCKIT_LINE_SENSOR_EYE_COUNT] = {
    -2.0f, -1.0f, 0.0f, 1.0f, 2.0f};

// Wiring and behaviour of the line sensor.
//
// The SRC Kit reads the five eyes in analog mode only. Every eye sits behind
// a CD74HC4051 8:1 analog multiplexer, and only the common output of the
// mux reaches the ESP32, on an ADC1 pin. The three select lines of the mux
// are driven by the MCP23017 expander on the I2C bus, so a scan cycle is:
//
//   select the channel, wait for the mux to settle, read the ADC, move on.
//
// There is no digital mode: the board of the SRC Kit has no per-eye digital
// output, so a digital mode would never see a line.
struct WindifySrcKitLineSensorConfig {
    // ADC1 pin that carries the common output of the mux.
    int adcPin = WindifySrcKitPins::LineSensorMuxCommon;

    // Number of channels of the mux that carry an eye. The SRC Kit uses five
    // of the eight channels of the CD74HC4051.
    int channelCount = WINDIFY_SRCKIT_LINE_SENSOR_EYE_COUNT;

    // Time the mux needs to settle after a channel change, in microseconds.
    // The bench fills in the measured value; the default is the value the
    // datasheet of the CD74HC4051 suggests.
    uint32_t settleMicros = 60;

    // Distance between the eyes and the ground, in millimetres. The TCRT5000
    // has its peak operating distance at 2.5 mm and stays usable from 0.2 mm
    // to 15 mm, so only that range is accepted.
    //
    // The distance is what the calibration is derived from: the library turns
    // it into the detection threshold, following the collector current curve
    // of the datasheet.
    float calibrationDistanceMm = 2.5f;

    // Set to true when the eye reads high while it sees the line.
    bool inverted = false;

    // Sampling period of the eye scan, in milliseconds.
    unsigned long sampleIntervalMillis = 2;
};

// Prepare the line sensor.
//
// Returns false when the wiring is unusable: the mux common is not assigned,
// the channel count is out of range, or the calibration distance is outside
// the range of the TCRT5000.
bool windifySrcKitLineSensorBegin(const WindifySrcKitLineSensorConfig &config);

// Prepare the line sensor with the default wiring of the SRC Kit schematic
// and the given calibration distance in millimetres.
bool windifySrcKitLineSensorBegin(float calibrationDistanceMm);

// Prepare the line sensor with the default wiring of the SRC Kit schematic,
// the given calibration distance in millimetres and the settle time of the
// mux in microseconds.
//
// The settle time is the delay between the change of the mux channel and the
// read of the ADC. A value that is too small reads a channel that has not
// settled yet.
bool windifySrcKitLineSensorBegin(float calibrationDistanceMm, uint32_t settleMicros);

// Change the calibration distance and recompute the detection threshold.
// Returns false when the distance is outside the range of the TCRT5000.
bool windifySrcKitLineSensorSetCalibrationDistance(float distanceMm);

// Calibration distance currently in use, in millimetres.
float windifySrcKitLineSensorCalibrationDistance();

// Detection threshold, in ADC counts. A reading below the threshold means the
// eye sees the line.
int windifySrcKitLineSensorThreshold();

// Override the detection threshold with a measured value.
void windifySrcKitLineSensorSetThreshold(int counts);

// State of a single eye: true when the eye sees the line.
bool windifySrcKitLineSensorReadEye(int index);

// Raw reading of a single eye, in ADC counts, taken during the last scan
// cycle. Returns 0 when the sensor is not ready.
int windifySrcKitLineSensorReadRaw(int index);

// Bit mask of the five eyes. Bit n is set when eye n sees the line, so the
// centre eye alone reads 0b00100.
uint32_t windifySrcKitLineSensorMask();

// Number of eyes that currently see the line.
int windifySrcKitLineSensorActiveCount();

// PID error of the line sensor.
//
// The eyes that see the line are summed with their weight, so a line under
// the centre eye gives 0, a line under the left eye gives -1 and a line under
// the outer left eye gives -2. A line that drifts to the right gives a
// positive error.
float windifySrcKitLineSensorError();

// PID error of the line sensor, normalised by the number of eyes that see the
// line, so the result always stays inside -2 .. 2.
float windifySrcKitLineSensorErrorNormalized();

// True when no eye sees the line. The last error is kept while the line is
// lost so a PID controller keeps driving in the last known direction.
bool windifySrcKitLineSensorLineLost();

// True when the sensor was started successfully.
bool windifySrcKitLineSensorReady();

// Number of scan cycles the sensor has completed since it was started. The
// bench uses it to measure the cycle time of a scan.
unsigned long windifySrcKitLineSensorScanCount();

// Time the last scan cycle took, in microseconds.
unsigned long windifySrcKitLineSensorLastScanMicros();
