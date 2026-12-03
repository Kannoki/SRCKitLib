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

// Reading mode of the eyes.
enum WindifySrcKitLineSensorMode : int {
    // The board drives a digital level per eye. The level is HIGH while the
    // eye sees the line, which is the wiring of the SRC Kit line sensor.
    WindifySrcKitLineSensorModeDigital = 0,
    // The board drives the raw phototransistor voltage of every eye. The
    // library compares the reading against the threshold derived from the
    // calibration distance, so the distance parameter has a direct effect.
    // The eyes then have to sit on the ADC pins of the board, GPIO32 to
    // GPIO39 on the ESP32-S3.
    WindifySrcKitLineSensorModeAnalog = 1,
};

// Weight of each eye when the PID error is built. The outer eyes carry the
// biggest weight so the robot reacts early when it drifts off the line.
constexpr float WINDIFY_SRCKIT_LINE_SENSOR_EYE_WEIGHTS[WINDIFY_SRCKIT_LINE_SENSOR_EYE_COUNT] = {
    -2.0f, -1.0f, 0.0f, 1.0f, 2.0f};

// Wiring and behaviour of the line sensor.
struct WindifySrcKitLineSensorConfig {
    // Digital input of every eye, from the outer left eye to the outer right
    // eye. WindifySrcKitPins::Unassigned (-1) when an eye is not wired.
    int eyePins[WINDIFY_SRCKIT_LINE_SENSOR_EYE_COUNT] = {
        WindifySrcKitPins::LineSensorEye0,
        WindifySrcKitPins::LineSensorEye1,
        WindifySrcKitPins::LineSensorEye2,
        WindifySrcKitPins::LineSensorEye3,
        WindifySrcKitPins::LineSensorEye4,
    };

    // Distance between the eyes and the ground, in millimetres. The TCRT5000
    // has its peak operating distance at 2.5 mm and stays usable from 0.2 mm
    // to 15 mm, so only that range is accepted.
    //
    // The distance is what the calibration is derived from: the library turns
    // it into the detection threshold of the analog mode, following the
    // collector current curve of the datasheet. In digital mode the board has
    // its own comparator, so the distance is only validated and kept for the
    // threshold that the analog mode would use.
    float calibrationDistanceMm = 2.5f;

    // Reading mode of the eyes.
    WindifySrcKitLineSensorMode mode = WindifySrcKitLineSensorModeDigital;

    // Set to true when the board drives LOW while the eye sees the line.
    bool inverted = false;

    // Sampling period of the eye poll, in milliseconds.
    unsigned long sampleIntervalMillis = 2;
};

// Prepare the line sensor.
//
// Returns false when the wiring is unusable: an eye pin is not assigned, two
// eyes share a pin, or the calibration distance is outside the range of the
// TCRT5000.
bool windifySrcKitLineSensorBegin(const WindifySrcKitLineSensorConfig &config);

// Prepare the line sensor with the default wiring of the SRC Kit schematic
// and the given calibration distance in millimetres.
bool windifySrcKitLineSensorBegin(float calibrationDistanceMm);

// Change the calibration distance and recompute the detection threshold.
// Returns false when the distance is outside the range of the TCRT5000.
bool windifySrcKitLineSensorSetCalibrationDistance(float distanceMm);

// Calibration distance currently in use, in millimetres.
float windifySrcKitLineSensorCalibrationDistance();

// Detection threshold of the analog mode, in ADC counts.
int windifySrcKitLineSensorThreshold();

// Override the detection threshold of the analog mode with a measured value.
void windifySrcKitLineSensorSetThreshold(int counts);

// State of a single eye: true when the eye sees the line.
bool windifySrcKitLineSensorReadEye(int index);

// Raw reading of a single eye, in ADC counts. Returns 0 in digital mode.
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
