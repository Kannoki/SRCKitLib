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
// The five eyes are read in analog mode, in one of two wirings:
//
// - Direct (default): every eye has its own ADC1 pin, listed in eyePins from
//   the outer left eye to the outer right eye. This is how a stand-alone
//   5-channel TCRT5000 module wires its A1..A5 outputs to the ESP32.
// - Mux (legacy): every eye sits behind a CD74HC4051 8:1 analog multiplexer
//   whose common output reaches one ADC1 pin, and the MCP23017 expander
//   drives the select lines. A scan cycle selects the channel, waits for the
//   mux to settle and reads the ADC. Pick this wiring by assigning adcPin.
//
// Only ADC1 pins (GPIO32..39) may be used: ADC2 is blocked while Wi-Fi or
// Bluetooth is running.
struct WindifySrcKitLineSensorConfig {
    // ADC1 pin that carries the common output of the mux. Leave it at
    // Unassigned to read every eye from its own pin.
    int adcPin = WindifySrcKitPins::LineSensorMuxCommon;

    // ADC1 pin of every eye in direct wiring, outer left first.
    int eyePins[WINDIFY_SRCKIT_LINE_SENSOR_EYE_COUNT] = {
        WindifySrcKitPins::LineSensorEye1, WindifySrcKitPins::LineSensorEye2,
        WindifySrcKitPins::LineSensorEye3, WindifySrcKitPins::LineSensorEye4,
        WindifySrcKitPins::LineSensorEye5};

    // Number of eyes that are read. In mux wiring this is the number of
    // channels of the CD74HC4051 that carry an eye.
    int channelCount = WINDIFY_SRCKIT_LINE_SENSOR_EYE_COUNT;

    // Time the mux needs to settle after a channel change, in microseconds.
    // Unused in direct wiring.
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

    // Set to true when the eye reads high while it sees the line. Most
    // stand-alone TCRT5000 modules read high over black. A calibration
    // detects the polarity by itself and overrides this value.
    bool inverted = false;

    // Sampling period of the eye scan, in milliseconds.
    unsigned long sampleIntervalMillis = 2;
};

// Prepare the line sensor.
//
// Returns false when the wiring is unusable: no eye pin (direct) or mux
// common (mux) is assigned, the channel count is out of range, or the
// calibration distance is outside the range of the TCRT5000.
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

// Detection threshold of the outer left eye, in ADC counts. A reading below
// the threshold means the eye sees the line (above, when inverted).
int windifySrcKitLineSensorThreshold();

// Detection threshold of one eye, in ADC counts, or 0 for a bad index.
int windifySrcKitLineSensorEyeThreshold(int index);

// Override the detection threshold of every eye with a measured value. This
// drops a previous calibration.
void windifySrcKitLineSensorSetThreshold(int counts);

// ---------------------------------------------------------------------------
// Calibration
// ---------------------------------------------------------------------------
//
// The TCRT5000 eyes differ from each other and from the distance model, so a
// calibration over the real track gives far better thresholds:
//
//   1. Place the robot with the centre eye over the line and the outer eyes
//      over the ground.
//   2. Call windifySrcKitLineSensorCalibrationBegin().
//   3. Sweep every eye across the line and the ground for a second or two,
//      for example by spinning the robot in place, while the SRC Kit tick
//      keeps running (windifySrcKitDelay or windifySrcKitTick).
//   4. Call windifySrcKitLineSensorCalibrationEnd().
//
// Every eye then gets its own threshold halfway between the darkest and the
// brightest reading it saw, and the polarity is taken from the reading of the
// centre eye at step 2.

// Start a calibration: clear the minimum and maximum of every eye and record
// the polarity reference from the centre eye.
void windifySrcKitLineSensorCalibrationBegin();

// Finish the calibration. Returns false, and keeps the previous thresholds,
// when an eye saw less contrast than minContrastCounts between the line and
// the ground.
bool windifySrcKitLineSensorCalibrationEnd(int minContrastCounts = 300);

// True when a calibration finished successfully since the last begin.
bool windifySrcKitLineSensorCalibrated();

// True while a calibration is running.
bool windifySrcKitLineSensorCalibrating();

// Lowest and highest reading of an eye seen by the last calibration.
int windifySrcKitLineSensorCalibrationMin(int index);
int windifySrcKitLineSensorCalibrationMax(int index);

// True when the line reads high, after calibration or from the config.
bool windifySrcKitLineSensorInverted();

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

// Analog position of the line, -2 (outer left eye) .. 2 (outer right eye).
//
// After a calibration every eye is turned into a darkness of 0 (ground) .. 1
// (line) and the position is the weighted average of the darkness, so it
// moves smoothly between the eyes instead of in steps. Without calibration it
// falls back to windifySrcKitLineSensorErrorNormalized(). While the line is
// lost the last position is kept.
float windifySrcKitLineSensorPosition();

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
