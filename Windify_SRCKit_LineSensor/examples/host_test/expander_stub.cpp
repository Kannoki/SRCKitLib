#include "Windify_SRCKit_Expander.h"

uint8_t g_mock_mux_channel = 0;
uint16_t g_mock_expander_outputs = 0;
bool g_mock_expander_ready = true;

// The reading of every channel of the mux. A reading of -1 means the channel
// was never set, which counts as a fault.
static int g_mock_mux_values[8] = {-1, -1, -1, -1, -1, -1, -1, -1};

void setMockMuxChannelValue(uint8_t channel, int value) {
    if (channel < 8) g_mock_mux_values[channel] = value;
}

bool windifySrcKitExpanderBegin() {
    if (!g_mock_expander_ready) return false;
    // The safe state: every output LOW.
    g_mock_expander_outputs = 0;
    g_mock_mux_channel = 0;
    return true;
}

bool windifySrcKitExpanderReady() {
    return g_mock_expander_ready;
}

bool windifySrcKitExpanderSelectMuxChannel(uint8_t channel) {
    if (!g_mock_expander_ready) return false;
    if (channel > 7) return false;
    g_mock_mux_channel = channel;
    return true;
}

bool windifySrcKitExpanderSetMotorDirection(int motorIndex, bool forward) {
    if (!g_mock_expander_ready) return false;
    if (motorIndex < 0 || motorIndex >= 2) return false;
    const uint16_t in1 = static_cast<uint16_t>(1UL << (3 + motorIndex * 2));
    const uint16_t in2 = static_cast<uint16_t>(1UL << (4 + motorIndex * 2));
    if (forward) {
        g_mock_expander_outputs = static_cast<uint16_t>((g_mock_expander_outputs | in1) & ~in2);
    } else {
        g_mock_expander_outputs = static_cast<uint16_t>((g_mock_expander_outputs & ~in1) | in2);
    }
    return true;
}

bool windifySrcKitExpanderSetMotorBrake(int motorIndex) {
    if (!g_mock_expander_ready) return false;
    if (motorIndex < 0 || motorIndex >= 2) return false;
    const uint16_t in1 = static_cast<uint16_t>(1UL << (3 + motorIndex * 2));
    const uint16_t in2 = static_cast<uint16_t>(1UL << (4 + motorIndex * 2));
    g_mock_expander_outputs = static_cast<uint16_t>(g_mock_expander_outputs | in1 | in2);
    return true;
}

bool windifySrcKitExpanderSetDriverEnabled(bool enabled) {
    if (!g_mock_expander_ready) return false;
    const uint16_t bit = 1UL << 7;
    if (enabled) {
        g_mock_expander_outputs = static_cast<uint16_t>(g_mock_expander_outputs | bit);
    } else {
        g_mock_expander_outputs = static_cast<uint16_t>(g_mock_expander_outputs & ~bit);
    }
    return true;
}

bool windifySrcKitExpanderSafeState() {
    if (!g_mock_expander_ready) return false;
    g_mock_expander_outputs = 0;
    g_mock_mux_channel = 0;
    return true;
}

// The stub reads the value of the selected channel, so the scan of the line
// sensor picks it up.
int mockExpanderReadSelectedChannel() {
    return g_mock_mux_values[g_mock_mux_channel];
}
