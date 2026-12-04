#pragma once

// Host stub of the SRC Kit expander.
//
// The stub keeps the selected mux channel and the state of the driver lines,
// so the host test can check that a scan walks the channels in order and that
// the driver comes up in its safe state.
#include <stdint.h>

extern uint8_t g_mock_mux_channel;
extern uint16_t g_mock_expander_outputs;
extern bool g_mock_expander_ready;

/**
 * Set the reading of the mux for a channel.
 * @param channel Channel of the mux.
 * @param value Reading in ADC counts.
 */
void setMockMuxChannelValue(uint8_t channel, int value);

/**
 * Reading of the channel that is currently selected.
 * @return The reading in ADC counts, or -1 when the channel was never set.
 */
int mockExpanderReadSelectedChannel();

bool windifySrcKitExpanderBegin();
bool windifySrcKitExpanderReady();
bool windifySrcKitExpanderSelectMuxChannel(uint8_t channel);
bool windifySrcKitExpanderSetMotorDirection(int motorIndex, bool forward);
bool windifySrcKitExpanderSetMotorBrake(int motorIndex);
bool windifySrcKitExpanderSetDriverEnabled(bool enabled);
bool windifySrcKitExpanderSafeState();
