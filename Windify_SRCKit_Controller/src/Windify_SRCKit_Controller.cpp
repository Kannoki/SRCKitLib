#include "Windify_SRCKit_Controller.h"
#include <SPI.h>
#include <Windify_SRCKit_Core.h>

namespace {
using namespace WindifySrcKitPins;
constexpr unsigned long PollInterval = 16;
constexpr unsigned long RetryInterval = 1000;
constexpr WindifySrcKitControllerState Neutral = {false, 0, 0, 128, 128, 128, 128};
SPIClass controllerSpi(FSPI);
WindifySrcKitControllerState state = Neutral;
int axes[4] = {};
int accelerationSteps = 1;
bool started = false;
bool analogMode = false;
bool automaticMode = false;
bool dispatching = false;
uint16_t pendingButtons = 0;
uint16_t dispatchButtons = 0;
unsigned long lastPoll = 0;
unsigned long lastConfig = 0;
void (*buttonHandler)() = nullptr;

void exchange(const uint8_t* command, size_t length, uint8_t* reply = nullptr) {
    controllerSpi.beginTransaction(SPISettings(125000, LSBFIRST, SPI_MODE3));
    digitalWrite(ControllerAttention, LOW);
    delayMicroseconds(16);
    for (size_t i = 0; i < length; ++i) {
        const uint8_t received = controllerSpi.transfer(command[i]);
        if (reply) reply[i] = received;
        delayMicroseconds(16);
    }
    digitalWrite(ControllerAttention, HIGH);
    controllerSpi.endTransaction();
    delayMicroseconds(100);
}

void configureAnalog() {
    const uint8_t enter[] = {1, 0x43, 0, 1, 0};
    const uint8_t mode[] = {1, 0x44, 0, 1, 3, 0, 0, 0, 0};
    const uint8_t exit[] = {1, 0x43, 0, 0, 0x5A, 0x5A, 0x5A, 0x5A, 0x5A};
    exchange(enter, sizeof(enter));
    exchange(mode, sizeof(mode));
    exchange(exit, sizeof(exit));
}

int normalize(uint8_t raw) {
    const int delta = static_cast<int>(raw) - 128;
    if (abs(delta) <= 8) return 0;
    return delta * 100 / (delta < 0 ? 128 : 127);
}

void pollController() {
    const unsigned long now = millis();
    if (now - lastPoll < PollInterval) return;
    lastPoll = now;
    if (!analogMode && now - lastConfig >= RetryInterval) {
        lastConfig = now;
        configureAnalog();
    }
    const uint8_t request[9] = {1, 0x42, 0};
    uint8_t reply[9];
    exchange(request, sizeof(request), reply);
    analogMode = reply[1] == 0x73 || reply[1] == 0x79;
    if (reply[2] != 0x5A || (!analogMode && reply[1] != 0x41)) {
        analogMode = false;
        state = Neutral;
        pendingButtons = 0;
        for (auto& axis : axes) axis = 0;
        return;
    }
    const uint16_t buttons = static_cast<uint16_t>(~(reply[3] | (reply[4] << 8)));
    const uint16_t pressed = state.connected ? static_cast<uint16_t>(buttons & ~state.buttons) : 0;
    state = {true, buttons, pressed,
             analogMode ? reply[7] : uint8_t{128}, analogMode ? reply[8] : uint8_t{128},
             analogMode ? reply[5] : uint8_t{128}, analogMode ? reply[6] : uint8_t{128}};
    const int targets[] = {normalize(state.leftX), -normalize(state.leftY),
                           normalize(state.rightX), -normalize(state.rightY)};
    const int step = (200 + accelerationSteps - 1) / accelerationSteps;
    for (size_t i = 0; i < 4; ++i) {
        axes[i] += constrain(targets[i] - axes[i], -step, step);
    }
    if (!automaticMode) pendingButtons |= pressed;
    if (pendingButtons && buttonHandler && !dispatching) {
        dispatchButtons = pendingButtons;
        pendingButtons = 0;
        dispatching = true;
        buttonHandler();
        dispatching = false;
    }
}
}

bool windifySrcKitControllerBegin() {
    if (started) return true;
    const int pins[] = {ControllerClock, ControllerCommand, ControllerData, ControllerAttention};
    for (size_t i = 0; i < 4; ++i) {
        if (pins[i] == Unassigned) return false;
        for (size_t j = 0; j < i; ++j) {
            if (pins[i] == pins[j]) return false;
        }
    }
    pinMode(ControllerAttention, OUTPUT);
    digitalWrite(ControllerAttention, HIGH);
    controllerSpi.begin(ControllerClock, ControllerData, ControllerCommand, ControllerAttention);
    lastConfig = millis() - RetryInterval;
    lastPoll = millis() - PollInterval;
    windifySrcKitSetInputPoll(pollController);
    started = true;
    return true;
}

void windifySrcKitControllerSetAccelerationSteps(int steps) {
    accelerationSteps = constrain(steps, 1, 200);
}

void windifySrcKitControllerSetAutomatic(bool automatic) {
    automaticMode = automatic;
    if (automatic) pendingButtons = 0;
}

void windifySrcKitControllerSetHandler(void (*handler)()) {
    buttonHandler = handler;
}

const WindifySrcKitControllerState& windifySrcKitControllerState() { return state; }
bool windifySrcKitControllerHeld(uint16_t button) { return (state.buttons & button) != 0; }
bool windifySrcKitControllerPressed(uint16_t button) {
    return ((dispatching ? dispatchButtons : state.pressed) & button) != 0;
}

int windifySrcKitControllerAxis(bool right, bool vertical, int sign) {
    const int axis = axes[(right ? 2 : 0) + (vertical ? 1 : 0)];
    return max(0, axis * sign);
}
