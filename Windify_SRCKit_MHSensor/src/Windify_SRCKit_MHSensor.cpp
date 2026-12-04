#include "Windify_SRCKit_MHSensor.h"

#include <Windify_SRCKit_Core.h>

namespace {
using namespace WindifySrcKitPins;

constexpr uint32_t TriggerIntervalUs = 65000;
constexpr uint32_t EchoTimeoutUs = 26000;
constexpr uint32_t MinEchoUs = 2 * 58;
constexpr uint32_t MaxEchoUs = 400 * 58;

enum class EchoState { Idle, WaitingForRise, WaitingForFall, Complete };
portMUX_TYPE echoLock = portMUX_INITIALIZER_UNLOCKED;
EchoState echoState = EchoState::Idle;
uint32_t lastTriggerUs = 0;
uint32_t echoRiseUs = 0;
uint32_t echoWidthUs = 0;
int distanceMm = -1;
bool started = false;

void ARDUINO_ISR_ATTR captureEcho() {
    const uint32_t now = micros();
    const bool high = digitalRead(HcSr04Echo) == HIGH;
    portENTER_CRITICAL_ISR(&echoLock);
    if (now - lastTriggerUs < EchoTimeoutUs) {
        if (high && echoState == EchoState::WaitingForRise) {
            echoRiseUs = now;
            echoState = EchoState::WaitingForFall;
        } else if (!high && echoState == EchoState::WaitingForFall) {
            echoWidthUs = now - echoRiseUs;
            echoState = EchoState::Complete;
        }
    }
    portEXIT_CRITICAL_ISR(&echoLock);
}

void pollDistance() {
    portENTER_CRITICAL(&echoLock);
    const uint32_t now = micros();
    const uint32_t elapsed = now - lastTriggerUs;
    if (echoState == EchoState::Complete) {
        distanceMm = echoWidthUs >= MinEchoUs && echoWidthUs <= MaxEchoUs
            ? static_cast<int>((echoWidthUs * 10 + 29) / 58)
            : -1;
        echoState = EchoState::Idle;
    } else if (echoState != EchoState::Idle && elapsed >= EchoTimeoutUs) {
        distanceMm = -1;
        echoState = EchoState::Idle;
    }
    const bool trigger = elapsed >= TriggerIntervalUs;
    if (trigger) {
        lastTriggerUs = now;
        echoState = EchoState::WaitingForRise;
    }
    portEXIT_CRITICAL(&echoLock);

    if (trigger) {
        digitalWrite(HcSr04Trig, HIGH);
        delayMicroseconds(10);
        digitalWrite(HcSr04Trig, LOW);
    }
}
}  // namespace

void windifySrcKitHcSr04Begin() {
    if (started) return;
    pinMode(HcSr04Trig, OUTPUT);
    digitalWrite(HcSr04Trig, LOW);
    pinMode(HcSr04Echo, INPUT);
    lastTriggerUs = static_cast<uint32_t>(micros()) - TriggerIntervalUs;
    attachInterrupt(HcSr04Echo, captureEcho, CHANGE);
    started = true;
    windifySrcKitAddInputPoll(pollDistance);
    pollDistance();
}

int windifySrcKitHcSr04DistanceMm() {
    if (started) pollDistance();
    return distanceMm;
}
