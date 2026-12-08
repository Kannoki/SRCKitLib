#pragma once

// Bluefruit LE Connect remote control over the Nordic UART Service.
//
// The app connects to the car, and:
//   - Controller > Control Pad sends button packets "!B<n><p><crc>", where n
//     is '1'..'4' for the numbered buttons and '5'..'8' for up, down, left
//     and right, and p is '1' on press and '0' on release.
//   - UART sends plain text, read here one character at a time.
//
// The BLE stack calls back from its own task, so incoming writes are queued
// and handed to the main loop through poll(). Nothing here touches a motor.

#include <Arduino.h>

namespace bluefruit {

enum class Button : uint8_t {
    One = 1,
    Two = 2,
    Three = 3,
    Four = 4,
    Up = 5,
    Down = 6,
    Left = 7,
    Right = 8,
};

struct Event {
    enum class Type : uint8_t { Button, Text, Connected, Disconnected } type;
    Button button;  // Type::Button
    bool pressed;   // Type::Button
    char text;      // Type::Text
};

// Start advertising under the given name.
void begin(const char *name);

// True while the app is connected.
bool connected();

// Take the next event, if any. Call from the main loop.
bool poll(Event &event);

// Send text to the UART screen of the app. Dropped while disconnected.
void print(const char *text);

}  // namespace bluefruit
