#ifndef MOCK_ARDUINO_H
#define MOCK_ARDUINO_H

#include <stdint.h>
#include <stddef.h>
#include <stdio.h>

#ifndef ARDUINO
#define ARDUINO 10808
#endif

typedef uint8_t byte;
typedef bool boolean;

#define LOW 0
#define HIGH 1
#define INPUT 0
#define OUTPUT 1
#define INPUT_PULLUP 2

inline void pinMode(uint8_t, uint8_t) {}
inline void digitalWrite(uint8_t, uint8_t) {}

// Test hooks: the host test drives the eye levels through these globals.
extern int mock_digital_levels[16];
extern int mock_analog_values[16];
extern unsigned long g_mock_millis;

inline int digitalRead(uint8_t pin) {
    return pin < 16 ? mock_digital_levels[pin] : HIGH;
}

inline int analogRead(uint8_t pin) {
    return pin < 16 ? mock_analog_values[pin] : 0;
}

inline unsigned long millis() { return g_mock_millis; }
inline unsigned long micros() { return g_mock_millis * 1000; }
inline void delay(unsigned long ms) { g_mock_millis += ms; }
inline void delayMicroseconds(unsigned int us) { g_mock_millis += us / 1000; }

#endif  // MOCK_ARDUINO_H
