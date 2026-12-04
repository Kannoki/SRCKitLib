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

// The attenuation of the ADC, as the ESP32 core names it.
#define ADC_11db 3

inline void pinMode(uint8_t, uint8_t) {}
inline void digitalWrite(uint8_t, uint8_t) {}

// Test hooks: the host test drives the sensor through these globals.
extern int mock_analog_values[16];
extern unsigned long g_mock_millis;
extern unsigned long g_mock_micros;

// The reading the ADC returns for a pin that the test does not drive
// directly. The mux of the line sensor is read through this hook.
extern int (*g_mock_analog_hook)(uint8_t pin);

inline int digitalRead(uint8_t pin) {
    return pin < 16 ? mock_analog_values[pin] : HIGH;
}

inline int analogRead(uint8_t pin) {
    if (g_mock_analog_hook) return g_mock_analog_hook(pin);
    return pin < 16 ? mock_analog_values[pin] : 0;
}

inline void analogReadResolution(int) {}
inline void analogSetPinAttenuation(uint8_t, int) {}

inline unsigned long millis() { return g_mock_millis; }
inline unsigned long micros() { return g_mock_micros; }

// The mock clock runs on microseconds, so a sub-millisecond delay is still
// visible to the code under test.
inline void delay(unsigned long ms) {
    g_mock_micros += ms * 1000UL;
    g_mock_millis += ms;
}
inline void delayMicroseconds(unsigned int us) {
    g_mock_micros += us;
    g_mock_millis += us / 1000UL;
}

#endif  // MOCK_ARDUINO_H
