#pragma once

// Minimal Arduino shim for host-side unit tests. Only the APIs used by the
// pure firmware modules under test are implemented.

#include <stdint.h>
#include <stddef.h>
#include <math.h>
#include <cmath>
#include <cstdlib>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#include "host_hal.h"
#include <pico/stdlib.h>

typedef uint8_t byte;
typedef bool boolean;
typedef unsigned int uint;

#define HIGH 1
#define LOW 0
#define INPUT 0
#define OUTPUT 1
#define INPUT_PULLUP 2
#define LED_BUILTIN 25

#define constrain(amt, low, high) ((amt) < (low) ? (low) : ((amt) > (high) ? (high) : (amt)))

template <typename T>
inline T min(T a, T b)
{
    return (a < b) ? a : b;
}

template <typename T>
inline T max(T a, T b)
{
    return (a > b) ? a : b;
}

using std::abs;
using std::round;
using std::fabs;
using std::sqrt;

inline void pinMode(int, int) {}
inline int (*host_digital_read_hook)(int pin) = nullptr;
inline int digitalRead(int pin)
{
    return host_digital_read_hook ? host_digital_read_hook(pin) : HIGH;
}

inline int host_pin_outputs[40] = {};

inline void digitalWrite(int pin, int value)
{
    if (pin >= 0 && pin < 40)
    {
        host_pin_outputs[pin] = value;
    }
}
inline void attachInterrupt(int, void (*)(), int) {}
inline void detachInterrupt(int) {}
inline int digitalPinToInterrupt(int pin) { return pin; }

inline void delay(unsigned long ms)
{
    host_time_us += (uint32_t)ms * 1000u;
}

inline void delayMicroseconds(unsigned int us)
{
    host_time_us += us;
}

inline uint32_t millis()
{
    return host_time_us / 1000u;
}

inline uint32_t micros()
{
    return host_time_us;
}

inline long map(long x, long in_min, long in_max, long out_min, long out_max)
{
    return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}

struct HostSerial
{
    template <typename T>
    void print(const T &) {}
    template <typename T>
    void println(const T &) {}
    void println() {}
};

inline HostSerial Serial;
