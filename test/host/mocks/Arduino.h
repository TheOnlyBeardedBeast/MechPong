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
#define CHANGE 1
#define FALLING 2
#define RISING 3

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

struct HostSerial1
{
    uint8_t data[256] = {};
    size_t length = 0;
    int txPin = -1;
    int rxPin = -1;
    unsigned long baud = 0;

    void reset()
    {
        length = 0;
    }

    bool setTX(int pin)
    {
        txPin = pin;
        return true;
    }

    bool setRX(int pin)
    {
        rxPin = pin;
        return true;
    }

    void begin(unsigned long value)
    {
        baud = value;
    }

    int availableForWrite() const
    {
        return (int)(sizeof(data) - length);
    }

    int available() const
    {
        return 0;
    }

    int read()
    {
        return -1;
    }

    size_t write(uint8_t value)
    {
        if (length < sizeof(data))
        {
            data[length++] = value;
            return 1;
        }
        return 0;
    }

    size_t write(const uint8_t *buffer, size_t len)
    {
        size_t written = 0;
        while (written < len && length < sizeof(data))
        {
            data[length++] = buffer[written++];
        }
        return written;
    }

    size_t write(const char *buffer, size_t len)
    {
        return write((const uint8_t *)buffer, len);
    }
};

inline HostSerial1 Serial1;
inline HostSerial1 Serial2;
