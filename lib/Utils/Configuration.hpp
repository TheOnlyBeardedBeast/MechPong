#pragma once

#include <Arduino.h>
#include "PongGeometry.h"

// Compile-time configuration that cannot be changed while the firmware runs.
//
// Runtime-tunable game and motion settings live in PongConfig
// (lib/Utils/PongConfig.hpp) so a host computer can later update them over a
// serial link. Geometry defaults are shared with the Wokwi display chip via
// PongGeometry.h; the angle/trig table layout below stays compile-time because
// the lookup tables are sized and indexed from these constants.

constexpr uint8_t MICRO_STEP = PONG_MICRO_STEP;

// Target movement, in microsteps, for each accepted paddle encoder pulse.
constexpr long PADDLE_ENCODER_INCREMENT = 2;

// Optional USB serial startup trace for diagnosing bring-up hangs. Build the
// pico2_trace environment and open the USB serial monitor at 115200 baud.
#ifndef PONG_STARTUP_TRACE
#define PONG_STARTUP_TRACE 0
#endif
#if PONG_STARTUP_TRACE
#define PONG_TRACE(message)                  \
    do                                       \
    {                                        \
        Serial.print("[pong] ");             \
        Serial.println(message);             \
        Serial.flush();                      \
    } while (0)
#else
#define PONG_TRACE(message) \
    do                      \
    {                       \
    } while (0)
#endif

// Shared stepper driver enable output (all DM542T ENA inputs are driven from
// this one GPIO). Active-low by default; set STEPPER_ENABLE_ACTIVE_HIGH to
// true if the carrier board enables the drivers with a logic high level.
constexpr uint8_t STEPPER_ENABLE_PIN = 6;
constexpr bool STEPPER_ENABLE_ACTIVE_HIGH = false;

// Live telemetry stream over Serial1 (UART0, GP16 TX / GP17 RX).
//
// Toggle this single switch to compile in and start streaming ball and paddle
// position frames to the Luckfox. It is disabled by default because Serial1 is
// currently shared with the WAV Trigger and Alfa-Zeta score displays at
// 57600 baud; enabling it reconfigures Serial1 to TELEMETRY_BAUD and mixes
// binary frames into that bus. Enable it once those peripherals move to the
// secondary Pico.
#ifndef TELEMETRY_ENABLED
#define TELEMETRY_ENABLED 0
#endif
constexpr uint32_t TELEMETRY_BAUD = 921600;
constexpr uint16_t TELEMETRY_RATE_HZ = 30;
constexpr uint8_t TELEMETRY_TX_PIN = 16;
constexpr uint8_t TELEMETRY_RX_PIN = 17;

// Game lighting strip: a 167-LED WS2812B strip driven from GPIO 7 through
// FastLED (PIO1, since the four stepper state machines claim all of PIO0).
// Toggle PONG_LIGHTING_ENABLED to compile the lighting out; the Wokwi build
// disables it because the simulator has no WS2812 PIO peripheral.
#ifndef PONG_LIGHTING_ENABLED
#define PONG_LIGHTING_ENABLED 1
#endif
constexpr uint8_t LIGHTING_LED_PIN = 7;
constexpr uint16_t LIGHTING_LED_COUNT = 167;
// Software brightness cap (~50%) and FastLED power limiter for the strip.
constexpr uint8_t LIGHTING_BRIGHTNESS = 255;
constexpr uint8_t LIGHTING_MAX_POWER_VOLTS = 5;
constexpr uint32_t LIGHTING_MAX_POWER_MILLIAMPS = 5000;

// Angle configuration (kept compile-time for the trig lookup tables).
constexpr float DEG_RAD = M_PI / 180.0f;
constexpr uint8_t ANGLE_STEP = 5;
constexpr uint8_t MIN_ANGLE_MUL = 6;
constexpr uint8_t MIN_ANGLE = MIN_ANGLE_MUL * ANGLE_STEP;
constexpr uint8_t MAX_ANGLE_MUL = 30;
constexpr uint8_t MAX_ANGLE = MAX_ANGLE_MUL * ANGLE_STEP;
constexpr uint8_t ANGLE_COUNT = MAX_ANGLE_MUL + 1 - MIN_ANGLE_MUL;
