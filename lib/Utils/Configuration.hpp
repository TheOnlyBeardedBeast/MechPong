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

// Shared stepper driver enable output (all DM542T ENA inputs are driven from
// this one GPIO). Active-low by default; set STEPPER_ENABLE_ACTIVE_HIGH to
// true if the carrier board enables the drivers with a logic high level.
constexpr uint8_t STEPPER_ENABLE_PIN = 8;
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

// Angle configuration (kept compile-time for the trig lookup tables).
constexpr float DEG_RAD = M_PI / 180.0f;
constexpr uint8_t ANGLE_STEP = 5;
constexpr uint8_t MIN_ANGLE_MUL = 6;
constexpr uint8_t MIN_ANGLE = MIN_ANGLE_MUL * ANGLE_STEP;
constexpr uint8_t MAX_ANGLE_MUL = 30;
constexpr uint8_t MAX_ANGLE = MAX_ANGLE_MUL * ANGLE_STEP;
constexpr uint8_t ANGLE_COUNT = MAX_ANGLE_MUL + 1 - MIN_ANGLE_MUL;
