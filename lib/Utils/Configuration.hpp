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

// Angle configuration (kept compile-time for the trig lookup tables).
constexpr float DEG_RAD = M_PI / 180.0f;
constexpr uint8_t ANGLE_STEP = 5;
constexpr uint8_t MIN_ANGLE_MUL = 6;
constexpr uint8_t MIN_ANGLE = MIN_ANGLE_MUL * ANGLE_STEP;
constexpr uint8_t MAX_ANGLE_MUL = 30;
constexpr uint8_t MAX_ANGLE = MAX_ANGLE_MUL * ANGLE_STEP;
constexpr uint8_t ANGLE_COUNT = MAX_ANGLE_MUL + 1 - MIN_ANGLE_MUL;
