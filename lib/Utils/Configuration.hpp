#pragma once

#include <Arduino.h>

// ATARI PONG ANALYSIS
// GAME SPEEDS
// 0-----0.3175m/s - 635step/s
// 1-----0.4978m/s - 995stes/s
// 2-----0.6782m/s - 1,357step/s
// 3-----0.8585m/s - 1,717step/s
// 4-----1.0389m/s - 2,078step/s
// 5-----1.2192m/s - 2,440step/s
// 6-----1.5875m/s - 3,175step/s
const uint8_t MICRO_STEP = 2;

// Standby button hold durations.
constexpr uint16_t CALIBRATION_HOLD_MS = 1000;
constexpr uint16_t AI_HOLD_MS = 3000;

// AI opponent tuning.
// AI_SKILL (0..100) controls how responsive and accurate the AI is: higher
// values poll the ball more often and follow more of the predicted intercept;
// lower values also add a larger aiming error. 100 is a perfect predictive AI.
constexpr uint8_t AI_SKILL = 75;
constexpr uint16_t AI_SERVE_DELAY_MS = 1000;

constexpr uint16_t SPEED_BASE = 1000 * MICRO_STEP;
constexpr bool SPEED_SCALING = true;
constexpr uint16_t MAX_SPEED = SPEED_BASE + 750 * MICRO_STEP;

// Atari-style 4-bit hit counter. Every successful paddle hit advances the
// counter, which stops at 12 (the top speed) and is cleared when a point is
// scored or before a serve. The four speed ranges are deliberately non-linear.
//
// SPEED_BASE is a floor added to the scaling so the serve does not crawl; the
// non-linear offsets above it bring the top level to MAX_SPEED.
constexpr uint8_t SPEED_COUNTER_MAX = 12;


constexpr uint16_t SPEED_LEVELS[] = {
    SPEED_BASE,                    // hits 0-3
    SPEED_BASE + 200 * MICRO_STEP, // hits 4-7
    SPEED_BASE + 450 * MICRO_STEP, // hits 8-11
    MAX_SPEED,                     // hits 12+
};
constexpr uint8_t SPEED_LEVEL_COUNT =
    (uint8_t)(sizeof(SPEED_LEVELS) / sizeof(SPEED_LEVELS[0]));
constexpr uint16_t START_SPEED = SPEED_LEVELS[0];

constexpr uint32_t BALL_ACCELERATION = 20000 * MICRO_STEP;
constexpr uint32_t PADDLE_ACCELERATION = 20000 * MICRO_STEP;
constexpr uint16_t PADDLE_MAX_SPEED = 1400 * MICRO_STEP;
constexpr uint16_t CALIBRATION_SPEED = 300 * MICRO_STEP;
/// @brief returns PI/180
constexpr float DEG_RAD = M_PI / 180.0f;

constexpr uint16_t GAMEPLAY_AREA_Y = 1100 * MICRO_STEP;
constexpr uint16_t GAMEPLAY_AREA_X = 1380 * MICRO_STEP;

constexpr uint16_t BALL_WIDTH = 40 * MICRO_STEP;
constexpr uint16_t BALL_WIDTH_WITH_OFFSET = (BALL_WIDTH << 1);

constexpr uint16_t BALL_WIDTH_HALF = BALL_WIDTH >> 1;
constexpr uint16_t BALL_OFFSET = BALL_WIDTH + BALL_WIDTH_HALF;
constexpr uint16_t BALL_SHOOT_OFFSET = BALL_OFFSET;

constexpr uint16_t PADDLE_WIDTH = (120 * MICRO_STEP) + BALL_WIDTH;
constexpr uint16_t PADDLE_WIDTH_HALF = PADDLE_WIDTH >> 1;

constexpr uint16_t PADDLE_LIMIT = 1020 * MICRO_STEP;
constexpr uint16_t PADDLE_CENTER = PADDLE_LIMIT >> 1;

const uint8_t ANGLE_STEP = 5;
const uint8_t MIN_ANGLE_MUL = 6;
constexpr uint8_t MIN_ANGLE = MIN_ANGLE_MUL * ANGLE_STEP;
const uint8_t MAX_ANGLE_MUL = 30;
constexpr uint8_t MAX_ANGLE = MAX_ANGLE_MUL * ANGLE_STEP;
constexpr uint8_t ANGLE_COUNT = MAX_ANGLE_MUL + 1 - MIN_ANGLE_MUL;

const uint32_t TICKS = 1000000;