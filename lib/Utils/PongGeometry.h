#pragma once

// Shared playfield geometry.
//
// This header is intentionally dependency-free so it can be included by both
// the C++ firmware (lib/Utils/Configuration.hpp) and the C Wokwi custom chip
// (wokwi/mechpong/chips/mechpong-display.chip.c). All linear dimensions are in
// microsteps.
#ifndef PONG_MICRO_STEP
#define PONG_MICRO_STEP 2
#endif

#define PONG_GAMEPLAY_AREA_X (1380 * PONG_MICRO_STEP)
#define PONG_GAMEPLAY_AREA_Y (1100 * PONG_MICRO_STEP)

#define PONG_BALL_WIDTH (40 * PONG_MICRO_STEP)
#define PONG_BALL_WIDTH_HALF (PONG_BALL_WIDTH / 2)
#define PONG_BALL_OFFSET (PONG_BALL_WIDTH + PONG_BALL_WIDTH_HALF)
#define PONG_BALL_SHOOT_OFFSET PONG_BALL_OFFSET

#define PONG_PADDLE_WIDTH ((120 * PONG_MICRO_STEP) + PONG_BALL_WIDTH)
#define PONG_PADDLE_WIDTH_HALF (PONG_PADDLE_WIDTH / 2)
#define PONG_PADDLE_LIMIT (1020 * PONG_MICRO_STEP)
#define PONG_PADDLE_CENTER (PONG_PADDLE_LIMIT / 2)

// Software positions assigned when a limit switch triggers during homing
// (see Ball::calibrate and Paddle::calibrate).
#define PONG_BALL_X_HOME_POS (-PONG_BALL_WIDTH_HALF)
#define PONG_BALL_Y_HOME_POS (-(PONG_BALL_WIDTH_HALF / 2))
#define PONG_PADDLE_HOME_POS (-(PONG_BALL_WIDTH + (PONG_BALL_WIDTH_HALF / 4)))
