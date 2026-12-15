#pragma once

#include <stdint.h>
#include "Configuration.hpp"

/// @brief Runtime-tunable MechPong configuration.
///
/// The firmware owns a PongConfig instance and passes it to the ball, paddle,
/// AI and state machine. A future host protocol (for example from the Luckfox
/// mini computer) can replace it through Pong::applyConfiguration() after
/// validating it with isValid().
///
/// Angles and trigonometry tables remain compile-time constants in
/// Configuration.hpp; all fields here are safe to change without rebuilding.
struct PongConfig
{
    static constexpr uint8_t SPEED_LEVEL_COUNT = 4;

    // Playfield geometry, expressed in microsteps.
    uint16_t gameplayAreaX = PONG_GAMEPLAY_AREA_X;
    uint16_t gameplayAreaY = PONG_GAMEPLAY_AREA_Y;
    uint16_t ballWidth = PONG_BALL_WIDTH;
    uint16_t paddleWidth = PONG_PADDLE_WIDTH;
    uint16_t paddleLimit = PONG_PADDLE_LIMIT;

    // Atari-style speed ramp and motion limits.
    bool speedScaling = true;
    uint16_t speedLevels[SPEED_LEVEL_COUNT] = {
        1000 * MICRO_STEP,                    // hits 0-3
        1000 * MICRO_STEP + 200 * MICRO_STEP, // hits 4-7
        1000 * MICRO_STEP + 450 * MICRO_STEP, // hits 8-11
        1000 * MICRO_STEP + 750 * MICRO_STEP, // hits 12+
    };
    uint8_t speedCounterMax = 12;
    uint32_t ballAcceleration = 20000 * MICRO_STEP;
    uint32_t paddleAcceleration = 20000 * MICRO_STEP;
    uint16_t paddleMaxSpeed = 1400 * MICRO_STEP;

    // Standby gestures and AI opponent tuning.
    uint16_t calibrationHoldMs = 1000;
    uint16_t aiHoldMs = 3000;
    uint16_t aiServeDelayMs = 1000;
    uint8_t aiSkill = 75; // 0..100

    // Homing safety and multi-pass calibration.
    uint32_t calibrationTimeoutMs = 15000;
    uint16_t calibrationSpeed = 300 * MICRO_STEP;
    uint16_t calibrationSpeedMedium = 100 * MICRO_STEP;
    uint16_t calibrationSpeedFine = 25 * MICRO_STEP;
    uint16_t calibrationBackoffSpeed = 200 * MICRO_STEP;
    uint16_t calibrationBackoffSteps = 50 * MICRO_STEP;

    // Delay between enabling the shared driver enable pin and moving.
    uint16_t stepperEnableSettleMs = 5;

    // Derived geometry helpers keep dimensions consistent when a host updates
    // the fields above.
    uint16_t ballWidthHalf() const { return ballWidth / 2; }
    uint16_t ballOffset() const { return ballWidth + ballWidthHalf(); }
    uint16_t ballShootOffset() const { return ballOffset(); }
    uint16_t paddleWidthHalf() const { return paddleWidth / 2; }
    uint16_t paddleCenter() const { return paddleLimit / 2; }

    long ballXHomePos() const { return -(long)ballWidthHalf(); }
    long ballYHomePos() const { return -(long)(ballWidthHalf() / 2); }
    long paddleHomePos() const
    {
        return -((long)ballWidth + (long)(ballWidthHalf() / 4));
    }

    uint16_t startSpeed() const { return speedLevels[0]; }
    uint16_t topSpeed() const { return speedLevels[SPEED_LEVEL_COUNT - 1]; }

    uint16_t speedForCounter(uint8_t counter) const
    {
        uint8_t level = counter / 4;
        if (level >= SPEED_LEVEL_COUNT)
        {
            level = SPEED_LEVEL_COUNT - 1;
        }
        return speedLevels[level];
    }

    /// @brief Check that values are usable before applying them at runtime.
    bool isValid() const;
};

/// @brief Default configuration used when no explicit config is injected.
const PongConfig &defaultPongConfig();
