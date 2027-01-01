#pragma once

#include <stdint.h>
#include "Configuration.hpp"
#include "ScoreDisplayProtocol.h"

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

    // REFERENCE SPEED TABLE
    // GAME SPEEDS
    // 0-----0.3175m/s - 635step/s
    // 1-----0.4978m/s - 995step/s
    // 2-----0.6782m/s - 1,357step/s
    // 3-----0.8585m/s - 1,717step/s
    // 4-----1.0389m/s - 2,078step/s
    // 5-----1.2192m/s - 2,440step/s
    // 6-----1.5875m/s - 3,175step/s
    static constexpr uint8_t REFERENCE_SPEED_COUNT = 7;
    static constexpr uint16_t REFERENCE_SPEEDS[REFERENCE_SPEED_COUNT] = {
        635, 995, 1357, 1717, 2078, 2440, 3175};
    static constexpr uint8_t DEFAULT_TOP_SPEED_INDEX = 3;

    // Playfield geometry, expressed in microsteps.
    uint16_t gameplayAreaX = PONG_GAMEPLAY_AREA_X;
    uint16_t gameplayAreaY = PONG_GAMEPLAY_AREA_Y;
    uint16_t ballWidth = PONG_BALL_WIDTH;
    uint16_t paddleWidth = PONG_PADDLE_WIDTH;
    uint16_t paddleLimit = PONG_PADDLE_LIMIT;

    // Speed ramp and motion limits.
    // Select the top speed from the reference speed table (0..6).
    // The four ramp speed levels are derived from this selection, starting at
    // REFERENCE_SPEEDS[0] and evenly spread through the table up to the
    // selected top speed, with linear interpolation between table entries.
    // Default 3 = 1717 step/s * MICRO_STEP.
    bool speedScaling = true;
    uint8_t topSpeedIndex = DEFAULT_TOP_SPEED_INDEX;
    uint8_t speedCounterMax = 12;
    // Motion acceleration (microsteps/s^2) for the ball and the paddles.
    // Both were lowered from 20000 because step loss occurred during
    // high-speed direction changes.
    uint32_t ballAcceleration = 10000 * MICRO_STEP;
    uint32_t paddleAcceleration = 10000 * MICRO_STEP;
    // Paddle emergency-stop acceleration used by Paddle::quickStop().
    uint32_t quickStopAcceleration = 80000 * MICRO_STEP;
    // Paddle maximum speed at the default top speed (index 3). The effective
    // paddleMaxSpeed() scales proportionally with the selected topSpeedIndex
    // so the paddle remains fast enough as the ball top speed increases.
    uint16_t paddleMaxSpeedBase = 1400 * MICRO_STEP;

    // Paddle encoder debounce: edges closer together than this many
    // microseconds are ignored as contact bounce. 0 disables the bounce guard.
    // The slow-turn filter rejects pulses whose 16-sample average exceeds
    // 80000 us.
    uint16_t encoderMinPulseWidthUs = 500;

    // Standby gestures and AI opponent tuning.
    // Single-button hold thresholds: shorter hold starts an AI match, longer
    // hold runs calibration; a release before aiHoldMs starts a two-player
    // match.
    uint16_t aiHoldMs = 1000;
    uint16_t calibrationHoldMs = 3000;
    // Both serve buttons held together for this long enter demo mode, where
    // the AI controls both paddles.
    uint16_t demoHoldMs = 10000;
    uint16_t aiServeDelayMs = 1000;
    // Hold the shooter's serve button this long during the serve state to
    // cancel the match and return to standby.
    uint16_t serveCancelHoldMs = 5000;
    uint8_t aiSkill = 70; // 0..100

    // How long the winning score stays on the displays before the score is
    // reset and the machine centers the playfield.
    uint16_t winnerHoldMs = 3000;

    // Points required to win a match (1..99, fits the two-digit score display).
    uint8_t winScore = 5;

    // Homing safety and multi-pass calibration.
    uint32_t calibrationTimeoutMs = 15000;
    uint16_t calibrationSpeed = 300 * MICRO_STEP;
    uint16_t calibrationSpeedMedium = 100 * MICRO_STEP;
    uint16_t calibrationSpeedFine = 25 * MICRO_STEP;
    uint16_t calibrationBackoffSpeed = 200 * MICRO_STEP;
    uint16_t calibrationBackoffSteps = 50 * MICRO_STEP;

    // Delay between enabling the shared driver enable pin and moving.
    uint16_t stepperEnableSettleMs = 5;

    // Identification numbers of the four serial score display modules:
    // Player 1 tens, Player 1 ones, Player 2 tens, Player 2 ones.
    uint8_t scoreDisplayIds[SCORE_DISPLAY_DIGIT_COUNT] = {
        SCORE_DISPLAY_DEFAULT_ID_P1_TENS,
        SCORE_DISPLAY_DEFAULT_ID_P1_ONES,
        SCORE_DISPLAY_DEFAULT_ID_P2_TENS,
        SCORE_DISPLAY_DEFAULT_ID_P2_ONES,
    };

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

    static uint16_t referenceSpeed(uint8_t index)
    {
        if (index >= REFERENCE_SPEED_COUNT)
        {
            index = REFERENCE_SPEED_COUNT - 1;
        }
        return REFERENCE_SPEEDS[index];
    }

    uint8_t clampedTopSpeedIndex() const
    {
        return topSpeedIndex < REFERENCE_SPEED_COUNT ? topSpeedIndex
                                                     : REFERENCE_SPEED_COUNT - 1;
    }

    /// @brief Speed (microsteps/s) for ramp level 0..SPEED_LEVEL_COUNT-1.
    ///
    /// Level 0 is the start speed (REFERENCE_SPEEDS[0]); the top level is the
    /// selected topSpeedIndex. Intermediate levels are spaced evenly across
    /// the reference speed table, interpolating between entries.
    uint16_t speedLevel(uint8_t level) const
    {
        if (level >= SPEED_LEVEL_COUNT)
        {
            level = SPEED_LEVEL_COUNT - 1;
        }

        constexpr uint8_t intervals = SPEED_LEVEL_COUNT - 1;
        const uint8_t top = clampedTopSpeedIndex();
        const uint8_t numerator = top * level;
        const uint8_t index = numerator / intervals;
        const uint8_t remainder = numerator % intervals;

        uint32_t speed = referenceSpeed(index);
        if (remainder != 0 && index < top)
        {
            const uint32_t next = referenceSpeed(index + 1);
            speed += (next - speed) * remainder / intervals;
        }
        return static_cast<uint16_t>(speed * MICRO_STEP);
    }

    uint16_t startSpeed() const { return speedLevel(0); }
    uint16_t topSpeed() const
    {
        return static_cast<uint16_t>(referenceSpeed(clampedTopSpeedIndex()) *
                                     MICRO_STEP);
    }

    /// @brief Paddle maximum speed scaled to match the selected top speed.
    ///
    /// paddleMaxSpeedBase is the value used at DEFAULT_TOP_SPEED_INDEX (3).
    /// Higher top speeds increase the paddle limit by the same ratio as the
    /// reference speed table.
    uint16_t paddleMaxSpeed() const
    {
        const uint32_t reference = referenceSpeed(DEFAULT_TOP_SPEED_INDEX);
        const uint32_t scaled =
            ((uint32_t)paddleMaxSpeedBase *
                 referenceSpeed(clampedTopSpeedIndex()) +
             reference / 2) /
            reference;
        return scaled > 0xFFFFu ? 0xFFFFu : static_cast<uint16_t>(scaled);
    }

    uint16_t speedForCounter(uint8_t counter) const
    {
        uint8_t level = counter / 4;
        if (level >= SPEED_LEVEL_COUNT)
        {
            level = SPEED_LEVEL_COUNT - 1;
        }
        return speedLevel(level);
    }

    /// @brief Check that values are usable before applying them at runtime.
    bool isValid() const;
};

/// @brief Default configuration used when no explicit config is injected.
const PongConfig &defaultPongConfig();
