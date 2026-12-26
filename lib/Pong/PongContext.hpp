#pragma once

#include <Ball.hpp>
#include <Paddle.hpp>
#include <Player.hpp>
#include <PongAi.hpp>
#include <PongConfig.hpp>
#include <PongPlayer.hpp>
#include <ScoreBoard.hpp>
#include <Telemetry.hpp>
#include <WavTrigger.hpp>

class GameLighting;

/// @brief State shared by all PongState implementations.
struct PongContext
{
    Ball *ball = NULL;
    PongPlayer *players[2] = {NULL, NULL};
    ScoreBoard score;
    WavTrigger *sound = NULL;
    GameLighting *lighting = NULL;
    const PongConfig *config = nullptr;
    Telemetry *telemetry = nullptr;

    /// @brief Emit a timestamped gameplay event when telemetry is enabled.
    void emitEvent(TelemetryEvent event, uint8_t arg = 0,
                   uint16_t detail = 0) const
    {
#if TELEMETRY_ENABLED
        if (telemetry != nullptr)
        {
            telemetry->publishEvent(event, arg, detail);
        }
#else
        (void)event;
        (void)arg;
        (void)detail;
#endif
    }

    const PongConfig &cfg() const
    {
        return config != nullptr ? *config : defaultPongConfig();
    }

    Player lastWinner = Player::NOONE;
    Player shooter = Player::NOONE;
    float pendingShotAngle = 0.0f;
    bool wallBounceApplied = false;

    /// @brief Controller for each physical side, indexed like players[] and
    /// Paddle::instances[]. Normally Player::Player1 / Player::Player2; the AI
    /// opponent replaces one side with Player::AI.
    Player controllers[2] = {Player::Player1, Player::Player2};
    PongAi ai;

    /// @brief Set after a calibration timeout. Matches are blocked until a
    /// calibration succeeds so the firmware never moves from an unknown
    /// physical position.
    bool calibrationFault = false;

    bool hasAi() const
    {
        return controllers[0] == Player::AI || controllers[1] == Player::AI;
    }

    bool isAiControlled(Player side) const
    {
        if (side == Player::Player1)
            return controllers[0] == Player::AI;
        if (side == Player::Player2)
            return controllers[1] == Player::AI;
        if (side == Player::AI)
            return true;
        return false;
    }

    bool isAiControlled(int side) const
    {
        return side >= 0 && side < 2 && controllers[side] == Player::AI;
    }

    void setTwoPlayer()
    {
        controllers[0] = Player::Player1;
        controllers[1] = Player::Player2;
        Paddle::setEncoderEnabled(0, true);
        Paddle::setEncoderEnabled(1, true);
    }

    void setAiOpponent(Player humanSide)
    {
        setTwoPlayer();

        if (humanSide == Player::Player1)
            controllers[1] = Player::AI;
        else if (humanSide == Player::Player2)
            controllers[0] = Player::AI;

        // An AI-controlled paddle follows PongAi's targets; ignore its encoder
        // interrupts so they cannot race with the AI target updates.
        for (int i = 0; i < 2; i++)
        {
            Paddle::setEncoderEnabled(i, controllers[i] != Player::AI);
        }
    }

    /// @brief Demo mode: both paddles are AI-controlled and play each other.
    void setAiDemo()
    {
        controllers[0] = Player::AI;
        controllers[1] = Player::AI;
        Paddle::setEncoderEnabled(0, false);
        Paddle::setEncoderEnabled(1, false);
    }
};
