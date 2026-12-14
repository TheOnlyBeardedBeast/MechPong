#pragma once

#include <Ball.hpp>
#include <Player.hpp>
#include <PongAi.hpp>
#include <PongPlayer.hpp>
#include <ScoreBoard.hpp>
#include <WavTrigger.hpp>

/// @brief State shared by all PongState implementations.
struct PongContext
{
    Ball *ball = NULL;
    PongPlayer *players[2] = {NULL, NULL};
    ScoreBoard score;
    WavTrigger *sound = NULL;

    Player lastWinner = Player::NOONE;
    Player shooter = Player::NOONE;
    float pendingShotAngle = 0.0f;
    bool wallBounceApplied = false;

    /// @brief Controller for each physical side, indexed like players[] and
    /// Paddle::instances[]. Normally Player::Player1 / Player::Player2; the AI
    /// opponent replaces one side with Player::AI.
    Player controllers[2] = {Player::Player1, Player::Player2};
    PongAi ai;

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
    }

    void setAiOpponent(Player humanSide)
    {
        setTwoPlayer();

        if (humanSide == Player::Player1)
            controllers[1] = Player::AI;
        else if (humanSide == Player::Player2)
            controllers[0] = Player::AI;
    }
};
