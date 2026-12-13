#pragma once

#include <Ball.hpp>
#include <Player.hpp>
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
};
