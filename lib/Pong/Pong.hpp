#pragma once

#include <GameState.hpp>
#include <PongContext.hpp>

class PongState;

class Pong
{
public:
    GameState gameState = GameState::STAND_BY;
    Ball *ball = NULL;

    Pong();
    void run();

private:
    PongContext ctx;
    PongState *state = NULL;
};
