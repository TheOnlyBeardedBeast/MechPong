#pragma once

#include <Arduino.h>
#include <GameState.hpp>

struct PongContext;

/// @brief Controls the paddle assigned to Player::AI.
class PongAi
{
public:
    void reset();
    void update(PongContext &ctx, GameState state);

private:
    uint32_t updateIntervalMs() const;
    int32_t aimOffset(uint32_t nowMs) const;

    uint32_t _lastUpdateMs = 0;
    bool _hasUpdated = false;
};
