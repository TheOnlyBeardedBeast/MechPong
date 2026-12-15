#pragma once

#include <Arduino.h>
#include <GameState.hpp>

struct PongConfig;
struct PongContext;

/// @brief Controls the paddle assigned to Player::AI.
class PongAi
{
public:
    void reset();
    void update(PongContext &ctx, GameState state);

private:
    uint32_t updateIntervalMs(const PongConfig &config) const;
    int32_t aimOffset(const PongConfig &config, uint32_t nowMs) const;

    uint32_t _lastUpdateMs = 0;
    bool _hasUpdated = false;
};
