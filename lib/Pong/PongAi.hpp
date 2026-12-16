#pragma once

#include <Arduino.h>
#include <GameState.hpp>

struct PongConfig;
struct PongContext;

/// @brief Controls the paddles assigned to Player::AI.
///
/// In a single-AI match one side is controlled; in demo mode both sides are
/// AI-controlled and updated independently.
class PongAi
{
public:
    void reset();
    void update(PongContext &ctx, GameState state);

private:
    uint32_t updateIntervalMs(const PongConfig &config) const;
    int32_t aimOffset(const PongConfig &config, uint32_t nowMs) const;

    uint32_t _lastUpdateMs[2] = {0, 0};
    bool _hasUpdated[2] = {false, false};
};
