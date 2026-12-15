#pragma once

#include <GameState.hpp>
#include <PongConfig.hpp>
#include <PongContext.hpp>

class PongState;

class Pong
{
public:
    volatile GameState gameState = GameState::STAND_BY;
    Ball *ball = NULL;

    Pong();
    explicit Pong(const PongConfig &config);
    void run();
    bool isAiControlled(int side) const;

    /// @brief Active runtime configuration.
    const PongConfig &configuration() const { return _config; }

    /// @brief Validate and replace the runtime configuration.
    ///
    /// Intended for a future host protocol. Geometry changes take effect on
    /// the next homing/centering; limits and speed settings are refreshed
    /// immediately.
    bool applyConfiguration(const PongConfig &config);

private:
    PongConfig _config;
    PongContext ctx;
    PongState *state = NULL;
    uint32_t _lastSoundUpdateMs = 0;
};
