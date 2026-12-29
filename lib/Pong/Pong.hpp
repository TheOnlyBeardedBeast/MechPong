#pragma once

#include <GameLighting.hpp>
#include <GameState.hpp>
#include <PongConfig.hpp>
#include <PongContext.hpp>
#include <Telemetry.hpp>

class PongState;

class Pong
{
public:
    volatile GameState gameState = GameState::STAND_BY;
    Ball *ball = NULL;

    Pong();
    explicit Pong(const PongConfig &config);
    void run();

    /// @brief Sample ball/paddle positions and service the Serial2 (UART1)
    /// telemetry link. Call from core 1 so sampling continues while core 0 is
    /// blocked in a state transition. No-op unless TELEMETRY_ENABLED is set.
    void updateTelemetry();

    /// @brief Service queued lighting commands and advance the LED
    /// animations. Call from core 1 (or the main loop in single-core builds)
    /// so the strip keeps animating while core 0 is blocked in a state.
    void updateLights();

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
#if TELEMETRY_ENABLED
    Telemetry _telemetry;
#endif
};
