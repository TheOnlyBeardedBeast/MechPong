#pragma once

#include <Arduino.h>
#include <GameState.hpp>

struct PongConfig;

/// @brief On-board status LED patterns.
namespace StatusLed
{
    /// @brief Configure the LED pin and start with the LED off.
    void begin();

    /// @brief Update the LED pattern for the current game state. Non-blocking.
    void update(GameState state, bool aiMatch, uint32_t nowMs);

    /// @brief Show hold progress while a standby button is held.
    void holdProgress(uint32_t heldMs, const PongConfig &config);

    /// @brief Short blocking error pattern for a failed calibration.
    void error();

    /// @brief Force the LED state.
    void set(bool on);
}
