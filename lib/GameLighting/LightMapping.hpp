#pragma once

#include <stdint.h>

#include <PongConfig.hpp>

/// @brief Maps gameplay positions to the LED index of the matching strip
/// segment.
///
/// The 167-LED strip runs around the playfield in four segments:
///
/// - Y-minimum wall (wall 0): ball X 0..gameplayAreaX -> LED 2..43
///   (ascending from the strip-start end of this wall).
/// - Player 1 paddle: paddle 0..paddleLimit -> LED 48..81.
/// - Y-maximum wall (wall 1): ball X 0..gameplayAreaX -> LED 127..86
///   (descending; wall X mapping is mirrored relative to ball coordinates).
/// - Player 2 paddle: paddle 0..paddleLimit -> LED 164..132 (descending).
///
/// All values are clamped to the input range, so positions slightly outside
/// the playfield still map onto the segment endpoint.
namespace LightMapping
{
    constexpr int16_t kWallMinAtStart = 2;   // ball X = 0
    constexpr int16_t kWallMinAtEnd = 43;    // ball X = gameplayAreaX
    constexpr int16_t kWallMaxAtStart = 127; // ball X = 0
    constexpr int16_t kWallMaxAtEnd = 86;    // ball X = gameplayAreaX

    constexpr int16_t kPlayer1AtMin = 48;    // paddle position = 0
    constexpr int16_t kPlayer1AtMax = 81;    // paddle position = paddleLimit
    constexpr int16_t kPlayer2AtMin = 164;   // paddle position = 0
    constexpr int16_t kPlayer2AtMax = 132;   // paddle position = paddleLimit

    /// @brief Linear interpolation rounded to the nearest LED, clamped to the
    /// input range.
    inline uint16_t interpolate(long value, long valueMin, long valueMax,
                                int16_t indexAtMin, int16_t indexAtMax)
    {
        if (valueMax <= valueMin)
        {
            return static_cast<uint16_t>(indexAtMin);
        }
        if (value <= valueMin)
        {
            return static_cast<uint16_t>(indexAtMin);
        }
        if (value >= valueMax)
        {
            return static_cast<uint16_t>(indexAtMax);
        }

        const int64_t span = static_cast<int64_t>(valueMax - valueMin);
        const int64_t fromMin = static_cast<int64_t>(value - valueMin);
        const int64_t fromMax = span - fromMin;
        // Both indices are non-negative, so the weighted sum is too and
        // adding half the span gives round-to-nearest.
        const int64_t weighted =
            fromMax * static_cast<int64_t>(indexAtMin) +
            fromMin * static_cast<int64_t>(indexAtMax);
        return static_cast<uint16_t>((weighted + span / 2) / span);
    }

    /// @brief LED index for a wall bounce.
    /// @param wall 0 for the Y-minimum wall, 1 for the Y-maximum wall.
    /// @param ballX Ball X position in microsteps.
    inline uint16_t wallBounce(uint8_t wall, long ballX, const PongConfig &config)
    {
        if (wall == 1)
        {
            return interpolate(ballX, 0, config.gameplayAreaX,
                               kWallMaxAtStart, kWallMaxAtEnd);
        }
        return interpolate(ballX, 0, config.gameplayAreaX,
                           kWallMinAtStart, kWallMinAtEnd);
    }

    /// @brief LED index for a paddle hit.
    /// @param side 0 for Player 1, 1 for Player 2.
    /// @param paddlePosition Paddle position in microsteps.
    inline uint16_t paddleHit(uint8_t side, long paddlePosition,
                              const PongConfig &config)
    {
        if (side == 1)
        {
            return interpolate(paddlePosition, 0, config.paddleLimit,
                               kPlayer2AtMin, kPlayer2AtMax);
        }
        return interpolate(paddlePosition, 0, config.paddleLimit,
                           kPlayer1AtMin, kPlayer1AtMax);
    }
} // namespace LightMapping
