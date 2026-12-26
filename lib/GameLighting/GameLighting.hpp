#pragma once

#include <Arduino.h>
#include <Configuration.hpp>
#include <GameState.hpp>
#include <PongConfig.hpp>

#if PONG_LIGHTING_ENABLED
#include <FastLED.h>

#include "GameLightEffects.hpp"
#endif

/// @brief Game-facing WS2812/NeoPixel lighting controller.
///
/// The game loop runs on core 0 and pushes lighting commands into a bounded
/// queue; the animation tick runs on core 1 (or the main loop in single-core
/// builds) and owns all FastLED calls. This keeps the strip animating while
/// core 0 blocks in states such as goal settle, standby holds and calibration.
///
/// Event mapping:
/// - wall bounces use the ball X position on the hit wall segment;
/// - paddle hits use the hitting paddle's position on its side segment;
/// - goals start the full-strip strobe;
/// - game states select booting/calibration/idle/playing looks.
class GameLighting
{
public:
#if PONG_LIGHTING_ENABLED
    GameLighting();
    ~GameLighting();

    GameLighting(const GameLighting &) = delete;
    GameLighting &operator=(const GameLighting &) = delete;

    /// @brief Configure FastLED and the strip. Call once before update() or
    /// any request, after the PIO stepper state machines are claimed.
    void begin();

    /// @brief Consume queued commands and advance the animations.
    void update(uint32_t nowMs);

    /// @brief Select the strip look for a game state. Repeated requests for
    /// the same state are ignored, so this can be called every game loop.
    void requestGameState(GameState state);

    /// @brief Trigger the impact wave for a wall bounce.
    void triggerWallBounce(uint8_t wall, long ballX, const PongConfig &config);

    /// @brief Trigger the impact wave for a paddle hit.
    void triggerPaddleHit(uint8_t side, long paddlePosition,
                          const PongConfig &config);

    /// @brief Trigger the goal strobe.
    void triggerGoal();

    /// @brief Flash the strip once to acknowledge a hold-gesture threshold.
    void triggerHoldBlink();

private:
    enum class CommandType : uint8_t
    {
        SetState,
        Hit,
        Goal,
        Blink
    };

    struct Command
    {
        CommandType type;
        uint8_t arg;
        uint16_t index;
    };

    // Power-of-two single-producer/single-consumer ring: core 0 writes _head,
    // core 1 writes _tail. One slot stays empty to distinguish full from empty.
    static constexpr uint8_t QUEUE_CAPACITY = 32;
    static constexpr uint8_t QUEUE_MASK = QUEUE_CAPACITY - 1u;

    void enqueue(CommandType type, uint8_t arg = 0, uint16_t index = 0);
    bool processCommands(uint32_t nowMs);
    static GameLightEffects::State effectStateFor(GameState state);

    CRGB _leds[LIGHTING_LED_COUNT];
    GameLightEffects _effects;

    Command _queue[QUEUE_CAPACITY] = {};
    volatile uint8_t _head = 0;
    volatile uint8_t _tail = 0;

    GameLightEffects::State _requestedState = GameLightEffects::State::Booting;
    bool _started = false;
#else
    // Lighting is compiled out (for example in the Wokwi build, which has no
    // WS2812 strip). Keep the same API as no-ops.
    void begin() {}
    void update(uint32_t) {}
    void requestGameState(GameState) {}
    void triggerWallBounce(uint8_t, long, const PongConfig &) {}
    void triggerPaddleHit(uint8_t, long, const PongConfig &) {}
    void triggerGoal() {}
    void triggerHoldBlink() {}
#endif
};

#if PONG_LIGHTING_ENABLED
/// @brief Process-wide lighting controller.
///
/// The strip is initialized early in setup() (red boot state) before the
/// Pong object exists, and the same instance is used by the game afterwards.
GameLighting &gameLighting();
#else
inline GameLighting &gameLighting()
{
    static GameLighting instance;
    return instance;
}
#endif
