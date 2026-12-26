#include "GameLighting.hpp"

#if PONG_LIGHTING_ENABLED

#include <hardware/sync.h>

#include "LightMapping.hpp"

namespace
{
    // Matches the NeoPixelRing test sketch tuning.
    const CRGB kPlayColor = CRGB::White;
    constexpr uint8_t kPlayGlowPercent = 10;
    constexpr uint8_t kGoalBlinkCount = 3;
    constexpr uint32_t kGoalBlinkIntervalMs = 75;
    // Single white flash used to acknowledge standby hold thresholds.
    const CRGB kHoldBlinkColor = CRGB::White;
    constexpr uint32_t kHoldBlinkDurationMs = 150;
} // namespace

GameLighting::GameLighting()
    : _leds{},
      _effects(_leds, LIGHTING_LED_COUNT, kPlayColor, kPlayGlowPercent,
               kGoalBlinkCount, kGoalBlinkIntervalMs)
{
}

GameLighting::~GameLighting()
{
}

void GameLighting::begin()
{
    if (_started)
    {
        PONG_TRACE("GL begin already started");
        return;
    }

    _started = true;
    PONG_TRACE("GL addLeds");
    FastLED.addLeds<WS2812B, LIGHTING_LED_PIN, GRB>(_leds, LIGHTING_LED_COUNT);
    FastLED.setBrightness(LIGHTING_BRIGHTNESS);
    FastLED.setMaxPowerInVoltsAndMilliamps(LIGHTING_MAX_POWER_VOLTS,
                                           LIGHTING_MAX_POWER_MILLIAMPS);

    // Show red until the first game loop switches to the standby idle look.
    PONG_TRACE("GL show boot red");
    _effects.setState(GameLightEffects::State::Booting);
    PONG_TRACE("GL boot red shown");
    _requestedState = GameLightEffects::State::Booting;
}

GameLightEffects::State GameLighting::effectStateFor(GameState state)
{
    switch (state)
    {
    case GameState::CALIBRATION:
        return GameLightEffects::State::Calibration;
    case GameState::STAND_BY:
    case GameState::CENTER_STANDBY:
        return GameLightEffects::State::Idle;
    default:
        return GameLightEffects::State::Playing;
    }
}

void GameLighting::requestGameState(GameState state)
{
    const GameLightEffects::State target = effectStateFor(state);
    if (target == _requestedState)
    {
        return;
    }

    _requestedState = target;
    enqueue(CommandType::SetState, static_cast<uint8_t>(target));
}

void GameLighting::triggerWallBounce(uint8_t wall, long ballX,
                                     const PongConfig &config)
{
    if (!_started)
    {
        return;
    }

    enqueue(CommandType::Hit, wall,
            LightMapping::wallBounce(wall, ballX, config));
}

void GameLighting::triggerPaddleHit(uint8_t side, long paddlePosition,
                                    const PongConfig &config)
{
    if (!_started)
    {
        return;
    }

    enqueue(CommandType::Hit, side,
            LightMapping::paddleHit(side, paddlePosition, config));
}

void GameLighting::triggerGoal()
{
    if (!_started)
    {
        return;
    }

    enqueue(CommandType::Goal);
}

void GameLighting::triggerHoldBlink()
{
    if (!_started)
    {
        return;
    }

    enqueue(CommandType::Blink);
}

void GameLighting::enqueue(CommandType type, uint8_t arg, uint16_t index)
{
    const uint8_t head = _head;
    const uint8_t next = static_cast<uint8_t>((head + 1u) & QUEUE_MASK);
    if (next == _tail)
    {
        return;
    }

    _queue[head] = Command{type, arg, index};
    __dmb();
    _head = next;
}

bool GameLighting::processCommands(uint32_t nowMs)
{
    bool stateChanged = false;

    for (;;)
    {
        const uint8_t tail = _tail;
        if (tail == _head)
        {
            break;
        }

        __dmb();
        const Command command = _queue[tail];
        __dmb();
        _tail = static_cast<uint8_t>((tail + 1u) & QUEUE_MASK);

        switch (command.type)
        {
        case CommandType::SetState:
            PONG_TRACE("GL setState before");
            _effects.setState(
                static_cast<GameLightEffects::State>(command.arg));
            PONG_TRACE("GL setState after");
            stateChanged = true;
            break;
        case CommandType::Hit:
            PONG_TRACE("GL hit before");
            _effects.triggerBallHit(command.index, nowMs);
            PONG_TRACE("GL hit after");
            break;
        case CommandType::Goal:
            PONG_TRACE("GL goal before");
            _effects.triggerGoal(nowMs);
            PONG_TRACE("GL goal after");
            break;
        case CommandType::Blink:
            PONG_TRACE("GL blink");
            _effects.triggerBlink(kHoldBlinkColor, kHoldBlinkDurationMs,
                                  nowMs);
            break;
        }
    }

    return stateChanged;
}

void GameLighting::update(uint32_t nowMs)
{
    if (!_started)
    {
        return;
    }

    static bool firstUpdate = true;
    if (firstUpdate)
    {
        firstUpdate = false;
        PONG_TRACE("GL first update");
    }

    // setState() renders its first frame immediately, so skip the extra
    // animation frame on the tick that changed state.
    if (!processCommands(nowMs))
    {
        static bool firstAnim = true;
        if (firstAnim)
        {
            firstAnim = false;
            PONG_TRACE("GL first animation frame before");
            _effects.update(nowMs);
            PONG_TRACE("GL first animation frame after");
        }
        else
        {
            _effects.update(nowMs);
        }
    }
}

GameLighting &gameLighting()
{
    static GameLighting instance;
    return instance;
}

#endif // PONG_LIGHTING_ENABLED
