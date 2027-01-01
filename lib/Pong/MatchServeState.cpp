#include "PongContext.hpp"
#include "PongState.hpp"
#include "PongStates.hpp"

#include <Arduino.h>
#include <Configuration.hpp>
#include <GameLighting.hpp>
#include <Paddle.hpp>

namespace
{
// The goal strobe is rendered while the lighting state is still Playing.
// Keep MATCH_SERVE active long enough for the whole strobe (3 x 2 x 75 ms)
// before CENTER_STANDBY switches the strip to its idle look.
constexpr uint32_t CANCEL_STROBE_WAIT_MS = 500;

void cancelMatch(PongContext &ctx)
{
    Paddle::detachPaddles();
    Paddle::instances[0]->unsubScribe();
    Paddle::instances[1]->unsubScribe();
    Paddle::quickStop();
    Paddle::resetAcceleration();

    ctx.ball->resetGameSpeed();
    ctx.ball->resetSpeeds();
    ctx.shooter = Player::NOONE;
    ctx.lastWinner = Player::NOONE;

    if (ctx.sound != NULL)
    {
        ctx.sound->trackPlayPoly(5);
    }
    if (ctx.lighting != NULL)
    {
        ctx.lighting->triggerGoal();
    }

    sleep_ms(CANCEL_STROBE_WAIT_MS);
}

class MatchServeState : public PongState
{
public:
    GameState id() const override
    {
        return GameState::MATCH_SERVE;
    }

    void enter(PongContext &ctx) override
    {
        (void)ctx;
        _enteredAtMs = millis();
    }

    PongState *run(PongContext &ctx) override;

private:
    uint32_t _enteredAtMs = 0;
};

PongState *MatchServeState::run(PongContext &ctx)
{
    const bool aiServing = ctx.isAiControlled(ctx.shooter);

    const PongConfig &cfg = ctx.cfg();

    if (aiServing)
    {
        if (millis() - _enteredAtMs < cfg.aiServeDelayMs)
        {
            return NULL;
        }
    }
    else
    {
        PongPlayer *shooter = ctx.players[ctx.shooter];
        if (!shooter->isShootButtonPressed())
        {
            return NULL;
        }

        const uint32_t holdStartMs = millis();
        while (shooter->isShootButtonPressed())
        {
            if ((uint32_t)(millis() - holdStartMs) >=
                (uint32_t)cfg.serveCancelHoldMs)
            {
                cancelMatch(ctx);
                return &centerStandByState();
            }
            sleep_ms(1);
        }
    }

    Paddle::instances[(int)ctx.shooter]->unsubScribe();

    float paddleSpeed = aiServing
                            ? 0.0f
                            : ctx.players[ctx.shooter]->paddle->_stepper->speed();

    const float paddleMaxSpeed = (float)cfg.paddleMaxSpeed();
    float modifier = ctx.shooter == Player::Player1
                         ? (float)map(paddleSpeed, -paddleMaxSpeed, paddleMaxSpeed, MIN_ANGLE_MUL, MAX_ANGLE_MUL)
                         : (float)map(paddleSpeed, -paddleMaxSpeed, paddleMaxSpeed, MAX_ANGLE_MUL, MIN_ANGLE_MUL);

    float angle = ((modifier * 5.f) + (ctx.shooter == Player::Player1 ? 180.f : 0.0f));

    ctx.ball->resetGameSpeed();
    // The ball no longer follows the paddle, so apply the ball's own speed
    // limit to the serve shot.
    ctx.ball->resetSpeeds();
    ctx.ball->shootDeg(angle, false);
    ctx.emitEvent(TelemetryEvent::Serve, static_cast<uint8_t>(ctx.shooter),
                  static_cast<uint16_t>(angle));
    ctx.sound->trackPlayPoly(2);

    return &serveProgressState();
}
} // namespace

PongState &matchServeState()
{
    static MatchServeState state;
    return state;
}
