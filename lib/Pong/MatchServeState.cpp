#include "PongContext.hpp"
#include "PongState.hpp"
#include "PongStates.hpp"

#include <Arduino.h>
#include <Configuration.hpp>
#include <Paddle.hpp>

namespace
{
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
    else if (!ctx.players[ctx.shooter]->shootButtonR->isClicked())
    {
        return NULL;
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
