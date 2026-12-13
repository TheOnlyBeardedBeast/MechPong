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

    PongState *run(PongContext &ctx) override;
};

PongState *MatchServeState::run(PongContext &ctx)
{
    if (!ctx.players[ctx.shooter]->shootButtonR->isClicked())
    {
        return NULL;
    }

    Paddle::instances[(int)ctx.shooter]->unsubScribe();

    float modifier = ctx.shooter == Player::Player1
                         ? (float)map(ctx.players[ctx.shooter]->paddle->_stepper->speed(), -PADDLE_MAX_SPEED, PADDLE_MAX_SPEED, MIN_ANGLE_MUL, MAX_ANGLE_MUL)
                         : (float)map(ctx.players[ctx.shooter]->paddle->_stepper->speed(), -PADDLE_MAX_SPEED, PADDLE_MAX_SPEED, MAX_ANGLE_MUL, MIN_ANGLE_MUL);

    float angle = ((modifier * 5.f) + (ctx.shooter == Player::Player1 ? 180.f : 0.0f));

    ctx.ball->resetGameSpeed();
    ctx.ball->shootDeg(angle, false);
    ctx.sound->trackPlayPoly(2);

    return &serveProgressState();
}
} // namespace

PongState &matchServeState()
{
    static MatchServeState state;
    return state;
}
