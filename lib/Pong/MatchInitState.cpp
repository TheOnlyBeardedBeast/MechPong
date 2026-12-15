#include "PongContext.hpp"
#include "PongState.hpp"
#include "PongStates.hpp"

#include <Arduino.h>
#include <Configuration.hpp>
#include <Paddle.hpp>

namespace
{
class MatchInitState : public PongState
{
public:
    GameState id() const override
    {
        return GameState::MATCH_INIT;
    }

    void enter(PongContext &ctx) override
    {
        if (ctx.lastWinner == Player::NOONE)
        {
            ctx.lastWinner = (Player)((time_us_32() & 1) ? 1 : 0);
            ctx.shooter = ctx.lastWinner;
        }

        const PongConfig &cfg = ctx.cfg();
        if (ctx.shooter == Player::Player1)
        {
            ctx.ball->setposition(
                cfg.gameplayAreaX - cfg.ballOffset(),
                (cfg.gameplayAreaY >> 1) +
                    ctx.players[ctx.shooter]->paddle->getCenterRelativePosition());
        }
        else
        {
            ctx.ball->setposition(
                cfg.ballOffset(),
                (cfg.gameplayAreaY >> 1) +
                    ctx.players[ctx.shooter]->paddle->getCenterRelativePosition());
        }
    }

    PongState *run(PongContext &ctx) override
    {
        if (ctx.ball->isRunning())
        {
            return NULL;
        }

        ctx.ball->resetSpeeds();

        ctx.players[ctx.shooter]->paddle->subscribe(ctx.ball->subscriber());

        Paddle::attachPaddles();

        return &matchServeState();
    }
};
} // namespace

PongState &matchInitState()
{
    static MatchInitState state;
    return state;
}
