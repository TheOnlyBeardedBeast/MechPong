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

        Paddle *shooterPaddle = ctx.players[ctx.shooter]->paddle;
        shooterPaddle->subscribe(ctx.ball->subscriber());

        // While the ball is attached to the shooter's paddle for the serve it
        // follows the paddle at the paddle's max speed. The ball's own speed
        // limit is restored once the serve is released.
        ctx.ball->_yStepper->setMaxSpeed(shooterPaddle->_stepper->maxSpeed());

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
