#include "PongContext.hpp"
#include "PongState.hpp"
#include "PongStates.hpp"

#include <Configuration.hpp>
#include <Paddle.hpp>

namespace
{
class AlignBallState : public PongState
{
public:
    GameState id() const override
    {
        return GameState::ALIGN_BALL;
    }

    void enter(PongContext &ctx) override
    {
        const PongConfig &cfg = ctx.cfg();
        Paddle::resetAcceleration();
        ctx.ball->setposition(
            ctx.shooter == Player::Player1
                ? cfg.gameplayAreaX - cfg.ballOffset()
                : cfg.ballOffset(),
            ctx.ball->getY());
    }

    PongState *run(PongContext &ctx) override
    {
        if (ctx.ball->isRunning())
        {
            return NULL;
        }

        return &matchInitState();
    }
};
} // namespace

PongState &alignBallState()
{
    static AlignBallState state;
    return state;
}
