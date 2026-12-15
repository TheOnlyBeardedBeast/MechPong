#include "PongContext.hpp"
#include "PongState.hpp"
#include "PongStates.hpp"

#include <Configuration.hpp>
#include <Paddle.hpp>

namespace
{
class AlignBallEndState : public PongState
{
public:
    GameState id() const override
    {
        return GameState::ALIGN_BALL_END;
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

        ctx.shooter = Player::NOONE;
        return &centerStandByState();
    }
};
} // namespace

PongState &alignBallEndState()
{
    static AlignBallEndState state;
    return state;
}
