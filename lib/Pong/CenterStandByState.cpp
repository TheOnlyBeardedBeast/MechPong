#include "PongContext.hpp"
#include "PongState.hpp"
#include "PongStates.hpp"

#include <Configuration.hpp>
#include <Paddle.hpp>

namespace
{
class CenterStandByState : public PongState
{
public:
    GameState id() const override
    {
        return GameState::CENTER_STANDBY;
    }

    void enter(PongContext &ctx) override
    {
        ctx.score.resetScore();
        _centeringStarted = false;

        // First retract the ball on X only to the same safe X line used by
        // AlignBallState. A ball left at a goal wall is still inside the
        // paddle's X reach, so moving it on Y (or moving the paddle) could
        // touch the paddle. Once it is at the safe line, the ball and both
        // paddles can center simultaneously.
        const PongConfig &cfg = ctx.cfg();
        const long x = ctx.ball->getX();
        const long leftSafeX = cfg.ballOffset();
        const long rightSafeX =
            (long)cfg.gameplayAreaX - cfg.ballOffset();

        if (x < leftSafeX)
        {
            ctx.ball->setposition(leftSafeX, ctx.ball->getY());
        }
        else if (x > rightSafeX)
        {
            ctx.ball->setposition(rightSafeX, ctx.ball->getY());
        }
    }

    PongState *run(PongContext &ctx) override
    {
        if (!_centeringStarted)
        {
            if (ctx.ball->isRunning())
            {
                return NULL;
            }

            _centeringStarted = true;
            ctx.ball->center();
            Paddle::instances[0]->_stepper->moveTo(ctx.cfg().paddleCenter());
            Paddle::instances[1]->_stepper->moveTo(ctx.cfg().paddleCenter());
            return NULL;
        }

        if (ctx.ball->isRunning() || Paddle::isRunning())
        {
            return NULL;
        }

        ctx.setTwoPlayer();
        return &standByState();
    }

private:
    bool _centeringStarted = false;
};
} // namespace

PongState &centerStandByState()
{
    static CenterStandByState state;
    return state;
}
