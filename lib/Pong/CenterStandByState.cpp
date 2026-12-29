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
        _paddlesStarted = false;

        // Center the ball first. Moving the paddles while the ball is still
        // near a paddle could make the paddle hit the ball on its way to the
        // center.
        ctx.ball->center();
    }

    PongState *run(PongContext &ctx) override
    {
        if (ctx.ball->isRunning())
        {
            return NULL;
        }

        if (!_paddlesStarted)
        {
            _paddlesStarted = true;
            Paddle::instances[0]->_stepper->moveTo(ctx.cfg().paddleCenter());
            Paddle::instances[1]->_stepper->moveTo(ctx.cfg().paddleCenter());
            return NULL;
        }

        if (Paddle::isRunning())
        {
            return NULL;
        }

        ctx.setTwoPlayer();
        return &standByState();
    }

private:
    bool _paddlesStarted = false;
};
} // namespace

PongState &centerStandByState()
{
    static CenterStandByState state;
    return state;
}
