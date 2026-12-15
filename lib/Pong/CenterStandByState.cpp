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
        Paddle::instances[0]->_stepper->moveTo(ctx.cfg().paddleCenter());
        Paddle::instances[1]->_stepper->moveTo(ctx.cfg().paddleCenter());

        ctx.ball->center();
    }

    PongState *run(PongContext &ctx) override
    {
        if (Paddle::isRunning() || ctx.ball->isRunning())
        {
            return NULL;
        }

        ctx.setTwoPlayer();
        return &standByState();
    }
};
} // namespace

PongState &centerStandByState()
{
    static CenterStandByState state;
    return state;
}
