#include "PongContext.hpp"
#include "PongState.hpp"
#include "PongStates.hpp"

#include <Arduino.h>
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
        (void)ctx;
        _enteredAtMs = millis();
        Paddle::resetAcceleration();
        // Leave the ball's existing X target untouched so the winning goal
        // travels all the way to the wall next to the paddle like any other
        // goal before centering starts.
    }

    PongState *run(PongContext &ctx) override
    {
        ctx.ball->updateGoalSync();

        if (ctx.ball->isRunning())
        {
            return NULL;
        }

        if (millis() - _enteredAtMs < ctx.cfg().winnerHoldMs)
        {
            return NULL;
        }

        ctx.shooter = Player::NOONE;
        return &centerStandByState();
    }

private:
    uint32_t _enteredAtMs = 0;
};
} // namespace

PongState &alignBallEndState()
{
    static AlignBallEndState state;
    return state;
}
