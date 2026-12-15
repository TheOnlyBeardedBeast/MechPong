#include "PongContext.hpp"
#include "PongState.hpp"
#include "PongStates.hpp"

#include <Configuration.hpp>

namespace
{
class HitProgressState : public PongState
{
public:
    GameState id() const override
    {
        return GameState::HIT_PROGRESS;
    }

    PongState *run(PongContext &ctx) override
    {
        long y = ctx.ball->getY();
        long yTarget = ctx.ball->_yStepper->targetPosition();
        const long areaY = (long)ctx.cfg().gameplayAreaY;

        // Keep the ball bouncing while X brakes onto the contact line. The
        // target-position test makes this a one-shot per wall contact; the
        // flag guards the case where bounce() cannot move the Y target away
        // from the wall (e.g. a perfectly horizontal 90/270 degree bounce).
        bool atWall =
            (y >= areaY && yTarget >= areaY) ||
            (y <= 0 && yTarget <= 0);

        if (!atWall)
        {
            ctx.wallBounceApplied = false;
        }
        else if (!ctx.wallBounceApplied)
        {
            ctx.wallBounceApplied = true;
            ctx.ball->bounce();
            ctx.sound->trackPlayPoly(1);
        }

        // Once X is at rest on the contact line, apply the shot.
        if (ctx.ball->_xStepper->isRunning())
        {
            return NULL;
        }

        ctx.ball->shootDeg(ctx.pendingShotAngle, false);
        // The ball now reverses along X; play the hit sound only after the
        // predicted paddle contact is committed.
        ctx.sound->trackPlayPoly(2);
        return &serveProgressState();
    }
};
} // namespace

PongState &hitProgressState()
{
    static HitProgressState state;
    return state;
}
