#include "PongContext.hpp"
#include "PongState.hpp"
#include "PongStates.hpp"

#include <Configuration.hpp>

namespace
{
class BounceProgressState : public PongState
{
public:
    GameState id() const override
    {
        return GameState::BOUNCE_PROGRESS;
    }

    PongState *run(PongContext &ctx) override
    {
        long y = ctx.ball->getY();

        if (y >= GAMEPLAY_AREA_Y || y <= 0)
        {
            return NULL;
        }

        return &matchRunState();
    }
};
} // namespace

PongState &bounceProgressState()
{
    static BounceProgressState state;
    return state;
}
