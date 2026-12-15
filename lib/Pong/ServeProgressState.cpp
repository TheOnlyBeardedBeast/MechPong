#include "PongContext.hpp"
#include "PongState.hpp"
#include "PongStates.hpp"

#include <Configuration.hpp>

namespace
{
class ServeProgressState : public PongState
{
public:
    GameState id() const override
    {
        return GameState::SERVE_PROGRESS;
    }

    PongState *run(PongContext &ctx) override
    {
        long x = ctx.ball->getX();

        if (x >= ctx.cfg().gameplayAreaX || x <= 0)
        {
            return NULL;
        }

        return &matchRunState();
    }
};
} // namespace

PongState &serveProgressState()
{
    static ServeProgressState state;
    return state;
}
