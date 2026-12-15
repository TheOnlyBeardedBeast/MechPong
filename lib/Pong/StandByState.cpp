#include "PongContext.hpp"
#include "PongState.hpp"
#include "PongStates.hpp"
#include "StatusLed.hpp"

#include <Arduino.h>
#include <Configuration.hpp>
#include <Paddle.hpp>

namespace
{
class StandByState : public PongState
{
public:
    GameState id() const override
    {
        return GameState::STAND_BY;
    }

    PongState *run(PongContext &ctx) override;
};

void startMatch(PongContext &ctx)
{
    const PongConfig &cfg = ctx.cfg();
    ctx.ball->setCurrentPosition(cfg.gameplayAreaX >> 1,
                                 cfg.gameplayAreaY >> 1);
    Paddle::instances[0]->_stepper->setCurrentPosition(cfg.paddleCenter());
    Paddle::instances[1]->_stepper->setCurrentPosition(cfg.paddleCenter());

    ctx.sound->trackPlayPoly(4);
    sleep_ms(2000);
}

PongState *StandByState::run(PongContext &ctx)
{
    int clicker = -1;

    uint32_t clickedTime = time_us_32();

    if (ctx.players[0]->shootButtonR->isClicked())
    {
        clicker = 0;
    }
    else if (ctx.players[1]->shootButtonR->isClicked())
    {
        clicker = 1;
    }

    if (clicker == -1)
    {
        return NULL;
    }

    sleep_ms(10);

    uint32_t heldTime = 0;

    while (ctx.players[clicker]->shootButtonR->isClicked())
    {
        heldTime = (time_us_32() - clickedTime) / 1000;
        StatusLed::holdProgress(heldTime, ctx.cfg());
        sleep_ms(10);
    }

    heldTime = (time_us_32() - clickedTime) / 1000;
    StatusLed::set(true);

    const PongConfig &cfg = ctx.cfg();
    Player clickerSide = (clicker == 0) ? Player::Player1 : Player::Player2;
    PongState *next;

    if (ctx.calibrationFault)
    {
        // After a failed homing run only a calibration gesture is accepted;
        // the machine must not start a match from unknown positions.
        if (heldTime >= cfg.calibrationHoldMs)
        {
            ctx.setTwoPlayer();
            ctx.ai.reset();
            next = &calibrationState();
        }
        else
        {
            StatusLed::error();
            return NULL;
        }
    }
    else if (heldTime >= cfg.aiHoldMs)
    {
        ctx.setAiOpponent(clickerSide);
        ctx.ai.reset();
        startMatch(ctx);
        next = &centerState();
    }
    else if (heldTime >= cfg.calibrationHoldMs)
    {
        ctx.setTwoPlayer();
        ctx.ai.reset();
        next = &calibrationState();
    }
    else
    {
        ctx.setTwoPlayer();
        ctx.ai.reset();
        startMatch(ctx);
        next = &centerState();
    }

    return next;
}
} // namespace

PongState &standByState()
{
    static StandByState state;
    return state;
}
