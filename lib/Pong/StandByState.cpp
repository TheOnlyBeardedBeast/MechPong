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
    PongPlayer *player0 = ctx.players[0];
    PongPlayer *player1 = ctx.players[1];

    if (player0 == NULL || player1 == NULL ||
        player0->shootButtonR == NULL || player1->shootButtonR == NULL)
    {
        return NULL;
    }

    const bool pressed0 = player0->shootButtonR->isClicked();
    const bool pressed1 = player1->shootButtonR->isClicked();

    if (!pressed0 && !pressed1)
    {
        return NULL;
    }

    const uint32_t gestureStartUs = time_us_32();
    const int clicker = pressed0 ? 0 : 1;

    bool bothHeld = pressed0 && pressed1;
    uint32_t bothStartUs = bothHeld ? gestureStartUs : 0;

    sleep_ms(10);

    while (ctx.players[clicker]->shootButtonR->isClicked())
    {
        const uint32_t now = time_us_32();
        const bool bothNow = player0->shootButtonR->isClicked() &&
                             player1->shootButtonR->isClicked();

        if (bothNow)
        {
            if (!bothHeld)
            {
                bothHeld = true;
                bothStartUs = now;
            }

            const uint32_t bothHeldMs = (now - bothStartUs) / 1000u;

            if (!ctx.calibrationFault &&
                bothHeldMs >= (uint32_t)ctx.cfg().demoHoldMs)
            {
                // Demo gesture: both serve buttons held together. Both
                // paddles are driven by the AI and play each other.
                ctx.setAiDemo();
                ctx.ai.reset();
                startMatch(ctx);
                return &centerState();
            }

            StatusLed::holdProgress(bothHeldMs, ctx.cfg(), true);
        }
        else
        {
            bothHeld = false;
            bothStartUs = 0;
            const uint32_t heldMs = (now - gestureStartUs) / 1000u;
            StatusLed::holdProgress(heldMs, ctx.cfg(), false);
        }

        sleep_ms(10);
    }

    const uint32_t heldTime = (time_us_32() - gestureStartUs) / 1000;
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
