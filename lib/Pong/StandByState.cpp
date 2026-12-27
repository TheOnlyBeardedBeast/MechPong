#include "PongContext.hpp"
#include "PongState.hpp"
#include "PongStates.hpp"
#include "StatusLed.hpp"

#include <Arduino.h>
#include <Configuration.hpp>
#include <GameLighting.hpp>
#include <Paddle.hpp>

namespace
{
constexpr int IDLE_MUSIC_TRACK = 6;

void startIdleMusic(PongContext &ctx)
{
    if (ctx.sound == NULL)
    {
        return;
    }

    ctx.sound->trackPlayPoly(IDLE_MUSIC_TRACK);
    ctx.sound->trackLoop(IDLE_MUSIC_TRACK, true);
}

void stopIdleMusic(PongContext &ctx)
{
    if (ctx.sound == NULL)
    {
        return;
    }

    ctx.sound->trackLoop(IDLE_MUSIC_TRACK, false);
    ctx.sound->trackStop(IDLE_MUSIC_TRACK);
}

class StandByState : public PongState
{
public:
    GameState id() const override
    {
        return GameState::STAND_BY;
    }

    void enter(PongContext &ctx) override
    {
        (void)ctx;
        _idleMusicStarted = false;
    }

    PongState *run(PongContext &ctx) override;

private:
    void leaveIdleMode(PongContext &ctx)
    {
        stopIdleMusic(ctx);
        _idleMusicStarted = false;
    }

    bool _idleMusicStarted = false;
};

void startMatch(PongContext &ctx)
{
    const PongConfig &cfg = ctx.cfg();
    ctx.ball->setCurrentPosition(cfg.gameplayAreaX >> 1,
                                 cfg.gameplayAreaY >> 1);
    Paddle::instances[0]->_stepper->setCurrentPosition(cfg.paddleCenter());
    Paddle::instances[1]->_stepper->setCurrentPosition(cfg.paddleCenter());

    // ctx.sound->trackPlayPoly(4);
    // sleep_ms(2000);
}

PongState *StandByState::run(PongContext &ctx)
{
    // Pong::run() requests the standby lighting state immediately before
    // calling this. Start the idle music here instead of in enter() so it does
    // not play during the boot phase while the strip is still red.
    if (!this->_idleMusicStarted)
    {
        startIdleMusic(ctx);
        this->_idleMusicStarted = true;
    }

    PongPlayer *player0 = ctx.players[0];
    PongPlayer *player1 = ctx.players[1];

    if (player0 == NULL || player1 == NULL ||
        !player0->hasShootButton() || !player1->hasShootButton())
    {
        return NULL;
    }

    const bool pressed0 = player0->isShootButtonPressed();
    const bool pressed1 = player1->isShootButtonPressed();

    if (!pressed0 && !pressed1)
    {
        return NULL;
    }

    const PongConfig &cfg = ctx.cfg();
    const uint32_t gestureStartUs = time_us_32();
    const int clicker = pressed0 ? 0 : 1;

    bool bothHeld = pressed0 && pressed1;
    uint32_t bothStartUs = bothHeld ? gestureStartUs : 0;
    bool calibrationBlinked = false;
    bool aiBlinked = false;

    sleep_ms(10);

    while (ctx.players[clicker]->isShootButtonPressed())
    {
        const uint32_t now = time_us_32();
        const bool bothNow = player0->isShootButtonPressed() &&
                             player1->isShootButtonPressed();

        if (bothNow)
        {
            if (!bothHeld)
            {
                bothHeld = true;
                bothStartUs = now;
            }

            const uint32_t bothHeldMs = (now - bothStartUs) / 1000u;

            if (!ctx.calibrationFault &&
                bothHeldMs >= (uint32_t)cfg.demoHoldMs)
            {
                // Demo gesture: both serve buttons held together. Both
                // paddles are driven by the AI and play each other.
                ctx.setAiDemo();
                ctx.ai.reset();
                leaveIdleMode(ctx);
                startMatch(ctx);
                return &centerState();
            }

            StatusLed::holdProgress(bothHeldMs, cfg, true);
        }
        else
        {
            bothHeld = false;
            bothStartUs = 0;
            const uint32_t heldMs = (now - gestureStartUs) / 1000u;

            // One strip blink at each single-button hold threshold: when
            // calibration becomes eligible, then again when the AI match
            // threshold is reached.
            if (ctx.lighting != NULL)
            {
                if (!calibrationBlinked &&
                    heldMs >= (uint32_t)cfg.calibrationHoldMs)
                {
                    calibrationBlinked = true;
                    ctx.lighting->triggerHoldBlink();
                }
                if (!aiBlinked && !ctx.calibrationFault &&
                    heldMs >= (uint32_t)cfg.aiHoldMs)
                {
                    aiBlinked = true;
                    ctx.lighting->triggerHoldBlink();
                }
            }

            StatusLed::holdProgress(heldMs, cfg, false);
        }

        sleep_ms(10);
    }

    const uint32_t heldTime = (time_us_32() - gestureStartUs) / 1000;
    StatusLed::set(true);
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
            leaveIdleMode(ctx);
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
        leaveIdleMode(ctx);
        startMatch(ctx);
        next = &centerState();
    }
    else if (heldTime >= cfg.calibrationHoldMs)
    {
        ctx.setTwoPlayer();
        ctx.ai.reset();
        leaveIdleMode(ctx);
        next = &calibrationState();
    }
    else
    {
        ctx.setTwoPlayer();
        ctx.ai.reset();
        leaveIdleMode(ctx);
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
