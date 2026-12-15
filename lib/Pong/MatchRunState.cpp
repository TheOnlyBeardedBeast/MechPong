#include "PongContext.hpp"
#include "PongState.hpp"
#include "PongStates.hpp"

#include <Arduino.h>
#include <Configuration.hpp>
#include <Paddle.hpp>

namespace
{
class MatchRunState : public PongState
{
public:
    GameState id() const override
    {
        return GameState::MATCH_RUN;
    }

    PongState *run(PongContext &ctx) override;
};

PongState *MatchRunState::run(PongContext &ctx)
{
    const PongConfig &cfg = ctx.cfg();
    long x = ctx.ball->getX();

    // POINT OR PADDLE HIT
    if (
        (ctx.shooter == Player::Player2 && x >= cfg.gameplayAreaX - cfg.ballShootOffset() - ctx.ball->stepsToStopX()) ||
        (ctx.shooter == Player::Player1 && x <= cfg.ballShootOffset() + ctx.ball->stepsToStopX()))
    {
        Player nextShooter = ctx.shooter == Player::Player1 ? Player::Player2 : Player::Player1;

        byte shot = ctx.players[(int)nextShooter]->paddle->tryShoot(ctx.ball);

        if (shot != 0)
        {
            ctx.ball->increaseSpeed();

            if (nextShooter == Player::Player2)
            {
                shot = map(shot, MIN_ANGLE, MAX_ANGLE, MAX_ANGLE, MIN_ANGLE);
            }

            ctx.pendingShotAngle = shot + (nextShooter == Player::Player1 ? 180.f : 0.0f);

            // Brake X onto the paddle contact line. The shot itself (and the
            // new Y command) is applied once X is there, so the predicted
            // contact point is the real one.
            long contactX = ctx.shooter == Player::Player2
                                ? cfg.gameplayAreaX - cfg.ballShootOffset()
                                : cfg.ballShootOffset();

            ctx.ball->_xStepper->moveTo(contactX);

            ctx.shooter = nextShooter;
            ctx.wallBounceApplied = false;
            return &hitProgressState();
        }

        ctx.sound->trackPlayPoly(3);
        ctx.score.incrementScore(ctx.shooter);

        Paddle::detachPaddles();
        Paddle::instances[0]->unsubScribe();
        Paddle::instances[1]->unsubScribe();

        Paddle::quickStop();

        // A point resets the speed ramp for the next serve.
        ctx.ball->resetGameSpeed();
        ctx.ball->resetSpeeds();

        if (ctx.score.checkForWinner())
        {
            // Keep the winning score on the displays while the end state
            // holds for winnerHoldMs; the score is reset when centering begins.
            ctx.shooter = nextShooter;
            ctx.lastWinner = Player::NOONE;
            return &alignBallEndState();
        }

        sleep_ms(1000);
        ctx.shooter = nextShooter;
        return &alignBallState();
    }

    long y = ctx.ball->getY();

    // BOUNCE
    if (y >= cfg.gameplayAreaY || y <= 0)
    {
        ctx.ball->bounce();
        ctx.sound->trackPlayPoly(1);
        return &bounceProgressState();
    }

    return NULL;
}
} // namespace

PongState &matchRunState()
{
    static MatchRunState state;
    return state;
}
