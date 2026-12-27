#include "PongContext.hpp"
#include "PongState.hpp"
#include "PongStates.hpp"

#include <Arduino.h>
#include <Configuration.hpp>
#include <GameLighting.hpp>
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

        ctx.score.incrementScore(ctx.shooter);
        const bool matchWon = ctx.score.checkForWinner();
        ctx.sound->trackPlayPoly(matchWon ? 5 : 3);

        const uint8_t scorer = static_cast<uint8_t>(ctx.shooter);
        const uint16_t packedScores =
            static_cast<uint16_t>(ctx.score.getScore(0)) |
            static_cast<uint16_t>(
                static_cast<uint16_t>(ctx.score.getScore(1)) << 8);
        ctx.emitEvent(TelemetryEvent::Goal, scorer, packedScores);
        if (ctx.lighting != NULL)
        {
            ctx.lighting->triggerGoal();
        }

        Paddle::detachPaddles();
        Paddle::instances[0]->unsubScribe();
        Paddle::instances[1]->unsubScribe();

        Paddle::quickStop();

        // A point resets the speed ramp for the next serve.
        ctx.ball->resetGameSpeed();
        ctx.ball->resetSpeeds();
        ctx.ball->beginGoalSync();

        if (matchWon)
        {
            ctx.emitEvent(TelemetryEvent::MatchEnd, scorer, packedScores);
            // Keep the winning score on the displays while the end state
            // holds for winnerHoldMs; the score is reset when centering begins.
            ctx.shooter = nextShooter;
            ctx.lastWinner = Player::NOONE;
            return &alignBallEndState();
        }

        // Let the ball finish its goal motion while keeping Y synchronized
        // with the X wall stop, then pause briefly before re-aligning.
        const uint32_t goalStartedAt = millis();
        while ((uint32_t)(millis() - goalStartedAt) < 1000u ||
               ctx.ball->isRunning())
        {
            ctx.ball->updateGoalSync();
            sleep_ms(1);
        }

        ctx.shooter = nextShooter;
        return &alignBallState();
    }

    long y = ctx.ball->getY();

    // BOUNCE
    if (y >= cfg.gameplayAreaY || y <= 0)
    {
        const uint8_t wall = (y >= cfg.gameplayAreaY) ? 1 : 0;
        ctx.ball->bounce();
        ctx.emitEvent(
            TelemetryEvent::WallBounce, wall,
            static_cast<uint16_t>(constrain(ctx.ball->getX(), 0L, 65535L)));
        if (ctx.lighting != NULL)
        {
            ctx.lighting->triggerWallBounce(wall, ctx.ball->getX(), cfg);
        }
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
