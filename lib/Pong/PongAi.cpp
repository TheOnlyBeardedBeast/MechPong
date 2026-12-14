#include "PongAi.hpp"

#include <math.h>
#include <Configuration.hpp>
#include <MotionPredict.hpp>
#include <Paddle.hpp>
#include <Player.hpp>
#include <PongContext.hpp>

namespace
{
uint8_t aiSkill()
{
    return AI_SKILL > 100 ? 100 : AI_SKILL;
}
} // namespace

void PongAi::reset()
{
    _lastUpdateMs = 0;
    _hasUpdated = false;
}

uint32_t PongAi::updateIntervalMs() const
{
    // Skill 100 polls every 5 ms; skill 0 polls every 45 ms.
    return 5 + ((100u - (uint32_t)aiSkill()) * 40u) / 100u;
}

int32_t PongAi::aimOffset(uint32_t nowMs) const
{
    const int32_t skill = (int32_t)aiSkill();
    const int32_t hitZone = (int32_t)(PADDLE_WIDTH_HALF + BALL_WIDTH_HALF);
    const int32_t maxError = ((100 - skill) * hitZone) / 100;

    if (maxError <= 0)
    {
        return 0;
    }

    // Slow triangle wave so even a perfect tracker returns slightly different
    // angles from rally to rally. The amplitude grows as skill drops.
    const uint32_t phase = nowMs % 4000u;
    const int32_t triangle = (phase < 2000u)
                                 ? (int32_t)phase - 1000
                                 : 3000 - (int32_t)phase;

    return (triangle * maxError) / 1000;
}

void PongAi::update(PongContext &ctx, GameState state)
{
    int aiSide = -1;

    for (int i = 0; i < 2; i++)
    {
        if (ctx.isAiControlled(i))
        {
            aiSide = i;
            break;
        }
    }

    if (aiSide < 0 || !Paddle::attached)
    {
        return;
    }

    if (state != GameState::MATCH_SERVE &&
        state != GameState::SERVE_PROGRESS &&
        state != GameState::MATCH_RUN &&
        state != GameState::HIT_PROGRESS &&
        state != GameState::BOUNCE_PROGRESS)
    {
        return;
    }

    const uint32_t now = millis();

    if (_hasUpdated && (uint32_t)(now - _lastUpdateMs) < updateIntervalMs())
    {
        return;
    }

    _lastUpdateMs = now;
    _hasUpdated = true;

    Paddle *paddle = Paddle::instances[aiSide];

    if (paddle == nullptr || paddle->_stepper == nullptr)
    {
        return;
    }

    if (state == GameState::MATCH_SERVE)
    {
        // Center the paddle before the serve. When the AI is the server, the
        // ball's alignment subscription follows the paddle to the center too.
        paddle->futureTarget = PADDLE_CENTER;
        return;
    }

    const long contactX = (aiSide == (int)Player::Player1)
                              ? (long)(GAMEPLAY_AREA_X - BALL_SHOOT_OFFSET)
                              : (long)BALL_SHOOT_OFFSET;

    float predictedY = 0.0f;

    if (!MotionPredict::predictBallYAtContact(ctx.ball, contactX, &predictedY))
    {
        // The ball is heading away from this paddle; wait near the center.
        paddle->futureTarget = PADDLE_CENTER;
        return;
    }

    const float skill = (float)aiSkill() / 100.0f;
    const float currentY = (float)ctx.ball->getY();
    const float aimY = currentY + (predictedY - currentY) * skill;

    // Paddle::tryShoot computes relative = ballY - paddleY - BALL_WIDTH.
    // Targeting the predicted ball with a small offset therefore produces a
    // controlled return angle; the offset range grows as skill drops.
    long target = (long)lroundf(aimY) - (long)BALL_WIDTH - aimOffset(now);
    target = constrain(target, 0L, (long)PADDLE_LIMIT);

    paddle->futureTarget = target;
}
