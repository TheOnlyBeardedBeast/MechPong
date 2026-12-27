#include "PongAi.hpp"

#include <math.h>
#include <MotionPredict.hpp>
#include <Paddle.hpp>
#include <Player.hpp>
#include <PongConfig.hpp>
#include <PongContext.hpp>

namespace
{
uint8_t aiSkill(const PongConfig &config)
{
    return config.aiSkill > 100 ? 100 : config.aiSkill;
}

bool isActiveGameplayState(GameState state)
{
    return state == GameState::MATCH_SERVE ||
           state == GameState::SERVE_PROGRESS ||
           state == GameState::MATCH_RUN ||
           state == GameState::HIT_PROGRESS ||
           state == GameState::BOUNCE_PROGRESS;
}
} // namespace

void PongAi::reset()
{
    for (int side = 0; side < 2; side++)
    {
        _lastUpdateMs[side] = 0;
        _hasUpdated[side] = false;
    }
}

uint32_t PongAi::updateIntervalMs(const PongConfig &config) const
{
    // Skill 100 polls every 5 ms; skill 0 polls every 45 ms.
    return 5 + ((100u - (uint32_t)aiSkill(config)) * 40u) / 100u;
}

int32_t PongAi::aimOffset(const PongConfig &config, uint32_t nowMs) const
{
    const int32_t skill = (int32_t)aiSkill(config);
    const int32_t hitZone = (int32_t)(config.paddleWidthHalf() +
                                      config.ballWidthHalf());
    // Scale the aiming error well beyond the hit zone. With only 1x the
    // hit zone, low skill values still keep the paddle inside the hit zone
    // and the AI can never miss. At 5x, the error exceeds the hit zone for
    // a meaningful part of the swing once skill drops below 100.
    constexpr int32_t AI_ERROR_HITZONE_MULTIPLIER = 5;
    const int32_t maxError =
        ((100 - skill) * hitZone * AI_ERROR_HITZONE_MULTIPLIER) / 100;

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
    if (!Paddle::attached || !ctx.hasAi())
    {
        return;
    }

    if (!isActiveGameplayState(state))
    {
        return;
    }

    const PongConfig &config = ctx.cfg();
    const uint32_t now = millis();
    const uint32_t interval = updateIntervalMs(config);

    for (int side = 0; side < 2; side++)
    {
        if (!ctx.isAiControlled(side))
        {
            continue;
        }

        if (_hasUpdated[side] &&
            (uint32_t)(now - _lastUpdateMs[side]) < interval)
        {
            continue;
        }

        _lastUpdateMs[side] = now;
        _hasUpdated[side] = true;

        Paddle *paddle = Paddle::instances[side];

        if (paddle == nullptr || paddle->_stepper == nullptr)
        {
            continue;
        }

        if (state == GameState::MATCH_SERVE)
        {
            // Center the paddle before the serve. When the AI is the server,
            // the ball's alignment subscription follows the paddle to the
            // center too.
            paddle->futureTarget = config.paddleCenter();
            continue;
        }

        const long contactX =
            (side == (int)Player::Player1)
                ? (long)(config.gameplayAreaX - config.ballShootOffset())
                : (long)config.ballShootOffset();

        float predictedY = 0.0f;

        if (!MotionPredict::predictBallYAtContact(ctx.ball, contactX,
                                                  &predictedY, config))
        {
            // The ball is heading away from this paddle; wait near the center.
            paddle->futureTarget = config.paddleCenter();
            continue;
        }

        const float skill = (float)aiSkill(config) / 100.0f;
        const float currentY = (float)ctx.ball->getY();
        const float aimY = currentY + (predictedY - currentY) * skill;

        // Paddle::tryShoot computes relative = ballY - paddleY - ballWidth.
        // Targeting the predicted ball with a small offset therefore produces
        // a controlled return angle; the offset range grows as skill drops.
        long target = (long)lroundf(aimY) - (long)config.ballWidth -
                      aimOffset(config, now);
        target = constrain(target, 0L, (long)config.paddleLimit);

        paddle->futureTarget = target;
    }
}
