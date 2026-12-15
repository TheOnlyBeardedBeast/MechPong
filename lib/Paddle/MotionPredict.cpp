#include "MotionPredict.hpp"

#include <math.h>
#include <Ball.hpp>
#include <Paddle.hpp>
#include <PongConfig.hpp>

namespace MotionPredict
{
namespace
{
float brakingDirection(float velocity)
{
    return (velocity > 0.0f) ? -1.0f : 1.0f;
}

/// @brief Advance the ball's Y axis for 'seconds', reflecting at the walls.
float advanceBallY(AxisMove &move, float seconds, const PongConfig &config)
{
    float remaining = seconds;

    while (remaining > 0.0f)
    {
        bool targetsWall = (move.target <= 0) ||
                           (move.target >= (long)config.gameplayAreaY);

        // A non-wall target is the far end line, which the ball never
        // reaches because the paddle intercepts it first.
        if (!targetsWall)
        {
            advanceAxis(move, remaining);
            break;
        }

        bool reached = false;
        float used = advanceAxis(move, remaining, &reached);
        remaining -= used;

        if (!reached)
        {
            break;
        }

        // The Y stepper stops on the wall; bounce() restarts it from rest
        // towards the other side. The reflected angle keeps |cos|, so the
        // maximum speed stays the same.
        move.pos = (float)move.target;
        move.vel = 0.0f;
        move.target = (move.target <= 0) ? (long)config.gameplayAreaY : 0;

        if (used <= 0.0f)
        {
            break;
        }
    }

    return move.pos;
}
} // namespace

float advanceAxis(AxisMove &move, float seconds, bool *done)
{
    const float DT = 0.001f; // 1 ms is fine for a short prediction window

    float elapsed = 0.0f;

    if (done)
    {
        *done = false;
    }

    if (move.vmax <= 0.0f || move.accel <= 0.0f)
    {
        move.vel = 0.0f;
        return seconds;
    }

    while (elapsed < seconds)
    {
        float dt = seconds - elapsed;
        if (dt > DT)
        {
            dt = DT;
        }

        float distance = (float)move.target - move.pos;
        float direction = (distance > 0.0f) ? 1.0f : ((distance < 0.0f) ? -1.0f : 0.0f);
        float stopDistance = (move.vel * move.vel) / (2.0f * move.accel);
        float acceleration;

        if (direction == 0.0f)
        {
            if (fabsf(move.vel) <= move.accel * dt)
            {
                move.pos = (float)move.target;
                move.vel = 0.0f;
                if (done)
                {
                    *done = true;
                }
                return elapsed + dt;
            }

            acceleration = brakingDirection(move.vel) * move.accel;
        }
        else if (move.vel * direction < 0.0f || fabsf(distance) <= stopDistance)
        {
            // Moving away from the target, or close enough to brake on it.
            acceleration = brakingDirection(move.vel) * move.accel;
        }
        else if (fabsf(move.vel) < move.vmax)
        {
            acceleration = direction * move.accel;
        }
        else
        {
            acceleration = 0.0f; // cruise
        }

        move.vel += acceleration * dt;

        if (move.vel > move.vmax)
        {
            move.vel = move.vmax;
        }
        else if (move.vel < -move.vmax)
        {
            move.vel = -move.vmax;
        }

        move.pos += move.vel * dt;
        elapsed += dt;

        if ((distance > 0.0f && move.pos >= (float)move.target) ||
            (distance < 0.0f && move.pos <= (float)move.target))
        {
            move.pos = (float)move.target;
            move.vel = 0.0f;
            if (done)
            {
                *done = true;
            }
            return elapsed;
        }
    }

    return elapsed;
}

bool predictBallYAtContact(Ball *ball, long contactX, float *yOut,
                           const PongConfig &config)
{
    if (ball == nullptr || yOut == nullptr)
    {
        return false;
    }

    PongStepper *xStepper = ball->_xStepper;
    PongStepper *yStepper = ball->_yStepper;

    if (xStepper == nullptr || yStepper == nullptr)
    {
        return false;
    }

    AxisMove x = {
        (float)xStepper->currentPosition(),
        xStepper->speed(),
        xStepper->maxSpeed(),
        (float)config.ballAcceleration,
        xStepper->targetPosition()
    };

    AxisMove y = {
        (float)yStepper->currentPosition(),
        yStepper->speed(),
        yStepper->maxSpeed(),
        (float)config.ballAcceleration,
        yStepper->targetPosition()
    };

    const float delta = (float)contactX - x.pos;
    if (delta == 0.0f)
    {
        *yOut = y.pos;
        return true;
    }

    const float direction = (delta > 0.0f) ? 1.0f : -1.0f;

    // The ball must be moving towards the contact line, or be about to
    // accelerate towards it from rest.
    if (x.vel != 0.0f)
    {
        if ((x.vel > 0.0f) != (direction > 0.0f))
        {
            return false;
        }
    }
    else
    {
        const float targetDirection = (x.target > x.pos) ? 1.0f
                                                          : ((x.target < x.pos) ? -1.0f : 0.0f);
        if (targetDirection != direction)
        {
            return false;
        }
    }

    // The X target must be at or past the contact line.
    if (((float)x.target - (float)contactX) * direction < 0.0f)
    {
        return false;
    }

    const float DT = 0.001f;
    const float MAX_SECONDS = 3.0f;
    float elapsed = 0.0f;

    while (elapsed < MAX_SECONDS)
    {
        const float remaining = direction * ((float)contactX - x.pos);

        if (remaining <= 0.0f)
        {
            *yOut = y.pos;
            return true;
        }

        // MatchRun switches X into braking as soon as the remaining distance
        // is within the stepper's stopping distance. From there the ball
        // needs |v| / a to come to rest on the contact line.
        const float stopDistance = (x.vel * x.vel) / (2.0f * x.accel);
        if (remaining <= stopDistance)
        {
            advanceBallY(y, fabsf(x.vel) / x.accel, config);
            *yOut = y.pos;
            return true;
        }

        bool xDone = false;
        float used = advanceAxis(x, DT, &xDone);
        advanceBallY(y, used, config);
        elapsed += used;

        if (xDone)
        {
            return false;
        }
    }

    return false;
}

float predictBallY(Ball *ball, float seconds, const PongConfig &config)
{
    PongStepper *stepper = ball->_yStepper;

    AxisMove move = {
        (float)stepper->currentPosition(),
        stepper->speed(),
        stepper->maxSpeed(),
        (float)config.ballAcceleration,
        stepper->targetPosition()
    };

    return advanceBallY(move, seconds, config);
}

float predictPaddleY(Paddle *paddle, float seconds, const PongConfig &config)
{
    PaddleStepper *stepper = paddle->_stepper;

    AxisMove move = {
        (float)stepper->currentPosition(),
        stepper->speed(),
        stepper->maxSpeed(),
        (float)config.paddleAcceleration,
        stepper->targetPosition()
    };

    advanceAxis(move, seconds);
    return move.pos;
}
} // namespace MotionPredict
