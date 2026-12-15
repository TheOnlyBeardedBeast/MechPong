#include "PongContext.hpp"
#include "PongState.hpp"
#include "PongStates.hpp"
#include "StatusLed.hpp"

#include <Arduino.h>
#include <Configuration.hpp>
#include <Paddle.hpp>

namespace
{
bool waitForPaddles()
{
    const uint32_t startedAt = millis();

    while (Paddle::isRunning())
    {
        if ((uint32_t)(millis() - startedAt) >= CALIBRATION_TIMEOUT_MS)
        {
            Paddle::quickStop();
            return false;
        }
        sleep_ms(1);
    }

    return true;
}

bool waitForBall(Ball *ball)
{
    const uint32_t startedAt = millis();

    while (ball->isRunning())
    {
        if ((uint32_t)(millis() - startedAt) >= CALIBRATION_TIMEOUT_MS)
        {
            ball->stop();
            return false;
        }
        sleep_ms(1);
    }

    return true;
}

class CalibrationState : public PongState
{
public:
    GameState id() const override
    {
        return GameState::CALIBRATION;
    }

    PongState *run(PongContext &ctx) override;
};

PongState *CalibrationState::run(PongContext &ctx)
{
    StatusLed::set(true);

    if (!Paddle::calibrate())
    {
        ctx.calibrationFault = true;
        StatusLed::error();
        return &standByState();
    }
    sleep_ms(1000);

    Paddle::centerAll();

    if (!waitForPaddles())
    {
        ctx.calibrationFault = true;
        StatusLed::error();
        return &standByState();
    }

    sleep_ms(1000);

    if (!ctx.ball->calibrate())
    {
        ctx.calibrationFault = true;
        StatusLed::error();
        return &standByState();
    }
    sleep_ms(1000);

    ctx.ball->center();

    if (!waitForBall(ctx.ball))
    {
        ctx.calibrationFault = true;
        StatusLed::error();
        return &standByState();
    }

    sleep_ms(1000);

    ctx.calibrationFault = false;
    return &centerState();
}
} // namespace

PongState &calibrationState()
{
    static CalibrationState state;
    return state;
}
