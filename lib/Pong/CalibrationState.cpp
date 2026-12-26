#include "PongContext.hpp"
#include "PongState.hpp"
#include "PongStates.hpp"
#include "StatusLed.hpp"

#include <Arduino.h>
#include <Paddle.hpp>
#include <PongConfig.hpp>

namespace
{
bool waitForPaddles(uint32_t timeoutMs)
{
    const uint32_t startedAt = millis();

    while (Paddle::isRunning())
    {
        if ((uint32_t)(millis() - startedAt) >= timeoutMs)
        {
            Paddle::quickStop();
            return false;
        }
        sleep_ms(1);
    }

    return true;
}

bool waitForBall(Ball *ball, uint32_t timeoutMs)
{
    const uint32_t startedAt = millis();

    while (ball->isRunning())
    {
        if ((uint32_t)(millis() - startedAt) >= timeoutMs)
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

    void enter(PongContext &ctx) override
    {
        ctx.score.showCalibration();
    }

    PongState *run(PongContext &ctx) override;
};

PongState *CalibrationState::run(PongContext &ctx)
{
    StatusLed::set(true);

    const uint32_t timeoutMs = ctx.cfg().calibrationTimeoutMs;

    if (!Paddle::calibrate())
    {
        ctx.calibrationFault = true;
        StatusLed::error();
        ctx.score.renderAll();
        return &standByState();
    }
    sleep_ms(1000);

    Paddle::centerAll();

    if (!waitForPaddles(timeoutMs))
    {
        ctx.calibrationFault = true;
        StatusLed::error();
        ctx.score.renderAll();
        return &standByState();
    }

    sleep_ms(1000);

    if (!ctx.ball->calibrate())
    {
        ctx.calibrationFault = true;
        StatusLed::error();
        ctx.score.renderAll();
        return &standByState();
    }
    sleep_ms(1000);

    ctx.ball->center();

    if (!waitForBall(ctx.ball, timeoutMs))
    {
        ctx.calibrationFault = true;
        StatusLed::error();
        ctx.score.renderAll();
        return &standByState();
    }

    sleep_ms(1000);

    ctx.calibrationFault = false;
    ctx.score.resetScore();
    // Calibration leaves paddles and ball centered; return to standby so the
    // player starts the next match explicitly instead of auto-starting one.
    return &standByState();
}
} // namespace

PongState &calibrationState()
{
    static CalibrationState state;
    return state;
}
