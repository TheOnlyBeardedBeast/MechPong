#include "PongContext.hpp"
#include "PongState.hpp"
#include "PongStates.hpp"

#include <Arduino.h>
#include <Paddle.hpp>

namespace
{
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
    Paddle::calibrate();
    sleep_ms(1000);

    Paddle::centerAll();

    while (Paddle::isRunning())
    {
        Paddle::run();
        sleep_us(1);
    }

    sleep_ms(1000);

    ctx.ball->calibrate();
    sleep_ms(1000);

    ctx.ball->center();

    if (ctx.ball->isRunning())
    {
        ctx.ball->run();
        sleep_us(1);
    }

    sleep_ms(1000);

    return &centerState();
}
} // namespace

PongState &calibrationState()
{
    static CalibrationState state;
    return state;
}
