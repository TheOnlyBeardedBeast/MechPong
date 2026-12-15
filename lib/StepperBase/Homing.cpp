#include "Homing.hpp"

#include <Arduino.h>
#include <PongConfig.hpp>
#include <StepperBase.hpp>
#include <Switch.hpp>

namespace
{
constexpr uint8_t MAX_HOMING_AXES = 8;

bool timedOut(uint32_t startedAt, uint32_t timeoutMs)
{
    return (uint32_t)(millis() - startedAt) >= timeoutMs;
}

void stopAll(Homing::Axis *axes, uint8_t count)
{
    for (uint8_t i = 0; i < count; i++)
    {
        axes[i].stepper->setSpeed(0);
    }
}

/// Move every active axis in the homing direction until its switch triggers.
bool seekAll(Homing::Axis *axes, uint8_t count, float speed,
             uint32_t startedAt, uint32_t timeoutMs)
{
    for (uint8_t i = 0; i < count; i++)
    {
        axes[i].stepper->setSpeed(-speed);
    }

    bool done[MAX_HOMING_AXES] = {};
    uint8_t remaining = count;

    while (remaining > 0)
    {
        for (uint8_t i = 0; i < count; i++)
        {
            if (done[i])
            {
                continue;
            }

            if (axes[i].limitSwitch->isClicked())
            {
                done[i] = true;
                remaining--;
            }
            else
            {
                axes[i].stepper->runSpeed();
            }
        }

        if (timedOut(startedAt, timeoutMs))
        {
            stopAll(axes, count);
            return false;
        }

        sleep_ms(1);
    }

    return true;
}

/// Move away from the switch until it releases, then retract the configured
/// backoff distance so the next slower approach has room to travel.
bool backOffAll(Homing::Axis *axes, uint8_t count, float speed,
                long backoffSteps, uint32_t startedAt, uint32_t timeoutMs)
{
    for (uint8_t i = 0; i < count; i++)
    {
        axes[i].stepper->setSpeed(speed);
    }

    bool released[MAX_HOMING_AXES] = {};
    uint8_t remaining = count;

    while (remaining > 0)
    {
        for (uint8_t i = 0; i < count; i++)
        {
            if (released[i])
            {
                continue;
            }

            if (!axes[i].limitSwitch->isClicked())
            {
                released[i] = true;
                remaining--;
            }
            else
            {
                axes[i].stepper->runSpeed();
            }
        }

        if (timedOut(startedAt, timeoutMs))
        {
            stopAll(axes, count);
            return false;
        }

        sleep_ms(1);
    }

    long targets[MAX_HOMING_AXES] = {};
    for (uint8_t i = 0; i < count; i++)
    {
        targets[i] = axes[i].stepper->currentPosition() + backoffSteps;
    }

    while (true)
    {
        bool anyMoving = false;

        for (uint8_t i = 0; i < count; i++)
        {
            if (axes[i].stepper->currentPosition() < targets[i])
            {
                axes[i].stepper->runSpeed();
                anyMoving = true;
            }
        }

        if (!anyMoving)
        {
            break;
        }

        if (timedOut(startedAt, timeoutMs))
        {
            stopAll(axes, count);
            return false;
        }

        sleep_ms(1);
    }

    return true;
}
} // namespace

bool Homing::homeAxes(Axis *axes, uint8_t count, const PongConfig &config)
{
    if (axes == nullptr || count == 0 || count > MAX_HOMING_AXES)
    {
        return false;
    }

    for (uint8_t i = 0; i < count; i++)
    {
        if (axes[i].stepper == nullptr || axes[i].limitSwitch == nullptr)
        {
            return false;
        }
    }

    const uint32_t startedAt = millis();
    const uint32_t timeoutMs = config.calibrationTimeoutMs;
    const long backoffSteps = (long)config.calibrationBackoffSteps;

    // Pass 1: fast rough home.
    if (!seekAll(axes, count, (float)config.calibrationSpeed,
                 startedAt, timeoutMs))
    {
        return false;
    }

    // Pass 2: retract, then approach slower for a more repeatable trigger.
    if (!backOffAll(axes, count, (float)config.calibrationBackoffSpeed,
                    backoffSteps, startedAt, timeoutMs))
    {
        return false;
    }
    if (!seekAll(axes, count, (float)config.calibrationSpeedMedium,
                 startedAt, timeoutMs))
    {
        return false;
    }

    // Pass 3: retract, then approach slowly to fine-tune the home position.
    if (!backOffAll(axes, count, (float)config.calibrationBackoffSpeed,
                    backoffSteps, startedAt, timeoutMs))
    {
        return false;
    }
    if (!seekAll(axes, count, (float)config.calibrationSpeedFine,
                 startedAt, timeoutMs))
    {
        return false;
    }

    stopAll(axes, count);
    return true;
}
