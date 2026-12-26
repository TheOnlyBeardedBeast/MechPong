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

/// Move every active axis in its homing direction until its switch triggers.
bool seekAll(Homing::Axis *axes, uint8_t count, float speed,
             uint32_t startedAt, uint32_t timeoutMs)
{
    for (uint8_t i = 0; i < count; i++)
    {
        axes[i].stepper->setSpeed((float)axes[i].direction * speed);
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
        axes[i].stepper->setSpeed((float)-axes[i].direction * speed);
    }

    bool released[MAX_HOMING_AXES] = {};
    long releaseStart[MAX_HOMING_AXES] = {};
    uint8_t remaining = count;
    for (uint8_t i = 0; i < count; i++)
    {
        releaseStart[i] = axes[i].stepper->currentPosition();
    }
    // A working switch releases within a few steps of moving away. Cap the
    // release travel so a stuck or mis-wired switch cannot drive the axis
    // toward the opposite end for the entire calibration timeout.
    const long maxReleaseTravel = backoffSteps > 0 ? backoffSteps * 4 : 0;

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
                if (maxReleaseTravel > 0)
                {
                    long moved =
                        axes[i].stepper->currentPosition() - releaseStart[i];
                    if (moved < 0)
                    {
                        moved = -moved;
                    }
                    if (moved >= maxReleaseTravel)
                    {
                        stopAll(axes, count);
                        return false;
                    }
                }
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
        targets[i] = axes[i].stepper->currentPosition() +
                     ((long)-axes[i].direction * backoffSteps);
    }

    while (true)
    {
        bool anyMoving = false;

        for (uint8_t i = 0; i < count; i++)
        {
            const long position = axes[i].stepper->currentPosition();
            const bool needsMove = axes[i].direction < 0
                                       ? position < targets[i]
                                       : position > targets[i];
            if (needsMove)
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
        if (axes[i].stepper == nullptr || axes[i].limitSwitch == nullptr ||
            (axes[i].direction != -1 && axes[i].direction != 1))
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
