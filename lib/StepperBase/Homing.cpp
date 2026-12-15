#include "Homing.hpp"

#include <Arduino.h>
#include <Configuration.hpp>
#include <StepperBase.hpp>
#include <Switch.hpp>

namespace
{
constexpr uint8_t MAX_HOMING_AXES = 8;

bool timedOut(uint32_t startedAt)
{
    return (uint32_t)(millis() - startedAt) >= CALIBRATION_TIMEOUT_MS;
}

void stopAll(Homing::Axis *axes, uint8_t count)
{
    for (uint8_t i = 0; i < count; i++)
    {
        axes[i].stepper->setSpeed(0);
    }
}

/// Move every active axis in the homing direction until its switch triggers.
bool seekAll(Homing::Axis *axes, uint8_t count, float speed, uint32_t startedAt)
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

        if (timedOut(startedAt))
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
bool backOffAll(Homing::Axis *axes, uint8_t count, float speed, uint32_t startedAt)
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

        if (timedOut(startedAt))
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
                     (long)CALIBRATION_BACKOFF_STEPS;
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

        if (timedOut(startedAt))
        {
            stopAll(axes, count);
            return false;
        }

        sleep_ms(1);
    }

    return true;
}
} // namespace

bool Homing::homeAxes(Axis *axes, uint8_t count)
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

    // Pass 1: fast rough home.
    if (!seekAll(axes, count, (float)CALIBRATION_SPEED, startedAt))
    {
        return false;
    }

    // Pass 2: retract, then approach slower for a more repeatable trigger.
    if (!backOffAll(axes, count, (float)CALIBRATION_BACKOFF_SPEED, startedAt))
    {
        return false;
    }
    if (!seekAll(axes, count, (float)CALIBRATION_SPEED_MEDIUM, startedAt))
    {
        return false;
    }

    // Pass 3: retract, then approach slowly to fine-tune the home position.
    if (!backOffAll(axes, count, (float)CALIBRATION_BACKOFF_SPEED, startedAt))
    {
        return false;
    }
    if (!seekAll(axes, count, (float)CALIBRATION_SPEED_FINE, startedAt))
    {
        return false;
    }

    stopAll(axes, count);
    return true;
}
