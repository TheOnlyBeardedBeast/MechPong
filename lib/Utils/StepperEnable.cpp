#include "StepperEnable.hpp"

#include <Arduino.h>
#include <Configuration.hpp>

namespace
{
bool s_enabled = false;

void writeEnablePin(bool enabled)
{
    const bool level = STEPPER_ENABLE_ACTIVE_HIGH ? enabled : !enabled;
    digitalWrite(STEPPER_ENABLE_PIN, level ? HIGH : LOW);
}
} // namespace

void StepperEnable::begin()
{
    pinMode(STEPPER_ENABLE_PIN, OUTPUT);
    s_enabled = false;
    writeEnablePin(false);
}

void StepperEnable::setEnabled(bool enabled)
{
    if (s_enabled == enabled)
    {
        return;
    }

    writeEnablePin(enabled);
    s_enabled = enabled;

    if (enabled && STEPPER_ENABLE_SETTLE_MS > 0)
    {
        sleep_ms(STEPPER_ENABLE_SETTLE_MS);
    }
}

bool StepperEnable::isEnabled()
{
    return s_enabled;
}
