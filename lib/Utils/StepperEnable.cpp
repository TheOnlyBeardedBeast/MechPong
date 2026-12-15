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

void StepperEnable::setEnabled(bool enabled, uint16_t settleMs)
{
    if (s_enabled == enabled)
    {
        return;
    }

    writeEnablePin(enabled);
    s_enabled = enabled;

    if (enabled && settleMs > 0)
    {
        sleep_ms(settleMs);
    }
}

bool StepperEnable::isEnabled()
{
    return s_enabled;
}
