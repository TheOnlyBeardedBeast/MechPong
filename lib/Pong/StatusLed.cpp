#include "StatusLed.hpp"

#include <PongConfig.hpp>

namespace
{
void writeLed(bool on)
{
    digitalWrite(LED_BUILTIN, on ? HIGH : LOW);
}
} // namespace

void StatusLed::begin()
{
    pinMode(LED_BUILTIN, OUTPUT);
    writeLed(false);
}

void StatusLed::set(bool on)
{
    writeLed(on);
}

void StatusLed::update(GameState state, bool aiMatch, uint32_t nowMs)
{
    switch (state)
    {
    case GameState::STAND_BY:
    case GameState::CENTER_STANDBY:
    {
        // Short heartbeat to show the machine is ready.
        writeLed((nowMs % 1600u) < 60u);
        break;
    }
    case GameState::CALIBRATION:
    {
        // Calibration runs in a blocking loop on core 0, so keep the LED
        // steady instead of relying on periodic updates.
        writeLed(true);
        break;
    }
    default:
    {
        if (aiMatch)
        {
            // Double pulse to distinguish an AI match from two-player play.
            const uint32_t phase = nowMs % 1200u;
            writeLed((phase < 80u) || (phase >= 160u && phase < 240u));
        }
        else
        {
            writeLed(true);
        }
        break;
    }
    }
}

void StatusLed::holdProgress(uint32_t heldMs, const PongConfig &config,
                             bool demoGesture)
{
    if (demoGesture)
    {
        // Distinct double blink while both serve buttons are held for the
        // demo gesture; solid once the threshold is reached.
        if (heldMs >= config.demoHoldMs)
        {
            writeLed(true);
        }
        else
        {
            const uint32_t phase = heldMs % 600u;
            writeLed((phase < 100u) || (phase >= 200u && phase < 300u));
        }
        return;
    }

    if (heldMs >= config.calibrationHoldMs)
    {
        // Fast blink once the calibration threshold is reached.
        writeLed(((heldMs - config.calibrationHoldMs) % 200u) < 100u);
    }
    else if (heldMs >= config.aiHoldMs)
    {
        // Slower blink in the AI match gesture window.
        writeLed(((heldMs - config.aiHoldMs) % 500u) < 250u);
    }
    else
    {
        writeLed(true);
    }
}

void StatusLed::error()
{
    for (int i = 0; i < 5; i++)
    {
        writeLed(true);
        sleep_ms(120);
        writeLed(false);
        sleep_ms(120);
    }
}
