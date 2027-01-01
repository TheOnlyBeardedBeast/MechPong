#include "PongConfig.hpp"

bool PongConfig::isValid() const
{
    if (gameplayAreaX == 0 || gameplayAreaY == 0)
    {
        return false;
    }

    if (ballWidth < 2 || paddleWidth < 2 || paddleLimit < 2)
    {
        return false;
    }

    if (ballOffset() >= gameplayAreaX)
    {
        return false;
    }

    if (topSpeedIndex >= REFERENCE_SPEED_COUNT)
    {
        return false;
    }

    if (speedCounterMax == 0)
    {
        return false;
    }

    if (ballAcceleration == 0 || paddleAcceleration == 0 ||
        quickStopAcceleration == 0 || paddleMaxSpeedBase == 0)
    {
        return false;
    }

    if (aiSkill > 100)
    {
        return false;
    }

    if (winScore == 0 || winScore > 99)
    {
        return false;
    }

    if (aiHoldMs == 0 || calibrationHoldMs <= aiHoldMs ||
        demoHoldMs <= calibrationHoldMs)
    {
        return false;
    }

    if (serveCancelHoldMs == 0)
    {
        return false;
    }

    if (calibrationTimeoutMs == 0)
    {
        return false;
    }

    if (calibrationSpeed == 0 || calibrationSpeedMedium == 0 ||
        calibrationSpeedFine == 0 || calibrationBackoffSpeed == 0 ||
        calibrationBackoffSteps == 0)
    {
        return false;
    }

    for (uint8_t i = 0; i < SCORE_DISPLAY_DIGIT_COUNT; i++)
    {
        if (scoreDisplayIds[i] > SCORE_DISPLAY_MAX_ID)
        {
            return false;
        }

        for (uint8_t j = (uint8_t)(i + 1); j < SCORE_DISPLAY_DIGIT_COUNT; j++)
        {
            if (scoreDisplayIds[i] == scoreDisplayIds[j])
            {
                return false;
            }
        }
    }

    return true;
}

const PongConfig &defaultPongConfig()
{
    static const PongConfig config;
    return config;
}
