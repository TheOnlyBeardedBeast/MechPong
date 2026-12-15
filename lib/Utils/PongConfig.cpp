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

    for (uint8_t i = 0; i < SPEED_LEVEL_COUNT; i++)
    {
        if (speedLevels[i] == 0)
        {
            return false;
        }
    }

    if (speedCounterMax == 0)
    {
        return false;
    }

    if (ballAcceleration == 0 || paddleAcceleration == 0 ||
        paddleMaxSpeed == 0)
    {
        return false;
    }

    if (aiSkill > 100)
    {
        return false;
    }

    if (calibrationHoldMs == 0 || aiHoldMs <= calibrationHoldMs)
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

    return true;
}

const PongConfig &defaultPongConfig()
{
    static const PongConfig config;
    return config;
}
