#pragma once

#include <stddef.h>
#include <stdint.h>

class ScoreBoard
{
private:
    uint8_t scores[2] = {0, 0};

public:
    uint8_t getScore(size_t player)
    {
        if (player > 1)
        {
            return 0;
        }

        return scores[player];
    }

    void setScore(size_t player, uint8_t score)
    {
        if (player > 1)
        {
            return;
        }

        scores[player] = score;
    }

    void incrementScore(size_t player)
    {
        if (player > 1)
        {
            return;
        }

        scores[player] = scores[player] + 1;
    }

    void resetScore()
    {
        scores[0] = 0;
        scores[1] = 0;
    }

    bool checkForWinner()
    {
        return scores[0] == 5 || scores[1] == 5;
    }
};
