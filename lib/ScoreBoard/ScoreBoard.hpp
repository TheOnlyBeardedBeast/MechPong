#pragma once

#include <Arduino.h>
#include <stddef.h>
#include <stdint.h>

#include "ScoreDisplayProtocol.h"

class ScoreBoard
{
private:
    static constexpr uint8_t SEGMENT_MAPS[10] = {
        SCORE_DISPLAY_DIGIT_0,
        SCORE_DISPLAY_DIGIT_1,
        SCORE_DISPLAY_DIGIT_2,
        SCORE_DISPLAY_DIGIT_3,
        SCORE_DISPLAY_DIGIT_4,
        SCORE_DISPLAY_DIGIT_5,
        SCORE_DISPLAY_DIGIT_6,
        SCORE_DISPLAY_DIGIT_7,
        SCORE_DISPLAY_DIGIT_8,
        SCORE_DISPLAY_DIGIT_9,
    };

    uint8_t scores[2] = {0, 0};
    uint8_t winScore = 5;

    // Alfa-Zeta module addresses: P1 tens, P1 ones, P2 tens, P2 ones.
    uint8_t addresses[SCORE_DISPLAY_DIGIT_COUNT] = {
        SCORE_DISPLAY_DEFAULT_ID_P1_TENS,
        SCORE_DISPLAY_DEFAULT_ID_P1_ONES,
        SCORE_DISPLAY_DEFAULT_ID_P2_TENS,
        SCORE_DISPLAY_DEFAULT_ID_P2_ONES,
    };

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
        renderPlayerScore(player);
    }

    void incrementScore(size_t player)
    {
        if (player > 1)
        {
            return;
        }

        scores[player] = scores[player] + 1;
        renderPlayerScore(player);
    }

    void resetScore()
    {
        scores[0] = 0;
        scores[1] = 0;

        // Alfa-Zeta broadcast: all modules show 0.
        Serial1.write(SCORE_DISPLAY_HEADER);
        Serial1.write(SCORE_DISPLAY_CMD_SHOW);
        Serial1.write(SCORE_DISPLAY_BROADCAST_ADDRESS);
        Serial1.write(SEGMENT_MAPS[0]);
        Serial1.write(SCORE_DISPLAY_END);
    }

    bool checkForWinner()
    {
        return scores[0] >= winScore || scores[1] >= winScore;
    }

    void setWinScore(uint8_t target)
    {
        if (target > 0)
        {
            winScore = target;
        }
    }

    void setAddresses(const uint8_t ids[SCORE_DISPLAY_DIGIT_COUNT])
    {
        for (uint8_t i = 0; i < SCORE_DISPLAY_DIGIT_COUNT; i++)
        {
            addresses[i] = ids[i];
        }
    }

    void renderAll()
    {
        renderPlayerScore(0);
        renderPlayerScore(1);
    }

    /// @brief Show up to four characters across the four digits.
    ///
    /// Physical layout is left to right: Player 2 tens, Player 2 ones,
    /// Player 1 tens, Player 1 ones (matching the Wokwi playfield sides).
    void showText(const char *text)
    {
        static const uint8_t slotOrder[SCORE_DISPLAY_DIGIT_COUNT] = {2, 3, 0, 1};

        for (uint8_t i = 0; i < SCORE_DISPLAY_DIGIT_COUNT; i++)
        {
            uint8_t mask = SCORE_DISPLAY_BLANK;
            if (text != NULL && text[i] != '\0')
            {
                mask = scoreDisplayCharMask(text[i]);
            }
            sendSegment(addresses[slotOrder[i]], mask);
        }
    }

    /// @brief Show "CALI" across the four digits while calibration runs.
    void showCalibration()
    {
        showText("CALI");
    }

private:
    void sendSegment(uint8_t address, uint8_t mask)
    {
        Serial1.write(SCORE_DISPLAY_HEADER);
        Serial1.write(SCORE_DISPLAY_CMD_SHOW);
        Serial1.write(address);
        Serial1.write(mask);
        Serial1.write(SCORE_DISPLAY_END);
    }

    void sendDigit(uint8_t address, uint8_t digit)
    {
        if (digit > 9)
        {
            digit = 0;
        }

        sendSegment(address, SEGMENT_MAPS[digit]);
    }

    void renderPlayerScore(size_t player)
    {
        if (player > 1)
        {
            return;
        }

        uint8_t score = scores[player];
        if (score > 99)
        {
            score = 99;
        }

        sendDigit(addresses[player * 2], (uint8_t)(score / 10));
        sendDigit(addresses[player * 2 + 1], (uint8_t)(score % 10));
    }
};
