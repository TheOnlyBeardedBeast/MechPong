#pragma once

#include <stdint.h>

enum clock_index
{
    clk_sys = 0,
};

inline uint32_t clock_get_hz(clock_index)
{
    return 133000000u;
}
