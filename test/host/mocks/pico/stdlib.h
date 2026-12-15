#pragma once

#include <stdint.h>
#include "host_hal.h"

inline uint32_t time_us_32()
{
    return host_time_us;
}

inline void sleep_ms(uint32_t ms)
{
    host_time_us += ms * 1000u;
}

inline void sleep_us(uint32_t us)
{
    host_time_us += us;
}
