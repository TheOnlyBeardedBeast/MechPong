#pragma once

#include <stdint.h>

// Controllable virtual clock shared by the host mocks.
inline uint32_t host_time_us = 0;

inline void host_reset_time()
{
    host_time_us = 0;
}

inline void host_advance_us(uint32_t us)
{
    host_time_us += us;
}

inline void host_set_millis(uint32_t ms)
{
    host_time_us = ms * 1000u;
}
