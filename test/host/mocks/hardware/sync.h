#pragma once

#include <stdint.h>

inline uint next_striped_spin_lock_num()
{
    return 16;
}

inline void __dmb() {}
