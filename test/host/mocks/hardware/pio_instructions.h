#pragma once

#include <stdint.h>

enum pio_src_dest
{
    pio_pins = 0,
    pio_x = 1,
    pio_y = 2,
};

inline uint32_t pio_encode_set(pio_src_dest, uint32_t)
{
    return 0;
}
