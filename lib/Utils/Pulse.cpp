#include "Pulse.hpp"

#include <hardware/pio_instructions.h>

namespace
{
uint16_t instructions[PULSE_PROGRAM_LENGTH];
bool built = false;

void build()
{
    if (built)
    {
        return;
    }

    // Command word: bit 0 = direction, bits 31:1 = delay in microseconds.
    instructions[0] = (uint16_t)pio_encode_pull(false, true);              // pull block
    instructions[1] = (uint16_t)pio_encode_out(pio_y, 1);                  // out y, 1
    instructions[2] = (uint16_t)pio_encode_out(pio_x, 31);                 // out x, 31
    instructions[3] = (uint16_t)pio_encode_mov(pio_pins, pio_y);           // mov pins, y
    instructions[4] = (uint16_t)(pio_encode_nop() | pio_encode_delay(3));  // DIR setup, 5 us
    instructions[5] = (uint16_t)pio_encode_set(pio_pins, 1);               // STEP high
    instructions[6] = (uint16_t)(pio_encode_nop() | pio_encode_delay(3));  // pulse, 5 us
    instructions[7] = (uint16_t)pio_encode_set(pio_pins, 0);               // STEP low
    instructions[8] = (uint16_t)pio_encode_irq_set(true, 0);               // irq nowait 0 rel
    instructions[9] = (uint16_t)pio_encode_jmp_x_dec(9);                   // jmp x--, delay
    instructions[10] = (uint16_t)pio_encode_jmp(0);                        // jmp loop

    built = true;
}
} // namespace

const pio_program_t *pulseProgram()
{
    build();

    static pio_program_t program = {
        instructions,
        PULSE_PROGRAM_LENGTH,
        -1,
        0,
    };

    return &program;
}
