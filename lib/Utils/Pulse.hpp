#pragma once

#include <hardware/pio.h>

/// @brief Number of instructions in the pulse program.
constexpr uint8_t PULSE_PROGRAM_LENGTH = 11;

/// @brief PIO program that drives DIR, pulses STEP and waits out the step
/// interval.
///
/// The instructions are encoded at runtime with the pico-sdk helpers, so the
/// build does not need a pioasm step. The program is position independent:
/// pio_add_program() relocates its JMP instructions. Load it once per PIO
/// block and use the returned offset for every stepper state machine.
///
/// Each state machine also needs:
///   - SET pin base = its STEP pin, count 1
///   - OUT pin base = its DIR pin, count 1
///   - wrap = offset .. offset + PULSE_PROGRAM_LENGTH - 1
///   - clock divider for 1 MHz
const pio_program_t *pulseProgram();
