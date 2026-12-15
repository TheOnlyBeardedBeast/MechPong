#pragma once

#define PIO0_IRQ_0 15

inline void (*host_pio_irq_handler)(void) = nullptr;

inline void irq_set_exclusive_handler(unsigned int, void (*handler)(void))
{
    host_pio_irq_handler = handler;
}
inline void irq_set_enabled(unsigned int, bool) {}
