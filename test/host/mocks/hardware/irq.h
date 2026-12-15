#pragma once

#define PIO0_IRQ_0 15

inline void irq_set_exclusive_handler(unsigned int, void (*)(void)) {}
inline void irq_set_enabled(unsigned int, bool) {}
