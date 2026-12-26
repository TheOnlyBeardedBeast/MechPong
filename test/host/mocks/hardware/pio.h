#pragma once

#include <stdint.h>
#include <stddef.h>

typedef struct pio_hw
{
    volatile uint32_t irq;
} *PIO;

typedef struct pio_sm_config
{
    int dummy;
} pio_sm_config;

typedef struct pio_program
{
    const uint16_t *instructions;
    uint8_t length;
    int8_t origin;
    uint8_t pio_version;
} pio_program_t;

enum pio_interrupt_source
{
    pis_interrupt0 = 0,
    pis_interrupt1 = 1,
    pis_interrupt2 = 2,
    pis_interrupt3 = 3,
};

inline pio_hw host_pio0{};
inline PIO pio0 = &host_pio0;

inline bool pio_sm_is_claimed(PIO, uint32_t) { return false; }
inline void pio_sm_claim(PIO, uint32_t) {}

inline pio_sm_config pio_get_default_sm_config()
{
    pio_sm_config config = {0};
    return config;
}

inline void sm_config_set_wrap(pio_sm_config *, uint32_t, uint32_t) {}
inline void sm_config_set_set_pins(pio_sm_config *, uint32_t, uint32_t) {}
inline void sm_config_set_out_pins(pio_sm_config *, uint32_t, uint32_t) {}
inline void sm_config_set_clkdiv(pio_sm_config *, float) {}
inline void pio_gpio_init(PIO, uint32_t) {}
inline void pio_sm_set_consecutive_pindirs(PIO, uint32_t, uint32_t, uint32_t, bool) {}
inline void pio_sm_init(PIO, uint32_t, uint32_t, const pio_sm_config *) {}
inline void pio_sm_set_enabled(PIO, uint32_t, bool) {}
inline void pio_sm_clear_fifos(PIO, uint32_t) {}
inline void pio_interrupt_clear(PIO, uint32_t) {}
inline void pio_sm_exec(PIO, uint32_t, uint32_t) {}
inline uint32_t host_pio_command_count = 0;
inline uint32_t host_pio_last_command = 0;
inline void pio_sm_put_blocking(PIO, uint32_t, uint32_t value)
{
    host_pio_last_command = value;
    host_pio_command_count++;
}
inline void pio_set_irq0_source_enabled(PIO, pio_interrupt_source, bool) {}

struct host_sio_hw
{
    volatile uint32_t gpio_set;
    volatile uint32_t gpio_clr;
    volatile uint32_t gpio_in;
};

inline host_sio_hw host_sio_instance{};
inline host_sio_hw *sio_hw = &host_sio_instance;
