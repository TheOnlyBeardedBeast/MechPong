#pragma once

#include <stdlib.h>

typedef struct critical_section
{
    int lock;
} critical_section_t;

inline void critical_section_init(critical_section_t *crit_sec)
{
    crit_sec->lock = 0;
}

inline void critical_section_init_with_lock_num(critical_section_t *crit_sec,
                                                unsigned int)
{
    crit_sec->lock = 0;
}

inline void critical_section_deinit(critical_section_t *crit_sec)
{
    crit_sec->lock = 0;
}

inline void critical_section_enter_blocking(critical_section_t *crit_sec)
{
    // The real implementation is non-reentrant. Abort instead of hanging so a
    // recursive lock shows up as an immediate host-test failure.
    if (crit_sec->lock != 0)
    {
        abort();
    }
    crit_sec->lock = 1;
}

inline void critical_section_exit(critical_section_t *crit_sec)
{
    crit_sec->lock = 0;
}
