#ifndef XL330_DRIVER_CHECK_H
#define XL330_DRIVER_CHECK_H
#include <stdbool.h>
#include <stdint.h>
#define DRV_FAULT_RUN 51u
typedef struct { uint32_t checked, lows; uint16_t run, run_max; } drv_check;
/* fast19 driver fault check (1156 bit 1), once per tick: PA12 is the STSPIN250 EN\FAULT net that PA11 (the gate)
 * drives. A tick with the gate high counts; a low PA12 then extends the run and a high one ends it; a gate-low tick ends
 * it uncounted. True at a run of DRV_FAULT_RUN (51 lows = 25.5 ms). The net follows PA11 a tick late,
 * so each gate re-rise reads one low. Counters saturate. */
static inline bool drv_check_tick(drv_check *c, bool gate_high, bool pa12_low)
{
    if (!gate_high) { c->run = 0u; return false; }
    if (c->checked != UINT32_MAX) c->checked++;
    if (!pa12_low) { c->run = 0u; return false; }
    if (c->lows != UINT32_MAX) c->lows++;
    if (c->run != 0xffffu) c->run++;
    if (c->run > c->run_max) c->run_max = c->run;
    return c->run >= DRV_FAULT_RUN;
}
#endif
