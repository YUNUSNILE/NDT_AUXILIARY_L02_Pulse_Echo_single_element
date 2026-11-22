/* Trigger arbitration — the only file that branches on NDT_TRIGGER_SOURCE. */

#include <stddef.h>
#include "ndt_trigger.h"
#include "ndt_sm.h"

#if (NDT_TRIGGER_SOURCE != NDT_TRIG_I2C) && \
    (NDT_TRIGGER_SOURCE != NDT_TRIG_PERIODIC) && \
    (NDT_TRIGGER_SOURCE != NDT_TRIG_BOTH)
#error "NDT_TRIGGER_SOURCE must be NDT_TRIG_I2C, NDT_TRIG_PERIODIC or NDT_TRIG_BOTH"
#endif

#define TRIG_ACCEPTS_COMMAND \
    ((NDT_TRIGGER_SOURCE == NDT_TRIG_I2C) || (NDT_TRIGGER_SOURCE == NDT_TRIG_BOTH))

#define TRIG_ACCEPTS_PERIODIC \
    ((NDT_TRIGGER_SOURCE == NDT_TRIG_PERIODIC) || (NDT_TRIGGER_SOURCE == NDT_TRIG_BOTH))

#if TRIG_ACCEPTS_PERIODIC
static ndt_trig_millis_fn s_millis      = NULL;
static uint32_t           s_lastTrigMs  = 0u;
#endif

void ndt_trigger_init(ndt_trig_millis_fn millis)
{
#if TRIG_ACCEPTS_PERIODIC
    s_millis     = millis;
    s_lastTrigMs = (millis != NULL) ? millis() : 0u;
#else
    (void)millis;
#endif
}

bool ndt_trigger_due(uint16_t *cmd_id)
{
#if TRIG_ACCEPTS_PERIODIC
    uint32_t now;

    if ((s_millis == NULL) || (cmd_id == NULL)) { return false; }

    now = s_millis();

    /* wrap-safe across the 32-bit millisecond rollover */
    if ((uint32_t)(now - s_lastTrigMs) < NDT_TRIG_PERIOD_MS) { return false; }

    /* stamped before the shots run: the period is between sweep STARTS */
#if (NDT_TRIG_SKIP_MISSED != 0)
    s_lastTrigMs = now;
#else
    /* advance by whole periods, so an overrun of several terminates here */
    do {
        s_lastTrigMs += NDT_TRIG_PERIOD_MS;
    } while ((uint32_t)(now - s_lastTrigMs) >= NDT_TRIG_PERIOD_MS);
#endif

    *cmd_id = 0u;
    return true;
#else
    (void)cmd_id;
    return false;
#endif
}

void ndt_trigger_command(uint16_t cmd_id)
{
#if TRIG_ACCEPTS_COMMAND
    /* called from the I2CB ISR; a full queue drops rather than blocks */
    (void)ndt_sm_post(NDT_EV_TRIGGER, cmd_id);
#else
    (void)cmd_id;
#endif
}
