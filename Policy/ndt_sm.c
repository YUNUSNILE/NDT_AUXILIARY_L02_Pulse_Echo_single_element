/* NDT application state machine.
 *
 * The event ring is single-producer (ISR moves head) / single-consumer (main
 * loop moves tail), so it needs no critical section. Keeping that true is why
 * trigger_due() and the thermal check are polled inline, never posted. */

#include <stddef.h>
#include "ndt_sm.h"

#define QDEPTH  NDT_EVENT_QUEUE_DEPTH
#define QMASK   (QDEPTH - 1u)

#if (QDEPTH & QMASK) != 0u
#error "NDT_EVENT_QUEUE_DEPTH must be a power of two"
#endif

typedef struct {
    uint16_t id;
    uint16_t arg;
} sm_event_t;

static sm_event_t       s_queue[QDEPTH];
static volatile uint16_t s_head    = 0u;   /* producer (ISR) */
static volatile uint16_t s_tail    = 0u;   /* consumer (main loop) */
static volatile uint16_t s_dropped = 0u;

static ndt_sm_hooks_t   s_hk;
static ndt_state_t      s_state       = NDT_ST_IDLE;
static uint32_t         s_lastBlinkMs = 0u;
static uint16_t         s_fireCh      = 0u;

static bool q_pop(sm_event_t *out)
{
    uint16_t tail = s_tail;

    if (tail == s_head) { return false; }
    *out   = s_queue[tail];
    s_tail = (uint16_t)((tail + 1u) & QMASK);
    return true;
}

bool ndt_sm_post(ndt_event_id_t id, uint16_t arg)
{
    uint16_t head = s_head;
    uint16_t next = (uint16_t)((head + 1u) & QMASK);

    if (next == s_tail) {                 /* full — drop, never block */
        s_dropped++;
        return false;
    }
    s_queue[head].id  = (uint16_t)id;
    s_queue[head].arg = arg;
    s_head            = next;             /* publish last */
    return true;
}

static uint32_t now_ms(void)
{
    return (s_hk.millis != NULL) ? s_hk.millis() : 0u;
}

/* Wrap-safe elapsed comparison. */
static bool elapsed(uint32_t since, uint32_t period)
{
    return (uint32_t)(now_ms() - since) >= period;
}

/* Only ever called from IDLE, so there is no "busy" case to arbitrate; a
 * command arriving mid-sweep just waits in the queue. */
static void accept_trigger(uint16_t cmd_id)
{
    s_state  = NDT_ST_FIRE;
    s_fireCh = 0u;

    if (s_hk.fire_begin != NULL) { s_hk.fire_begin(cmd_id); }
}

/* Called between shots, so the pulser is in a known state. */
static void abort_to_thermal(void)
{
    if (s_hk.fire_end != NULL)         { s_hk.fire_end(true); }
    if (s_hk.on_thermal_enter != NULL) { s_hk.on_thermal_enter(); }
    s_state       = NDT_ST_THERMAL_FAULT;
    s_lastBlinkMs = now_ms();
}

void ndt_sm_init(const ndt_sm_hooks_t *hooks)
{
    if (hooks != NULL) { s_hk = *hooks; }

    s_head        = 0u;
    s_tail        = 0u;
    s_dropped     = 0u;
    s_state       = NDT_ST_IDLE;
    s_fireCh      = 0u;
    s_lastBlinkMs = now_ms();
}

static void step_idle(void)
{
    sm_event_t ev;
    uint16_t   cmd_id = 0u;

    /* Thermal flag outranks anything queued. */
    if ((s_hk.thermal_fault != NULL) && s_hk.thermal_fault()) {
        if (s_hk.on_thermal_enter != NULL) { s_hk.on_thermal_enter(); }
        s_state       = NDT_ST_THERMAL_FAULT;
        s_lastBlinkMs = now_ms();
        return;
    }

    /* Un-commanded sources supply their own command ID; 0 if there is none. */
    if ((s_hk.trigger_due != NULL) && s_hk.trigger_due(&cmd_id)) {
        accept_trigger(cmd_id);
        return;
    }

    /* Events are consumed only here, so a mid-sweep command waits rather than
     * being lost; it is dropped only on queue overflow. */
    if (!q_pop(&ev)) { return; }

    switch ((ndt_event_id_t)ev.id)
    {
        case NDT_EV_TRIGGER:
            accept_trigger(ev.arg);
            break;

        case NDT_EV_STORE_SAVE:
            s_state = NDT_ST_STORE_OP;
            if (s_hk.store_save != NULL) { s_hk.store_save(ev.arg); }
            s_state = NDT_ST_IDLE;
            break;

        case NDT_EV_STORE_LOAD:
            s_state = NDT_ST_STORE_OP;
            if (s_hk.store_load != NULL) { s_hk.store_load(ev.arg); }
            s_state = NDT_ST_IDLE;
            break;

        case NDT_EV_SET_BURST:
            if (s_hk.set_burst_cycles != NULL) {
                s_hk.set_burst_cycles(ev.arg);
            }
            break;

        case NDT_EV_SET_THRESHOLD:
            if (s_hk.set_threshold != NULL) {
                s_hk.set_threshold(ev.arg);
            }
            break;

        case NDT_EV_CLEAR_FAULT:
        default:
            break;
    }
}

void ndt_sm_step(void)
{
    /* Every state: the main loop is the only context that can prove progress.
     * The acquisition ISR also services it, but only on PPB events. */
    if (s_hk.service_watchdog != NULL) { s_hk.service_watchdog(); }

    switch (s_state)
    {
        case NDT_ST_IDLE:
            step_idle();
            break;

        case NDT_ST_FIRE:
            /* Rails are checked once per sweep, not once per element. */
            if ((s_hk.supplies_ok != NULL) && s_hk.supplies_ok()) {
                s_state = NDT_ST_FIRE_CH;
            } else {
                if (s_hk.fire_end != NULL)         { s_hk.fire_end(true); }
                if (s_hk.on_voltage_fault != NULL) { s_hk.on_voltage_fault(); }
                s_state = NDT_ST_VOLTAGE_FAULT;
            }
            break;

        case NDT_ST_FIRE_CH:
            /* Between shots: an over-temp pulser must not fire the rest. */
            if ((s_hk.thermal_fault != NULL) && s_hk.thermal_fault()) {
                abort_to_thermal();
                break;
            }

            if (s_hk.fire_channel != NULL) {
                /* Blocking: up to 40 ms listen plus the ~97 ms record save. */
                s_hk.fire_channel(s_fireCh);
            }
            s_fireCh++;

            if (s_fireCh >= NDT_CH_COUNT) {
                if (s_hk.fire_end != NULL) { s_hk.fire_end(false); }
                s_state = NDT_ST_DATA_READY;
            }
            break;

        case NDT_ST_DATA_READY:
            if (s_hk.after_capture != NULL) { s_hk.after_capture(); }
            s_state = NDT_ST_IDLE;
            break;

        case NDT_ST_VOLTAGE_FAULT:
            /* Not latched: the master retries with another trigger. */
            s_state = NDT_ST_IDLE;
            break;

        case NDT_ST_THERMAL_FAULT:

            if (elapsed(s_lastBlinkMs, NDT_THERMAL_BLINK_MS)) {
                s_lastBlinkMs = now_ms();
                if (s_hk.thermal_blink != NULL) { s_hk.thermal_blink(); }
            }
#if (NDT_THERMAL_LATCHED == 0)
            if ((s_hk.thermal_fault == NULL) || !s_hk.thermal_fault()) {
                s_state = NDT_ST_IDLE;
            }
#endif
            break;

        case NDT_ST_STORE_OP:
        default:
            s_state = NDT_ST_IDLE;
            break;
    }
}

ndt_state_t ndt_sm_state(void)       { return s_state; }
bool ndt_sm_is_idle(void)            { return s_state == NDT_ST_IDLE; }
uint16_t ndt_sm_fire_channel(void)   { return s_fireCh; }
uint16_t ndt_sm_dropped(void)        { return s_dropped; }
