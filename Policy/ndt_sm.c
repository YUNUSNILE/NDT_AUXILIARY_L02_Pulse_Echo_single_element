#include <stddef.h>
#include "ndt_sm.h"

static volatile uint16_t s_req[NDT_EV_COUNT];
static volatile uint16_t s_reqArg[NDT_EV_COUNT];

static volatile uint16_t s_ignoredPost  = 0u;
static volatile uint16_t s_ignoredStale = 0u;

static ndt_sm_hooks_t       s_hk; //note3 review source
static volatile ndt_state_t s_state       = NDT_ST_IDLE;
static uint32_t             s_lastBlinkMs = 0u;
static uint16_t             s_fireCh      = 0u;

static uint32_t             s_faultEnterMs = 0u;

static bool ev_is_config(ndt_event_id_t id)
{
    return (id == NDT_EV_SET_BURST) || (id == NDT_EV_SET_THRESHOLD);
}

static bool req_take(ndt_event_id_t id, uint16_t *arg)
{
    if (s_req[id] == 0u) { return false; }

    *arg      = s_reqArg[id];
    s_req[id] = 0u;
    return true;
}

bool ndt_sm_post(ndt_event_id_t id, uint16_t arg)
{
    if ((uint16_t)id >= (uint16_t)NDT_EV_COUNT) { return false; }

    if (!ev_is_config(id) && (s_state != NDT_ST_IDLE)) {
        s_ignoredPost++;
        return false;
    }

    s_reqArg[id] = arg;
    s_req[id]    = 1u;
    return true;
}

static uint32_t now_ms(void)
{
    return (s_hk.millis != NULL) ? s_hk.millis() : 0u;
}

static bool elapsed(uint32_t since, uint32_t period)
{
    return (uint32_t)(now_ms() - since) >= period;
}

static void accept_trigger(uint16_t cmd_id)
{
    s_state  = NDT_ST_FIRE;
    s_fireCh = 0u;

    if (s_hk.fire_begin != NULL) { s_hk.fire_begin(cmd_id); }
}

static void abort_to_thermal(void)
{
    if (s_hk.fire_end != NULL)         { s_hk.fire_end(true); }
    if (s_hk.on_thermal_enter != NULL) { s_hk.on_thermal_enter(); }
    s_state        = NDT_ST_THERMAL_FAULT;
    s_lastBlinkMs  = now_ms();
    s_faultEnterMs = s_lastBlinkMs;

    if (s_hk.on_event != NULL) {
        s_hk.on_event(NDT_LOGEV_THERMAL_ENTER, s_fireCh);
    }
}

void ndt_sm_init(const ndt_sm_hooks_t *hooks)
{
    uint16_t i;

    if (hooks != NULL) { s_hk = *hooks; }

    for (i = 0u; i < (uint16_t)NDT_EV_COUNT; i++) {
        s_req[i]    = 0u;
        s_reqArg[i] = 0u;
    }

    s_ignoredPost  = 0u;
    s_ignoredStale = 0u;
    s_state        = NDT_ST_IDLE;
    s_fireCh       = 0u;
    s_lastBlinkMs  = now_ms();
    s_faultEnterMs = s_lastBlinkMs;
}

static void apply_config(void)
{
    uint16_t arg;

    if (req_take(NDT_EV_SET_BURST, &arg)) {
        if (s_hk.set_burst_cycles != NULL) { s_hk.set_burst_cycles(arg); }
    }

    if (req_take(NDT_EV_SET_THRESHOLD, &arg)) {
        if (s_hk.set_threshold != NULL) { s_hk.set_threshold(arg); }
    }
}

static void discard_actions(void)
{
    uint16_t i;

    for (i = 0u; i < (uint16_t)NDT_EV_COUNT; i++) {
        if (ev_is_config((ndt_event_id_t)i)) { continue; }

        if (s_req[i] != 0u) {
            s_req[i] = 0u;
            s_ignoredStale++;
        }
    }
}

static void step_idle(void)
{
    uint16_t cmd_id = 0u;
    uint16_t arg;

    if ((s_hk.thermal_fault != NULL) && s_hk.thermal_fault()) {
        if (s_hk.on_thermal_enter != NULL) { s_hk.on_thermal_enter(); }
        s_state        = NDT_ST_THERMAL_FAULT;
        s_lastBlinkMs  = now_ms();
        s_faultEnterMs = s_lastBlinkMs;

        if (s_hk.on_event != NULL) {
            s_hk.on_event(NDT_LOGEV_THERMAL_ENTER, NDT_LOG_CH_NONE);
        }
        return;
    }

    if ((s_hk.trigger_due != NULL) && s_hk.trigger_due(&cmd_id)) {
        accept_trigger(cmd_id);
        return;
    }

    if (req_take(NDT_EV_LOG_READ, &arg)) {
        s_state = NDT_ST_STORE_OP;
        if (s_hk.log_read != NULL) { s_hk.log_read(arg); }
        s_state = NDT_ST_IDLE;
        return;
    }

    if (req_take(NDT_EV_STORE_LOAD, &arg)) {
        s_state = NDT_ST_STORE_OP;
        if (s_hk.store_load != NULL) { s_hk.store_load(arg); }
        s_state = NDT_ST_IDLE;
        return;
    }

    if (req_take(NDT_EV_STORE_SAVE, &arg)) {
        s_state = NDT_ST_STORE_OP;
        if (s_hk.store_save != NULL) { s_hk.store_save(arg); }
        s_state = NDT_ST_IDLE;
        return;
    }

    if (req_take(NDT_EV_TRIGGER, &arg)) {
        accept_trigger(arg);
    }
}

void ndt_sm_step(void)
{
    if (s_hk.service_watchdog != NULL) { s_hk.service_watchdog(); }

    apply_config();

    if (s_state != NDT_ST_IDLE) { discard_actions(); }

    switch (s_state)
    {
        case NDT_ST_IDLE:
            step_idle();
            break;

        case NDT_ST_FIRE:
            if ((s_hk.supplies_ok != NULL) && s_hk.supplies_ok()) {
                s_state = NDT_ST_FIRE_CH;
            } else {
                if (s_hk.fire_end != NULL)         { s_hk.fire_end(true); }
                if (s_hk.on_voltage_fault != NULL) { s_hk.on_voltage_fault(); }
                s_state        = NDT_ST_VOLTAGE_FAULT;
                s_faultEnterMs = now_ms();

                if (s_hk.on_event != NULL) {
                    s_hk.on_event(NDT_LOGEV_VOLTAGE_FAULT, 0u);
                }
            }
            break;

        case NDT_ST_FIRE_CH:
            if ((s_hk.thermal_fault != NULL) && s_hk.thermal_fault()) {
                abort_to_thermal();
                break;
            }

            if (s_hk.fire_channel != NULL) {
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

            if (s_hk.on_event != NULL) {
                s_hk.on_event(NDT_LOGEV_SWEEP_DONE, 0u);
            }
            break;

        case NDT_ST_VOLTAGE_FAULT:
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

                if (s_hk.on_event != NULL) {
                    uint32_t dwell = (uint32_t)(now_ms() - s_faultEnterMs)
                                     / 100u;
                    if (dwell > 0xFFu) { dwell = 0xFFu; }

                    s_hk.on_event(NDT_LOGEV_THERMAL_LEAVE, (uint16_t)dwell);
                }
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
uint16_t ndt_sm_ignored(void)        { return (uint16_t)(s_ignoredPost +
                                                           s_ignoredStale); }
