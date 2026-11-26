/**
 * @file  ndt_sm.h
 * @brief NDT application state machine — policy, separated from hardware.
 *
 * Ownership rules that make this safe:
 *
 *   - The state variable lives inside ndt_sm.c and is written by exactly one
 *     context: whoever calls ndt_sm_step() (the main loop). An ISR only reads
 *     it, through ndt_sm_post().
 *   - Interrupts influence the machine only by latching a request:
 *     ndt_sm_post() is the ISR-side entry point and is the ONLY producer. The
 *     step function is the only consumer.
 *   - Everything that touches a register is reached through ndt_sm_hooks_t,
 *     supplied by main.c. Hooks are called from ndt_sm_step() only, never
 *     from ndt_sm_post(). The state machine therefore compiles and reasons
 *     without driverlib.
 *
 * ── Requests are ignored when the board is busy, never queued ─────────────
 * There is no event queue. Each event is one flag plus one argument word, and
 * the board either can serve it now or does not serve it at all:
 *
 *   - TRIGGER, STORE_SAVE, STORE_LOAD and LOG_READ need the pulser or the
 *     EEPROM, so they are accepted only while the machine is IDLE. One that
 *     arrives during a sweep or a fault is discarded and counted by
 *     ndt_sm_ignored(), which also raises STATUS_CMD_IGNORED for the sweep.
 *     A master that wants a sweep during a sweep must poll and retry.
 *   - SET_BURST and SET_THRESHOLD touch no such precondition, so they are
 *     applied in every state, at the top of the next ndt_sm_step().
 *
 * A repeat of the SAME event before it is consumed keeps the newer argument;
 * different events never displace one another. The consumer clears a flag
 * before acting on it, so a re-post that lands inside a hook call survives —
 * that is what keeps the handoff free of a critical section.
 *
 * Consequence for reconfiguration: this file contains no trigger policy at
 * all. A commanded sweep arrives as NDT_EV_TRIGGER from the ISR; an
 * un-commanded one arrives through the trigger_due() hook, polled in IDLE.
 * The machine cannot tell them apart and does not try to. Which sources are
 * live is decided entirely in ndt_trigger.c, selected by NDT_TRIGGER_SOURCE
 * in ndt_config.h — see that file before adding a source here.
 *
 * ── Why the sweep is stepped a channel at a time ──────────────────────────
 * A pulse-echo sweep is eight strictly serial shots of up to ~138 ms each —
 * a listen window bounded by the 40 ms time-of-flight deadline, then ~97 ms
 * of EEPROM page writes to store that channel's record. Running them inside
 * one hook call would block the loop for well over a second; instead
 * NDT_ST_FIRE_CH fires exactly one element per ndt_sm_step(). The
 * serialisation is still structural — fire_channel() does not return until
 * that element's window has closed AND its record is stored — but the loop
 * gets a turn between shots, which is where the watchdog is serviced and
 * where an over-temperature pulser is caught part-way through a sweep
 * instead of a second later.
 */

#ifndef NDT_SM_H
#define NDT_SM_H

#include <stdint.h>
#include <stdbool.h>
#include "ndt_config.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ── States ──────────────────────────────────────────────────────────────── */
typedef enum {
    NDT_ST_IDLE = 0,       /**< Waiting for an event                         */
    NDT_ST_FIRE,           /**< Rails checked, sweep opened                  */
    NDT_ST_FIRE_CH,        /**< One element per step, 0..NDT_CH_COUNT-1      */
    NDT_ST_DATA_READY,     /**< Sweep complete; housekeeping                 */
    NDT_ST_STORE_OP,       /**< EEPROM save/load running                     */
    NDT_ST_THERMAL_FAULT,  /**< MAX14808 over-temperature                    */
    NDT_ST_VOLTAGE_FAULT   /**< Supply rail(s) out of range                  */
} ndt_state_t;

/* ── Events ──────────────────────────────────────────────────────────────── */
typedef enum {
    NDT_EV_TRIGGER = 0,    /**< Fire a sweep          (arg = command ID)     */
    NDT_EV_STORE_SAVE,     /**< Save current sweep    (arg = command ID)     */
    NDT_EV_STORE_LOAD,     /**< Load a record by slot (arg = slot)           */
    NDT_EV_SET_BURST,      /**< Change burst length   (arg = cycles, raw)    */
    NDT_EV_SET_THRESHOLD,  /**< Change PPB trip level (arg = counts, raw)    */
    NDT_EV_LOG_READ,       /**< Fetch one log entry   (arg = index, 0=newest)*/
    NDT_EV_COUNT           /**< Sentinel: sizes the pending-request table    */
} ndt_event_id_t;

/* NDT_EV_CLEAR_FAULT was removed here rather than left dead. Nothing posted
 * it, nothing consumed it, and no I2CB opcode mapped to it — but it was
 * classified as an ACTION, so anything that ever did post it would have been
 * swept up by discard_actions() and counted in ndt_sm_ignored(). That is
 * harmless while nobody can see the count; it stops being harmless now that
 * STATUS_CMD_IGNORED puts the count on the wire, because bit 14 would fire
 * for a command no master sent. Re-add it when something actually posts it.
 * There is no latched state to clear today in any case: NDT_THERMAL_LATCHED
 * is 0, so the thermal state self-clears when THP releases. */

/* ── Hooks: everything the machine needs from the board ──────────────────── */
typedef struct {
    /** Free-running millisecond counter. Must be monotonic; wrap is handled. */
    uint32_t (*millis)(void);

    /** Service the watchdog. Called at the top of every step. */
    void (*service_watchdog)(void);

    /** True when an un-commanded sweep is due (periodic schedule, button,
     *  …). Polled in IDLE only, main-loop context, so an implementation may
     *  NOT call ndt_sm_post() — that would break the single-producer rule
     *  above. Sets @p cmd_id to the ID the sweep's records carry.
     *  NULL when the build has no such source. */
    bool (*trigger_due)(uint16_t *cmd_id);

    /** True while the pulser reports over-temperature (THP low). */
    bool (*thermal_fault)(void);

    /** Sample the supply taps; return true when every rail is in range.
     *  Implementation is expected to update the board status word itself. */
    bool (*supplies_ok)(void);

    /** Open a sweep: HV on, clear the record metadata, tag it with @p cmd_id. */
    void (*fire_begin)(uint16_t cmd_id);

    /** Blocking (~38 ms): burst on @p ch, switch to receive, listen out the
     *  full window. Must not return before the window has closed. */
    void (*fire_channel)(uint16_t ch);

    /** Close a sweep: HV off, pulser back to its ready state. @p aborted is
     *  true when the sweep stopped before the last element fired. */
    void (*fire_end)(bool aborted);

    /** Post-sweep housekeeping: publish the summary, mark data valid. */
    void (*after_capture)(void);

    /** Rails were bad: HV off, flag the fault. */
    void (*on_voltage_fault)(void);

    /** Entering the thermal state: HV off, TX disable, latch the flag. */
    void (*on_thermal_enter)(void);

    /** Called at NDT_THERMAL_BLINK_MS intervals while in the thermal state. */
    void (*thermal_blink)(void);

    /** Record one notable event in the diagnostic log.
     *
     * Called from ndt_sm_step() only, and ONLY AFTER the safety hook for that
     * transition has returned AND the state variable has been written. The
     * implementation may block for ~5 ms (up to ~32 ms if the device NACKs),
     * so it must never sit between a fault being detected and HV coming down.
     *
     * That ordering is the whole reason this is a separate hook rather than a
     * line inside on_thermal_enter(): here it is a property of the control
     * flow, which a later edit cannot quietly reorder.
     *
     * @p event is an NDT_LOGEV_* id from ndt_config.h; @p detail is
     * event-specific and may be 0. NULL when the build keeps no log. */
    void (*on_event)(uint16_t event, uint16_t detail);

    /** Serve one log-entry fetch into the board's log stream. Blocking, ~1 ms.
     *  Called from step_idle() with the machine parked in NDT_ST_STORE_OP,
     *  exactly as store_load is — an EEPROM read cannot happen in the I2CB
     *  ISR, which shares this unlocked transport with the record store.
     *  @p index is 0 for the newest entry. NULL when the build keeps no log. */
    void (*log_read)(uint16_t index);

    /** Blocking EEPROM save of the current sweep / load of one slot. */
    void (*store_save)(uint16_t cmd_id);
    void (*store_load)(uint16_t slot);

    /** Apply a new burst length; the hook is responsible for clamping. */
    void (*set_burst_cycles)(uint16_t cycles);

    /** Apply a new PPB trip threshold; the hook is responsible for clamping. */
    void (*set_threshold)(uint16_t counts);
} ndt_sm_hooks_t;

/* ── API ─────────────────────────────────────────────────────────────────── */

/**
 * @brief Bind hooks and reset the machine to NDT_ST_IDLE.
 * @note  Call before interrupts are enabled: the pending-request table must
 *        be clear before the first producer can run.
 */
void ndt_sm_init(const ndt_sm_hooks_t *hooks);

/**
 * @brief Post an event. ISR-safe, non-blocking, never spins, calls no hook.
 *
 * SET_BURST and SET_THRESHOLD are always accepted and take effect at the top
 * of the next ndt_sm_step(), whatever state the machine is in. TRIGGER,
 * STORE_SAVE, STORE_LOAD and LOG_READ are accepted only while IDLE.
 *
 * @return false if the event was ignored because the board was busy; the
 *         caller has nothing to retry with, so the count is read back later
 *         through ndt_sm_ignored() instead.
 * @warning Single-producer only. Post from interrupt context; the main loop
 *          must not post, or the flag handoff loses its guarantee.
 */
bool ndt_sm_post(ndt_event_id_t id, uint16_t arg);

/** @brief Run one iteration. Call from the main loop, unconditionally. */
void ndt_sm_step(void);

/** @brief Current state, for status reporting. */
ndt_state_t ndt_sm_state(void);

/** @brief True when the machine is idle and can accept work immediately. */
bool ndt_sm_is_idle(void);

/** @brief Channel the sweep is on, 0..NDT_CH_COUNT. Diagnostic. */
uint16_t ndt_sm_fire_channel(void);

/** @brief Count of events ignored because the board was not IDLE when they
 *         arrived (diagnostic). Config events are never counted here. */
uint16_t ndt_sm_ignored(void);

#ifdef __cplusplus
}
#endif

#endif /* NDT_SM_H */
