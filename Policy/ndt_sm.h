/**
 * @file  ndt_sm.h
 * @brief NDT application state machine — policy, separated from hardware.
 *
 * Ownership rules that make this safe:
 *
 *   - The state variable lives inside ndt_sm.c and is written by exactly one
 *     context: whoever calls ndt_sm_step() (the main loop). No ISR touches it.
 *   - Interrupts influence the machine only by posting events into a
 *     lock-free ring: ndt_sm_post() is the ISR-side entry point and is the
 *     ONLY producer. The step function is the only consumer.
 *   - Everything that touches a register is reached through ndt_sm_hooks_t,
 *     supplied by main.c. The state machine therefore compiles and reasons
 *     without driverlib.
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
    NDT_EV_CLEAR_FAULT     /**< Attempt to leave a latched fault state       */
} ndt_event_id_t;

/* ── Hooks: everything the machine needs from the board ──────────────────── */
typedef struct {
    /** Free-running millisecond counter. Must be monotonic; wrap is handled. */
    uint32_t (*millis)(void);

    /** Service the watchdog. Called at the top of every step. */
    void (*service_watchdog)(void);

    /** True when an un-commanded sweep is due (periodic schedule, button,
     *  …). Polled in IDLE only, main-loop context, so an implementation may
     *  NOT post into the event queue — that would break the single-producer
     *  rule above. Sets @p cmd_id to the ID the sweep's records carry.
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
 * @note  Call before interrupts are enabled: the event queue must be empty
 *        before the first producer can run.
 */
void ndt_sm_init(const ndt_sm_hooks_t *hooks);

/**
 * @brief Post an event. ISR-safe, non-blocking, never spins.
 * @return false if the queue was full and the event was dropped.
 * @warning Single-producer only. Post from interrupt context; the main loop
 *          must not post, or the lock-free ring loses its guarantee.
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

/** @brief Count of events dropped because the queue was full (diagnostic). */
uint16_t ndt_sm_dropped(void);

#ifdef __cplusplus
}
#endif

#endif /* NDT_SM_H */
