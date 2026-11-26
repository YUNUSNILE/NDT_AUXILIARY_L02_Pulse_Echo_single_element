/**
 * @file  ndt_trigger.h
 * @brief Trigger arbitration — the single place that decides what may start
 *        a sweep.
 *
 * ndt_sm.c used to carry this as #if blocks on NDT_TRIGGER_SOURCE inside
 * step_idle(). That worked, but it put a board-level wiring choice in the
 * middle of the policy layer: adding a fourth source (a GPIO button, a CAN
 * frame) meant editing the state machine. Here, the state machine knows only
 * that *something* asked for a sweep, and this file decides who is allowed to
 * ask. Adding a source is a change to this file alone.
 *
 * ── The two paths, and why they differ ───────────────────────────────────
 * A trigger reaches the machine one of two ways, and the difference is not
 * cosmetic — it is forced by the single-producer rule on ndt_sm_post()
 * (see ndt_sm.h):
 *
 *   commanded  ndt_trigger_command() runs in the I2CB ISR and posts
 *              NDT_EV_TRIGGER. The ISR remains the ONLY producer, so the
 *              flag handoff keeps its guarantee. The post is refused outright
 *              if the machine is not IDLE — a commanded sweep is never held
 *              until the current one finishes.
 *
 *   periodic   ndt_trigger_due() is POLLED by the state machine in IDLE,
 *              main-loop context, and never posts. A timer ISR posting here
 *              would make it two-producer and break it. Being polled in IDLE
 *              is also what holds it to the same "busy means ignored" rule
 *              without any check of its own.
 *
 * Both end at the same place — NDT_ST_FIRE with a command ID — and the
 * machine cannot tell them apart. That is the point.
 */

#ifndef NDT_TRIGGER_H
#define NDT_TRIGGER_H

#include <stdint.h>
#include <stdbool.h>
#include "ndt_config.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Free-running millisecond counter, supplied by the board. */
typedef uint32_t (*ndt_trig_millis_fn)(void);

/**
 * @brief Bind the timebase and start the periodic schedule from now.
 * @note  Call before interrupts are enabled, so a command arriving on the
 *        first I2CB transaction already finds a usable module.
 *        @p millis may be NULL only when the periodic source is unused.
 */
void ndt_trigger_init(ndt_trig_millis_fn millis);

/**
 * @brief Is an un-commanded (periodic) sweep due?
 *
 * Bound to ndt_sm_hooks_t::trigger_due, so it is called from the main loop in
 * IDLE only. Returns false forever under NDT_TRIG_I2C — the schedule is
 * compiled out, not merely disabled.
 *
 * Restamps the schedule on the way out, honouring NDT_TRIG_SKIP_MISSED, so
 * the caller has nothing to remember.
 *
 * @param[out] cmd_id Command ID to stamp the sweep's records with. A periodic
 *                    sweep has no master command, so this is always 0.
 * @return true when the caller should start a sweep now.
 */
bool ndt_trigger_due(uint16_t *cmd_id);

/**
 * @brief A master commanded a sweep (I2CB 0x01). ISR-safe, non-blocking.
 *
 * Posts NDT_EV_TRIGGER when the build accepts commanded firing, and silently
 * drops it under NDT_TRIG_PERIODIC — periodic is exclusive, not additive, so
 * a master command must not be able to insert an extra sweep into a fixed
 * schedule. The drop happens here rather than in the state machine so that
 * "who may fire this board" is answerable from one file.
 *
 * Note this is a separate refusal from the machine's own: even when the build
 * accepts commands, the post is ignored unless the machine is IDLE. This
 * function decides WHO may fire; ndt_sm_post() decides WHETHER NOW.
 *
 * @param cmd_id 16-bit command ID; every record of the sweep is stamped with it.
 */
void ndt_trigger_command(uint16_t cmd_id);

#ifdef __cplusplus
}
#endif

#endif /* NDT_TRIGGER_H */
