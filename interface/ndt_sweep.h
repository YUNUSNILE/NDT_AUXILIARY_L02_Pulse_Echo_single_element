/**
 * @file  ndt_sweep.h
 * @brief Sweep orchestration — supplies the state machine's hook table.
 *
 * ndt_sm.c is written to compile without driverlib: it reaches hardware only
 * through ndt_sm_hooks_t. This module fills that table in, translating the
 * machine's abstract vocabulary ("fire this channel", "a sweep ended") into
 * this board's concrete sequence of port and service calls.
 *
 * Splitting it out of main.c keeps the two jobs apart:
 *
 *   main.c       WIRING — who is connected to what, and the loop.
 *   ndt_sweep.c  BEHAVIOUR — what a shot actually does, in what order,
 *                and what happens when a step of it fails.
 *
 * Changing what a sweep DOES is a change here. Changing what the board IS
 * made of is a change in Hardware/. Changing WHEN it fires is ndt_trigger.c.
 */

#ifndef NDT_SWEEP_H
#define NDT_SWEEP_H

#include "Policy/ndt_sm.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief The hook table for this board.
 *
 * Statically initialised, so it is valid before main() runs and needs no
 * init call of its own. Pass straight to ndt_sm_init().
 */
const ndt_sm_hooks_t *ndt_sweep_hooks(void);

#ifdef __cplusplus
}
#endif

#endif /* NDT_SWEEP_H */
