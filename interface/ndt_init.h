/**
 * @file  ndt_init.h
 * @brief Composition root for the board: brings the ports up in dependency
 *        order, and owns the state they share.
 *
 * This file used to BE the hardware layer — timers, the watchdog, the tone
 * burst, the ADC tap measurement and the receive retarget all lived in
 * ndt_init.c. They now sit behind the ports in Hal/, and what is left here is
 * the wiring: which adapter is brought up when, and the handful of buffers
 * that several modules read.
 *
 * Nothing in this header names a vendor. If you are looking for registers,
 * they are in the Hal/ adapters: mcu_f28002x.c, afe_f28002x.c and
 * pulser_max14808.c.
 *
 * Layering:
 *   main.c
 *     -> ndt_init.c          (this: order of bring-up, shared buffers)
 *       -> Hal/ndt_mcu.h     clocks, timebase, GPIO, watchdog
 *       -> Hal/ndt_afe.h     amplifier enable/gain, supply taps, RX select
 *       -> Hal/ndt_pulser.h  HV, T/R state, tone burst, over-temperature
 *       -> Hal/ndt_nvm.h     EEPROM chip + transport -> record store
 */

#ifndef NDT_INIT_H
#define NDT_INIT_H

#include <stdbool.h>
#include <stdint.h>
#include "Policy/ndt_config.h"
#include "ndt_store.h"
#include "ndt_log.h"

/* ═══════════════════════════════════════════════════════════════════════════
 * Shared state
 *
 * Concurrency note: every write below happens in main-loop context. The I2CB
 * ISR only reads these buffers (through the descriptor it was given), so the
 * read-modify-write on g_statusFlags has a single writer and needs no guard.
 * Keep it that way when adding features.
 * ═══════════════════════════════════════════════════════════════════════════ */

extern volatile uint16_t g_voltBuf[NUM_TAPS];
extern volatile uint16_t g_statusFlags;

/** Pre-serialised sweep-summary stream for I2CB cmd 0x09 (byte values). */
extern volatile uint16_t g_summaryStream[NDT_SUMMARY_STREAM_LEN];

/** Pre-serialised info stream for the record now in RAM (cmd 0x0A). */
extern volatile uint16_t g_infoStream[NDT_INFO_STREAM_LEN];

/** One fetched log entry, for I2CB cmd 0x0E (byte values).
 *
 * Unlike g_infoStream, which the ISR serialises itself, this is filled by the
 * main loop when a 0x0D fetch is served — the fill reads the EEPROM, which the
 * ISR must not do. The ISR only ever reads this buffer. */
extern volatile uint16_t g_logStream[NDT_LOG_STREAM_LEN];

/* ═══════════════════════════════════════════════════════════════════════════
 * API
 * ═══════════════════════════════════════════════════════════════════════════ */

/**
 * Bring up every port, in dependency order: MCU (clocks, pinmux, timers),
 * analog front end, pulser, acquisition, record store, I2CB slave, and
 * finally the watchdog.
 *
 * Does not enable global interrupts — the caller does that once the state
 * machine is wired, because the I2CB ISR posts requests into it.
 */
void NDT_initAll(void);

#endif /* NDT_INIT_H */
