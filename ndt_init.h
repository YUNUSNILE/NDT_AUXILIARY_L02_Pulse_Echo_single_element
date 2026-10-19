/**
 * @file  ndt_init.h
 * @brief Peripheral bring-up and the board-wide shared state.
 *
 * Everything that touches a register at start-up lives in ndt_init.c, and the
 * globals those peripherals own are declared here. main.c is left with the
 * state-machine hooks and main() — nothing else.
 *
 * Layering below this file:
 *   ndt_store.c -> m24m01e.c (chip) -> i2ca_eeprom.c (F280025 I2CA)
 */

#ifndef NDT_INIT_H
#define NDT_INIT_H

#include <stdbool.h>
#include <stdint.h>
#include "ndt_config.h"
#include "ndt_store.h"
#include "max14808.h"
#include "m24m01e.h"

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

extern max14808_dev_t g_pulser;
extern m24m01e_t      g_eeprom;
extern ndt_store_t    g_store;

/* ═══════════════════════════════════════════════════════════════════════════
 * API
 * ═══════════════════════════════════════════════════════════════════════════ */

/**
 * Bring up every peripheral, in dependency order: device clocks, SysConfig
 * pinmux/ADC/PPB, timers, AFE, pulser, acquisition, EEPROM, I2CB slave, and
 * finally the watchdog.
 *
 * Does not enable global interrupts — the caller does that once the state
 * machine is wired, because the I2CB ISR posts into its queue.
 */
void NDT_initAll(void);

/** Millisecond tick, torn-read safe on a 16-bit machine. */
uint32_t NDT_millis(void);

/**
 * Measure the five supply taps (ADCA SOC4-8) and return the STATUS_*_OK bits
 * for those in tolerance. Also refreshes g_voltBuf.
 *
 * Polls ADCINT2, which SysConfig now enables with EOC8 as its source. Without
 * that enable ADCINTFLG never latches and this function spins forever.
 */
uint16_t NDT_checkSupplies(void);

/* ── Excitation ──────────────────────────────────────────────────────────── */

/**
 * N-cycle bipolar tone-burst on ONE channel.
 *
 * @param ch     Acquisition channel 0..7 (pulser CH1..CH8). Out-of-range is
 *               ignored rather than firing the wrong element.
 * @param cycles Carrier cycles; 5 gives tenv = 50 us at 100 kHz.
 *
 * Pulse-echo fires one element at a time, so this drives only that channel's
 * DINP/DINN pair. Every other drive pin is left low, which is the MAX14808
 * clamp state — the seven idle elements stay quiet instead of being excited.
 */
void NDT_burst(uint16_t ch, uint16_t cycles);

/* ── Receive path ────────────────────────────────────────────────────────── */

/**
 * Point the single RF SOC at channel @p ch's ADC input.
 *
 * In pulse-echo the transmitter is also the only receiver, so exactly one
 * ADCIN is converted per shot and the whole 1 MSps conversion budget goes to
 * it. Retargets SOC0 on whichever ADC owns that channel (see NDT_RX_MAP_INIT).
 *
 * @return The base address of the ADC now selected, so the caller knows which
 *         RESULT register its capture loop reads. 0 if @p ch is out of range.
 */
uint32_t NDT_rxSelect(uint16_t ch);

/** Base address of the ADC that receives channel @p ch, without retargeting. */
uint32_t NDT_rxBase(uint16_t ch);

/* ── Watchdog ────────────────────────────────────────────────────────────── */

/**
 * Enable the watchdog in reset mode with a ~209.7 ms timeout, and latch
 * STATUS_WD_RESET if the previous boot ended in a watchdog reset.
 *
 * Device_init() disables the watchdog, so this must run after it.
 */
void NDT_wdInit(void);

/** Service (pet) the watchdog. Cheap enough to call from an ISR. */
void NDT_wdService(void);

#endif /* NDT_INIT_H */
