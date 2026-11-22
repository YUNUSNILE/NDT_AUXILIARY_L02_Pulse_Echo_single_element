/**
 * @file  ndt_mcu.h
 * @brief MCU port — clocks, timebase, GPIO and watchdog, with no vendor
 *        identifiers in sight.
 *
 * This header names no register, no driverlib function and no device family.
 * Exactly one adapter implements it — mcu_f28002x.c for the F280025 — and
 * selecting which one compiles is the NDT_MCU setting in ndt_config.h.
 *
 * Retargeting the MCU means writing a second adapter against this header and
 * flipping that one line. Nothing in Policy/, main.c or the chip drivers has
 * to be touched, because none of them can see past this interface.
 *
 * ── What is deliberately NOT here ─────────────────────────────────────────
 * The 1 MSps capture loop in ndt_acq.c polls ADC and PPB registers directly
 * through HWREGH, inside a 1 us budget. It is not behind this port and is not
 * portable: routing it through function calls would cost the determinism the
 * whole acquisition design rests on. The same applies to the tone-burst
 * generator in the pulser adapter. Those two are the honest limits of this
 * abstraction — everything else goes through here.
 */

#ifndef NDT_MCU_H
#define NDT_MCU_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ── Bring-up ────────────────────────────────────────────────────────────── */

/**
 * @brief Core bring-up: clocks, interrupt controller and vector table, the
 *        generated pin/peripheral configuration, and the timers.
 *
 * Leaves global interrupts DISABLED — the caller enables them once the state
 * machine is wired, because the I2CB ISR posts into its event queue.
 */
void ndt_mcu_init(void);

/** @brief Enable global interrupts. Call once, after the machine is wired. */
void ndt_mcu_irq_enable(void);

/**
 * @brief Unrecoverable bring-up failure: stop here.
 *
 * Exists so the composition root can abort without naming a vendor
 * intrinsic. Halts into the debugger when one is attached; otherwise the
 * watchdog is not yet armed at the points this is called, so the board stays
 * stopped rather than reset-looping with high voltage enabled.
 */
void ndt_mcu_fatal(void);

/* ── Timebase ────────────────────────────────────────────────────────────── */

/**
 * @brief Free-running millisecond counter. Monotonic; callers handle wrap
 *        with unsigned subtraction.
 * @note  Polled, not interrupt-driven: nothing may steal a cycle from the
 *        capture loop. Call it at least once per counter period.
 */
uint32_t ndt_mcu_millis(void);

/** @brief Busy-wait for @p us microseconds. */
void ndt_mcu_delay_us(uint32_t us);

/* ── GPIO ────────────────────────────────────────────────────────────────── */

/**
 * Pin-at-a-time access, used for enables, LEDs and chip mode/fault lines.
 * @p pin is whatever the board's pin map in ndt_config.h says — the adapter
 * is what gives that number meaning.
 */
void     ndt_mcu_gpio_write(uint32_t pin, uint32_t val);
uint32_t ndt_mcu_gpio_read(uint32_t pin);
void     ndt_mcu_gpio_toggle(uint32_t pin);

/* ── Watchdog ────────────────────────────────────────────────────────────── */

/**
 * @brief Arm the watchdog in reset mode and latch the previous reset cause.
 *
 * Must run LAST in bring-up: the EEPROM probe and the AFE/pulser settles all
 * block for longer than the timeout, so arming earlier would reset the board
 * part-way through its own initialisation.
 */
void ndt_mcu_wd_init(void);

/** @brief Service (pet) the watchdog. Cheap enough to call from an ISR. */
void ndt_mcu_wd_service(void);

/**
 * @brief Did the previous boot end in a watchdog reset?
 *
 * Latched by ndt_mcu_wd_init(), which also clears the cause register, so this
 * is only meaningful after that call. Kept separate from the status word so
 * the adapter never needs to know the application's STATUS_* bits.
 */
bool ndt_mcu_was_watchdog_reset(void);

#ifdef __cplusplus
}
#endif

#endif /* NDT_MCU_H */
