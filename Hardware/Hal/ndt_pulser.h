/**
 * @file  ndt_pulser.h
 * @brief Excitation port — HV enable, T/R state, the tone burst, and the
 *        over-temperature flag.
 *
 * This header does NOT include max14808.h, and that is the whole point: only
 * pulser_max14808.c knows which chip is fitted. main.c used to call
 * max14808_set_mode(&g_pulser, MAX14808_MODE_OCTAL_3LEVEL) directly, which
 * meant the composition root had to change whenever the pulser did. Now the
 * state-machine hooks speak in intent — "go to receive", "back to ready" —
 * and the adapter translates.
 *
 * (Keeping max14808.h out also keeps its C28x `typedef unsigned int bool`
 * workaround from leaking into policy code that includes <stdbool.h>.)
 *
 * ── Shot sequence this port is shaped around ─────────────────────────────
 *   ndt_pulser_hv(true)          HV up, once per sweep
 *     ndt_pulser_burst(ch, n)    N-cycle bipolar burst on one element
 *     ndt_pulser_receive()       T/R closes AFTER the ringdown dead time
 *     ndt_pulser_ready()         back to the TX-ready state before the save
 *   ndt_pulser_hv(false)         HV down at end of sweep
 */

#ifndef NDT_PULSER_H
#define NDT_PULSER_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Bring the pulser up and leave it in the TX-ready state.
 * @return false if the device did not accept its configuration. The caller
 *         decides what that means — bring-up currently treats it as fatal.
 */
bool ndt_pulser_init(void);

/** @brief High-voltage supply enable. Off between sweeps. */
void ndt_pulser_hv(bool on);

/**
 * @brief TX-ready state (MAX14808: octal three-level).
 *
 * Also the state to return to before any long operation, so the pulser is
 * not left holding the T/R switch through a ~97 ms EEPROM write.
 */
void ndt_pulser_ready(void);

/**
 * @brief Close the T/R switch so the element that just fired can listen.
 * @note  Call only after the transmit-to-receive dead time has elapsed, or
 *        the first "echo" recorded is the burst's own ringdown.
 */
void ndt_pulser_receive(void);

/** @brief Inhibit transmit entirely. The fault resting state. */
void ndt_pulser_tx_disable(void);

/**
 * @brief N-cycle bipolar tone burst on ONE element.
 *
 * @param ch     Acquisition channel 0..NDT_CH_COUNT-1. Out of range is
 *               ignored rather than firing the wrong element — in pulse-echo
 *               a mis-indexed burst transmits on one transducer and listens
 *               on another.
 * @param cycles Carrier cycles; 5 gives tenv = 50 us at 100 kHz.
 *
 * Every other element's drive pins are left low (the clamp state), so the
 * seven idle elements stay quiet. Returns with ALL drive pins low.
 *
 * @warning Cycle-counted and timing-critical — see the implementation note in
 *          the adapter before changing anything about how it is called.
 */
void ndt_pulser_burst(uint16_t ch, uint16_t cycles);

/**
 * @brief True while the pulser reports over-temperature.
 *
 * Absorbs NDT_THERMAL_CHECK_ENABLED: when the check is disabled this returns
 * false without reading the pin, so a board with no pulser fitted does not
 * park itself in the thermal fault state on its first idle pass. The fault
 * state, its blink and the mid-sweep abort all stay live either way.
 */
bool ndt_pulser_overtemp(void);

#ifdef __cplusplus
}
#endif

#endif /* NDT_PULSER_H */
