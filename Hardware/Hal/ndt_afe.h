/**
 * @file  ndt_afe.h
 * @brief Analog front-end port — amplifier enable and gain, the supply-tap
 *        measurement, and which ADC input the receive path listens on.
 *
 * This is the fourth adapter, and it exists because dissolving ndt_init.c
 * leaves the analog path homeless: the AD8334/TLV9354 enables and gain pins,
 * NDT_checkSupplies() and the per-channel ADC retarget are all one concern —
 * the receive chain — and none of them is pulser, EEPROM or core-MCU work.
 *
 * ── Honest limit of this port ────────────────────────────────────────────
 * ndt_afe_rx_select() returns an ADC base address, which is not a portable
 * concept. That is deliberate: its caller is the capture loop in ndt_acq.c,
 * which polls ADC result and PPB registers directly inside a 1 us budget and
 * is F28002x-specific by design. Hiding the base behind an opaque handle
 * would buy nothing — the loop reading it is already not portable. Everything
 * else in this header is.
 */

#ifndef NDT_AFE_H
#define NDT_AFE_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Power the receive chain and set the gain pins to their default
 *        (highest) setting. Includes the amplifier settling delay.
 */
void ndt_afe_init(void);

/**
 * @brief Measure the supply taps and report which rails are in tolerance.
 *
 * @param[out] taps  Raw ADC counts, one per tap. May be NULL to discard them.
 * @param      n     Capacity of @p taps; at most NUM_TAPS are written.
 * @return The OR of the STATUS_*_OK bits for rails found in range.
 *
 * @note Under NDT_TAPS_ENABLED == 0 (a board with no tap divider fitted) this
 *       zeroes @p taps and returns STATUS_ALL_RAILS_OK WITHOUT converting —
 *       it reports rails it has not measured, which is why that setting must
 *       never ship. See the rationale in ndt_config.h.
 */
uint16_t ndt_afe_check_supplies(volatile uint16_t *taps, uint16_t n);

/**
 * @brief Point the single receive SOC at channel @p ch's ADC input.
 *
 * In pulse-echo the transmitter is also the only receiver, so exactly one
 * input is converted per shot and the whole 1 MSps budget goes to it.
 *
 * @return Base address of the ADC now selected, so the caller's capture loop
 *         knows which RESULT register to read. 0 if @p ch is out of range.
 */
uint32_t ndt_afe_rx_select(uint16_t ch);

/** @brief Base address of the ADC that receives @p ch, without retargeting. */
uint32_t ndt_afe_rx_base(uint16_t ch);

#ifdef __cplusplus
}
#endif

#endif /* NDT_AFE_H */
