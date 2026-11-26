/**
 * @file  ndt_nvm.h
 * @brief Non-volatile record storage port — the EEPROM chip and its transport,
 *        composed and handed back as a ready record store.
 *
 * This header names no chip. nvm_m24m01e.c is what knows the part is an
 * M24M01E on I2CA; swapping to another EEPROM — or to a different bus — is a
 * second adapter plus the NDT_NVM line in ndt_config.h.
 *
 * ndt_store.c is deliberately NOT behind this port. It owns the record
 * FORMAT (slot ring, headers, stream serialisation), which is application
 * policy and does not change when the chip does. What changes is which chip
 * the store is bound to, and that binding happens here.
 *
 * Layering:  ndt_store.c -> m24m01e.c (chip) -> i2ca_eeprom.c (transport)
 */

#ifndef NDT_NVM_H
#define NDT_NVM_H

#include <stdint.h>
#include <stdbool.h>
#include "interface/ndt_store.h"
#include "interface/ndt_log.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Bind the transport, probe the device, initialise the store AND log.
 *
 * @return false if the chip is absent, or either the store or the log would
 *         not initialise. Both scans are attempted regardless: a store whose
 *         directory scan failed must not cost us the log, which is exactly
 *         what is worth reading when the store is misbehaving.
 *
 * @note A missing EEPROM must not brick the scanner: the caller is expected
 *       to raise STATUS_EEPROM_FAIL and carry on. Sweeps still run and the
 *       last record is still readable from RAM — only persistence is lost.
 * @note Blocking, ~102 ms (the store's ~44 ms directory scan plus the log's
 *       ~58 ms). Call before the watchdog is armed, as today's bring-up does.
 */
bool ndt_nvm_init(void);

/**
 * @brief The record store to pass to the ndt_store_* API.
 *
 * Valid whether or not ndt_nvm_init() succeeded; store calls on a failed
 * device return an error rather than misbehaving.
 */
ndt_store_t *ndt_nvm_store(void);

/**
 * @brief The diagnostic event log on the same device.
 *
 * The port composes TWO application objects over one chip: the record store
 * (format in ndt_store.c) and the event log (format in ndt_log.c). Both bind
 * to the same m24m01e_t, which stays private to the adapter — do not reach
 * for a device handle through either object.
 *
 * Valid whether or not ndt_nvm_init() succeeded; log calls on a failed device
 * return an error rather than touching the bus.
 *
 * @warning Both objects drive ONE unlocked device from one context, and
 *          m24m01e_write() puts a 258-word frame on a 512-word stack for any
 *          payload size. Never call an ndt_log_* function from inside an
 *          ndt_store_* call. (hook_save_channel() is safe: it logs after the
 *          save has returned.)
 */
ndt_log_t *ndt_nvm_log(void);

#ifdef __cplusplus
}
#endif

#endif /* NDT_NVM_H */
