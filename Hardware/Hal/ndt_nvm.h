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

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Bind the transport, probe the device, and initialise the store.
 *
 * @return false if the chip is absent or the store would not initialise.
 *
 * @note A missing EEPROM must not brick the scanner: the caller is expected
 *       to raise STATUS_EEPROM_FAIL and carry on. Sweeps still run and the
 *       last record is still readable from RAM — only persistence is lost.
 */
bool ndt_nvm_init(void);

/**
 * @brief The record store to pass to the ndt_store_* API.
 *
 * Valid whether or not ndt_nvm_init() succeeded; store calls on a failed
 * device return an error rather than misbehaving.
 */
ndt_store_t *ndt_nvm_store(void);

#ifdef __cplusplus
}
#endif

#endif /* NDT_NVM_H */
