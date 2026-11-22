/* M24M01E-on-I2CA adapter for the record-storage port. Selected by NDT_NVM. */

#include "Policy/ndt_config.h"

#if (NDT_NVM == NDT_NVM_M24M01E)

#include "ndt_nvm.h"
#include "ndt_mcu.h"
#include "Hardware/Drivers/m24m01e.h"
#include "Hardware/Drivers/i2ca_eeprom.h"

static m24m01e_t   s_eeprom;
static ndt_store_t s_store;

bool ndt_nvm_init(void)
{
    const m24m01e_io_t io = {
        .write         = i2ca_ep_write,
        .write_read    = i2ca_ep_write_read,
        .delay_ms      = i2ca_ep_delay_ms,
        .probe_no_stop = NULL,
        .ctx           = NULL
    };

    ndt_mcu_gpio_write(PIN_EEPROM_WC, 0U);   /* writes enabled */

    return (m24m01e_init(&s_eeprom, &io, 0U)    == M24M01E_OK &&
            m24m01e_probe(&s_eeprom)            == M24M01E_OK &&
            ndt_store_init(&s_store, &s_eeprom) == NDT_STORE_OK);
}

ndt_store_t *ndt_nvm_store(void)
{
    return &s_store;
}

#endif /* NDT_NVM == NDT_NVM_M24M01E */
