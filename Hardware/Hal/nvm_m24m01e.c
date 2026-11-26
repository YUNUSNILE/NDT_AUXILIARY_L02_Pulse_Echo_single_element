#include "Policy/ndt_config.h"

#if (NDT_NVM == NDT_NVM_M24M01E)

#include "ndt_nvm.h"
#include "ndt_mcu.h"
#include "Hardware/Drivers/m24m01e.h"
#include "Hardware/Drivers/i2ca_eeprom.h"

static m24m01e_t   s_eeprom;
static ndt_store_t s_store;
static ndt_log_t   s_log;

bool ndt_nvm_init(void)
{
    bool ok;

    const m24m01e_io_t io = {
        .write         = i2ca_ep_write,
        .write_read    = i2ca_ep_write_read,
        .delay_ms      = i2ca_ep_delay_ms,
        .probe_no_stop = NULL,
        .ctx           = NULL
    };

    ndt_mcu_gpio_write(PIN_EEPROM_WC, 0U);

    if (m24m01e_init(&s_eeprom, &io, 0U) != M24M01E_OK) { return false; }
    if (m24m01e_probe(&s_eeprom)         != M24M01E_OK) { return false; }

    ok = (ndt_store_init(&s_store, &s_eeprom) == NDT_STORE_OK);

    if (ndt_log_init(&s_log, &s_eeprom) != NDT_LOG_OK) { ok = false; }

    return ok;
}

ndt_store_t *ndt_nvm_store(void)
{
    return &s_store;
}

ndt_log_t *ndt_nvm_log(void)
{
    return &s_log;
}

#endif
