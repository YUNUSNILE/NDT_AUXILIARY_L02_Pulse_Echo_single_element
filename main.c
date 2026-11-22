/* NDT auxiliary board — composition root: module wiring and bring-up order. */

#include "Policy/ndt_config.h"
#include "Policy/ndt_sm.h"
#include "Policy/ndt_trigger.h"
#include "interface/ndt_init.h"
#include "interface/ndt_sweep.h"
#include "Hardware/Hal/ndt_mcu.h"

void main(void)
{
    NDT_initAll();

    /* Both must be wired before the first interrupt: the I2CB ISR reaches the
     * event queue through ndt_trigger_command(). */
    ndt_trigger_init(ndt_mcu_millis);
    ndt_sm_init(ndt_sweep_hooks());

    ndt_mcu_irq_enable();

    ndt_mcu_gpio_write(PIN_MCU_LED, 1U);

    for (;;)
    {
        ndt_sm_step();
    }
}
