/* MAX14808 adapter for the excitation port. The only file that includes
 * max14808.h or names a MAX14808_* constant.
 *
 * ndt_pulser_burst() writes GPIO registers directly: a per-pin driver call per
 * edge would not fit the half-cycle budget, and P/N must move as whole-port
 * masks to avoid shoot-through. So the mode/T-R half is pulser-specific and
 * the burst half is MCU-specific. */

#include "Policy/ndt_config.h"

#if (NDT_PULSER == NDT_PULSER_MAX14808)

/* Keep this order: ndt_pulser.h pulls in <stdbool.h> before max14808.h, which
 * satisfies that header's `#ifndef bool` C28x workaround. */
#include "ndt_pulser.h"
#include "ndt_mcu.h"
#include "Hardware/Drivers/max14808.h"
#include "driverlib.h"
#include "device.h"

static max14808_dev_t s_pulser;

/* Per-channel drive masks — see ndt_config.h. */
typedef struct {
    uint32_t p_a;   /* DINP bits on GPIO port A */
    uint32_t p_b;   /* DINP bits on GPIO port B */
    uint32_t n_a;   /* DINN bits on GPIO port A */
    uint32_t n_b;   /* DINN bits on GPIO port B */
} ndt_ch_mask_t;

static const ndt_ch_mask_t k_chMask[NDT_CH_COUNT] = NDT_CH_MASKS_INIT;

bool ndt_pulser_init(void)
{
    const max14808_pins_t pins = {
        .mode0  = PIN_MODE0,
        .mode1  = PIN_MODE1,
        .cc0    = MAX14808_PIN_NC,   /* hard-wired 2 A on the PCB */
        .cc1    = MAX14808_PIN_NC,
        .sync   = MAX14808_PIN_NC,
        .ldo_en = MAX14808_PIN_NC,
        .thp    = PIN_THP,
        .dinp   = { PIN_DINP_CH1, PIN_DINP_CH2, PIN_DINP_CH3, PIN_DINP_CH4,
                    PIN_DINP_CH5, PIN_DINP_CH6, PIN_DINP_CH7, PIN_DINP_CH8 },
        .dinn   = { PIN_DINN_CH1, PIN_DINN_CH2, PIN_DINN_CH3, PIN_DINN_CH4,
                    PIN_DINN_CH5, PIN_DINN_CH6, PIN_DINN_CH7, PIN_DINN_CH8 }
    };

    if (max14808_init(&s_pulser, MAX14808_VARIANT_14808, &pins,
                      ndt_mcu_gpio_write, ndt_mcu_gpio_read,
                      ndt_mcu_delay_us) != MAX14808_OK)
    {
        return false;
    }

    max14808_set_current(&s_pulser, MAX14808_CURRENT_2A);

    return (max14808_set_mode(&s_pulser, MAX14808_MODE_OCTAL_3LEVEL)
            == MAX14808_OK);
}

void ndt_pulser_hv(bool on)
{
    ndt_mcu_gpio_write(PIN_PULSER_EN, on ? 1U : 0U);
}

void ndt_pulser_ready(void)
{
    (void)max14808_set_mode(&s_pulser, MAX14808_MODE_OCTAL_3LEVEL);
}

void ndt_pulser_receive(void)
{
    (void)max14808_enter_receive_mode(&s_pulser, true);
}

void ndt_pulser_tx_disable(void)
{
    (void)max14808_set_mode(&s_pulser, MAX14808_MODE_TX_DISABLE);
}

bool ndt_pulser_overtemp(void)
{
#if (NDT_THERMAL_CHECK_ENABLED == 0)
    /* Stubbed: PIN_THP floats with no pulser fitted and has no pull-up, so
     * reading it would park the machine in NDT_ST_THERMAL_FAULT. */
    return false;
#else
    /* MAX14808 THP: open-drain, active-low. */
    return (ndt_mcu_gpio_read(PIN_THP) == 0U);
#endif
}

static inline void pulser_burstWait(uint32_t *t_ref, uint32_t ticks)
{
    while ((uint32_t)(*t_ref - CPUTimer_getTimerCount(CPUTIMER0_BASE))
           < ticks) { }
    *t_ref -= ticks;
}

/* N-cycle bipolar burst on one channel; half-cycle swaps are clear-then-set,
 * so P and N are never high together. Both half-periods are 500 SYSCLK ticks
 * at 100 kHz.
 *
 * The pragma names the function: renaming ndt_pulser_burst without renaming it
 * silently drops the code back to flash and skews the carrier, with no build
 * error. */
#pragma CODE_SECTION(ndt_pulser_burst, ".TI.ramfunc")
void ndt_pulser_burst(uint16_t ch, uint16_t cycles)
{
    uint32_t t_ref;
    uint32_t p_a, p_b, n_a, n_b;
    uint16_t i;

    /* Refuse rather than fire the wrong element. */
    if (ch >= NDT_CH_COUNT) { return; }

    p_a = k_chMask[ch].p_a;
    p_b = k_chMask[ch].p_b;
    n_a = k_chMask[ch].n_a;
    n_b = k_chMask[ch].n_b;

    /* enter_receive_mode() leaves every DINP/DINN high, so force all-low first:
     * the first edge is what every recorded arrival time is referenced to. */
    HWREG(GPIODATA_BASE + GPIO_O_GPACLEAR) = GPIOA_ALL_MASK;
    HWREG(GPIODATA_BASE + GPIO_O_GPBCLEAR) = GPIOB_ALL_MASK;

    t_ref = CPUTimer_getTimerCount(CPUTIMER0_BASE);

    for (i = 0U; i < cycles; i++)
    {
        /* DINP = 1, DINN = 0 */
        HWREG(GPIODATA_BASE + GPIO_O_GPACLEAR) = n_a;
        HWREG(GPIODATA_BASE + GPIO_O_GPBCLEAR) = n_b;
        HWREG(GPIODATA_BASE + GPIO_O_GPASET)   = p_a;
        HWREG(GPIODATA_BASE + GPIO_O_GPBSET)   = p_b;
        pulser_burstWait(&t_ref, BURST_HALF_TICKS);

        /* DINP = 0, DINN = 1 */
        HWREG(GPIODATA_BASE + GPIO_O_GPACLEAR) = p_a;
        HWREG(GPIODATA_BASE + GPIO_O_GPBCLEAR) = p_b;
        HWREG(GPIODATA_BASE + GPIO_O_GPASET)   = n_a;
        HWREG(GPIODATA_BASE + GPIO_O_GPBSET)   = n_b;
        pulser_burstWait(&t_ref, BURST_HALF_TICKS);
    }

    /* All eight channels clamped low, not just the one that fired. */
    HWREG(GPIODATA_BASE + GPIO_O_GPACLEAR) = GPIOA_ALL_MASK;
    HWREG(GPIODATA_BASE + GPIO_O_GPBCLEAR) = GPIOB_ALL_MASK;
}

#endif /* NDT_PULSER == NDT_PULSER_MAX14808 */
