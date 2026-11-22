/* F280025 adapter for the analog front-end port: AD8334 + TLV9354 enables and
 * gain pins, supply taps on ADCA SOC4-8, per-channel receive retarget. */

#include "Policy/ndt_config.h"

#if (NDT_MCU == NDT_MCU_F28002X)

#include "ndt_afe.h"
#include "ndt_mcu.h"
#include "driverlib.h"
#include "device.h"

/* Guarded only to keep the build warning-clean when the taps are off. */
#if (NDT_TAPS_ENABLED != 0)
static const uint16_t g_tapExpected[NUM_TAPS] = {
    MV_TO_COUNTS(2912U), MV_TO_COUNTS(1714U), MV_TO_COUNTS(1750U),
    MV_TO_COUNTS(1250U), MV_TO_COUNTS(1250U)
};
static const uint16_t g_tapOkBit[NUM_TAPS] = {
    STATUS_VPP_OK, STATUS_12V_OK, STATUS_7V_VFD_OK,
    STATUS_5V_PULSE_OK, STATUS_5V_VFD_OK
};
static const ADC_SOCNumber g_tapSoc[NUM_TAPS] = {
    ADC_SOC_NUMBER4, ADC_SOC_NUMBER5, ADC_SOC_NUMBER6,
    ADC_SOC_NUMBER7, ADC_SOC_NUMBER8
};
#endif

typedef struct {
    uint16_t adc;   /* NDT_RX_ADCA or NDT_RX_ADCC */
    uint16_t chan;  /* ADCIN index */
} ndt_rx_map_t;

static const ndt_rx_map_t k_rxMap[NDT_CH_COUNT] = NDT_RX_MAP_INIT;

void ndt_afe_init(void)
{
    ndt_mcu_gpio_write(PIN_ANALOG_EN, 1U);
    ndt_mcu_delay_us(500U);
    ndt_mcu_gpio_write(PIN_AFE_GAIN_A1, 1U);
    ndt_mcu_gpio_write(PIN_AFE_GAIN_A2, 1U);
    ndt_mcu_gpio_write(PIN_AFE_GAIN_B1, 1U);
    ndt_mcu_gpio_write(PIN_AFE_GAIN_B2, 1U);
}

#if (NDT_TAPS_ENABLED != 0)
static bool afe_tapInRange(uint16_t meas, uint16_t expected)
{
    uint16_t margin = (uint16_t)(((uint32_t)expected * TAP_TOL_PCT) / 100U);
    return (meas >= (uint16_t)(expected - margin)) &&
           (meas <= (uint16_t)(expected + margin));
}
#endif

uint16_t ndt_afe_check_supplies(volatile uint16_t *taps, uint16_t n)
{
#if (NDT_TAPS_ENABLED == 0)
    /* Report the rails present so NDT_ST_FIRE proceeds, and publish zeros so a
     * master reading the TAPS stream sees "not measured", not stale counts.
     * No SOC is forced, so the ADCINT2 spin below is never reached. */
    uint16_t i;

    if (taps != NULL)
    {
        for (i = 0U; (i < NUM_TAPS) && (i < n); i++) { taps[i] = 0U; }
    }

    return STATUS_ALL_RAILS_OK;
#else
    uint16_t flags = 0U;
    uint16_t i;

    ADC_clearInterruptStatus(ADCA_BASE, ADC_INT_NUMBER2);

    ADC_forceMultipleSOC(ADCA_BASE,
        ADC_FORCE_SOC4 | ADC_FORCE_SOC5 | ADC_FORCE_SOC6 |
        ADC_FORCE_SOC7 | ADC_FORCE_SOC8);

    /* ADCINT2 is sourced from EOC8 and enabled in SysConfig, so it does latch;
     * five 640 ns windows plus conversions is well under 10 us. */
    while (ADC_getInterruptStatus(ADCA_BASE, ADC_INT_NUMBER2) == false) { }
    ADC_clearInterruptStatus(ADCA_BASE, ADC_INT_NUMBER2);

    for (i = 0U; i < NUM_TAPS; i++)
    {
        uint16_t meas = ADC_readResult(ADCARESULT_BASE, g_tapSoc[i]);

        if ((taps != NULL) && (i < n)) { taps[i] = meas; }

        if (afe_tapInRange(meas, g_tapExpected[i]))
        {
            flags |= g_tapOkBit[i];
        }
    }
    return flags;
#endif /* NDT_TAPS_ENABLED */
}

uint32_t ndt_afe_rx_base(uint16_t ch)
{
    if (ch >= NDT_CH_COUNT) { return 0UL; }
    return (k_rxMap[ch].adc == NDT_RX_ADCA) ? ADCA_BASE : ADCC_BASE;
}

/* ACQPS 16 => tSH = (16+1) x 10 ns = 170 ns; tEOC at ADCCLK:SYSCLK = 8 is
 * 810 ns (SPRSP45C Table 6-14). 980 ns of the 1000 ns pacer slot: ACQPS 18
 * exactly fills it, 19 overruns. */
uint32_t ndt_afe_rx_select(uint16_t ch)
{
    uint32_t base;

    if (ch >= NDT_CH_COUNT) { return 0UL; }

    base = ndt_afe_rx_base(ch);

    ADC_setupSOC(base, ADC_SOC_NUMBER0, ADC_TRIGGER_EPWM1_SOCA,
                 (ADC_Channel)k_rxMap[ch].chan, 16U);

    return base;
}

#endif /* NDT_MCU == NDT_MCU_F28002X */
