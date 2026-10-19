/**
 * @file  ndt_init.c
 * @brief Peripheral bring-up, shared state, and the tone-burst generator.
 *
 * Pin numbers, tick counts and status bits all come from ndt_config.h — this
 * file is the register-touching half of what used to be main.c.
 */

#include "ndt_init.h"
#include "ndt_acq.h"
#include "ndt_i2cb.h"
#include "i2ca_eeprom.h"
#include "driverlib.h"
#include "device.h"
#include "board.h"

/* ═══════════════════════════════════════════════════════════════════════════
 * Shared state (declared extern in ndt_init.h)
 * ═══════════════════════════════════════════════════════════════════════════ */
volatile uint16_t g_voltBuf[NUM_TAPS] = {0};
volatile uint16_t g_statusFlags       = 0U;
volatile uint16_t g_summaryStream[NDT_SUMMARY_STREAM_LEN] = {0};
volatile uint16_t g_infoStream[NDT_INFO_STREAM_LEN]       = {0};

max14808_dev_t g_pulser;
m24m01e_t      g_eeprom;
ndt_store_t    g_store;

static volatile uint32_t g_msTicks = 0U;

/* ═══════════════════════════════════════════════════════════════════════════
 * Supply-tap tables
 * ═══════════════════════════════════════════════════════════════════════════ */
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

/* ═══════════════════════════════════════════════════════════════════════════
 * Per-channel excitation and receive maps — see ndt_config.h for the rationale
 * and for the schematic assumption the receive map encodes.
 * ═══════════════════════════════════════════════════════════════════════════ */
typedef struct {
    uint32_t p_a;   /**< DINP bits on GPIO port A */
    uint32_t p_b;   /**< DINP bits on GPIO port B */
    uint32_t n_a;   /**< DINN bits on GPIO port A */
    uint32_t n_b;   /**< DINN bits on GPIO port B */
} ndt_ch_mask_t;

typedef struct {
    uint16_t adc;   /**< NDT_RX_ADCA or NDT_RX_ADCC */
    uint16_t chan;  /**< ADCIN index                */
} ndt_rx_map_t;

static const ndt_ch_mask_t k_chMask[NDT_CH_COUNT] = NDT_CH_MASKS_INIT;
static const ndt_rx_map_t  k_rxMap[NDT_CH_COUNT]  = NDT_RX_MAP_INIT;

/* ═══════════════════════════════════════════════════════════════════════════
 * MAX14808 platform callbacks
 * ═══════════════════════════════════════════════════════════════════════════ */
static void ndt_gpio_write(uint32_t pin, uint32_t val)
{
    GPIO_writePin(pin, val);
}

static uint32_t ndt_gpio_read(uint32_t pin)
{
    return GPIO_readPin(pin);
}

static void ndt_delay_us(uint32_t us)
{
    DEVICE_DELAY_US(us);
}

/* ═══════════════════════════════════════════════════════════════════════════
 * Millisecond tick — polled off CPU Timer 0, no interrupt
 *
 * This used to be a 1 kHz interrupt on CPU Timer 1. Two reasons it is not:
 *
 *   1. CPU Timer 1 is now the time-of-flight deadline (see ndt_initTimers).
 *   2. More importantly, that interrupt was stealing ADC samples. The capture
 *      loop polls every conversion inside a 1 us slot, and an interrupt taken
 *      between two conversions is exactly how a sample is lost — a 1 kHz tick
 *      fires ~40 times during one 40 ms listen window, so every shot was
 *      liable to come back flagged STATUS_ACQ_DEGRADED. With no timer ISR at
 *      all, the only interrupt left that can cost a sample is the I2CB slave,
 *      which at least only fires when the master actually pokes the board.
 *
 * CPU Timer 0 free-runs as a 32-bit down-counter at 10 ns/tick and is already
 * the timestamp source for arrival times. Accumulating the elapsed ticks on
 * each call turns it into a millisecond clock for free. The nanosecond
 * remainder is carried, so no time is lost to truncation.
 *
 * The one requirement is that this be called more often than CPU Timer 0's
 * 42.9 s wrap. ndt_sm_step() calls it every pass through the main loop and the
 * longest blocking stretch in the firmware is one sweep (~1.1 s), so the real
 * margin is about 40x.
 * ═══════════════════════════════════════════════════════════════════════════ */
static uint32_t s_msPrevTick;   /* CPU Timer 0 count at the last call       */
static uint32_t s_msNsAccum;    /* sub-millisecond remainder, ns            */

uint32_t NDT_millis(void)
{
    uint32_t now = CPUTimer_getTimerCount(CPUTIMER0_BASE);

    /* Down-counter: elapsed = previous - now, and unsigned wrap makes the
     * subtraction correct across the counter rolling under zero. */
    s_msNsAccum += (uint32_t)(s_msPrevTick - now) * CPUTIMER_NS_PER_TICK;
    s_msPrevTick = now;

    g_msTicks  += s_msNsAccum / 1000000UL;
    s_msNsAccum = s_msNsAccum % 1000000UL;

    return g_msTicks;
}

/* ═══════════════════════════════════════════════════════════════════════════
 * Watchdog
 *
 * The timeout has to clear the longest stretch in which nothing services it.
 * That stretch is one silent listen window — a shot where the PPB never trips,
 * so the loop's in-window services never run and the deadline runs out in
 * full — plus the post half and HV settle:
 * 40 ms + 0.512 ms + 0.5 ms = ~41 ms. At 209.7 ms that is a 5.1x margin.
 *
 * The per-channel EEPROM save that follows each shot is far longer (~97 ms
 * for nine 256-byte pages) but services the watchdog once per page.
 * ═══════════════════════════════════════════════════════════════════════════ */
void NDT_wdInit(void)
{
    uint32_t cause = SysCtl_getResetCause();

    /* Report a watchdog reboot rather than silently restarting mid-sweep: the
     * master otherwise sees a sweep simply never produce data. */
    if ((cause & SYSCTL_CAUSE_WDRS) != 0U)
    {
        g_statusFlags |= STATUS_WD_RESET;
    }
    SysCtl_clearResetCause(SYSCTL_CAUSE_WDRS | SYSCTL_CAUSE_NMIWDRS |
                           SYSCTL_CAUSE_POR  | SYSCTL_CAUSE_XRS);

#if (NDT_WD_ENABLED != 0)
    /* WDCLK = INTOSC1 (10 MHz) / 512 / 16 = 1220.7 Hz
     * timeout = 256 WDCLK periods = 209.7 ms                               */
    SysCtl_setWatchdogPredivider(SYSCTL_WD_PREDIV_512);
    SysCtl_setWatchdogPrescaler(SYSCTL_WD_PRESCALE_16);
    SysCtl_setWatchdogMode(SYSCTL_WD_MODE_RESET);
    SysCtl_serviceWatchdog();          /* start from a full counter */
    SysCtl_enableWatchdog();
#endif
}

void NDT_wdService(void)
{
#if (NDT_WD_ENABLED != 0)
    SysCtl_serviceWatchdog();
#endif
}

/* ═══════════════════════════════════════════════════════════════════════════
 * Individual peripheral init
 * ═══════════════════════════════════════════════════════════════════════════ */

/* CPU Timer 0 free-running (burst pacing, timestamps, millisecond tick),
 * CPU Timer 1 as the time-of-flight deadline (armed per shot), ePWM1 as the
 * ADC sample-rate pacer (frozen at boot). */
static void ndt_initTimers(void)
{
    /* CPU Timer 0: 32-bit down-counter, SYSCLK rate -> 10 ns/tick. */
    CPUTimer_setPeriod(CPUTIMER0_BASE, 0xFFFFFFFFUL);
    CPUTimer_setPreScaler(CPUTIMER0_BASE, 0U);
    CPUTimer_setEmulationMode(CPUTIMER0_BASE, CPUTIMER_EMULATIONMODE_RUNFREE);
    CPUTimer_reloadTimerCounter(CPUTIMER0_BASE);
    CPUTimer_startTimer(CPUTIMER0_BASE);

    /* Seed the polled millisecond clock from the counter it reads, so the
     * first NDT_millis() call measures an interval and not the whole of
     * whatever the counter happened to hold at reset. */
    s_msPrevTick = CPUTimer_getTimerCount(CPUTIMER0_BASE);
    s_msNsAccum  = 0U;

    /* CPU Timer 1: the time-of-flight deadline. Left stopped here and armed
     * per shot by NDT_acqMarkFire(); the capture loop polls TCR.TIF.
     *
     * The interrupt is deliberately NOT enabled. The whole reason the
     * deadline is a timer rather than a sample count is that it must not
     * perturb the capture, and an ISR firing at the 40 ms mark would cost the
     * very sample the loop is waiting for. */
    CPUTimer_stopTimer(CPUTIMER1_BASE);
    CPUTimer_setPeriod(CPUTIMER1_BASE, NDT_TOF_TICKS - 1UL);
    CPUTimer_setPreScaler(CPUTIMER1_BASE, 0U);
    CPUTimer_setEmulationMode(CPUTIMER1_BASE, CPUTIMER_EMULATIONMODE_RUNFREE);
    CPUTimer_disableInterrupt(CPUTIMER1_BASE);
    CPUTimer_reloadTimerCounter(CPUTIMER1_BASE);
    CPUTimer_clearOverflowFlag(CPUTIMER1_BASE);

    /* F28002x has no ePWM clock divider, so EPWMCLK = SYSCLK = 100 MHz and
     * one TBCLK tick is 10 ns: 100 ticks = 1.000 us. See the pacer note in
     * ndt_config.h — this file used to claim SYSCLK/2, which is what made the
     * sampler run at 500 ns while every range figure assumed 1 us. */
    EPWM_setClockPrescaler(EPWM1_BASE, EPWM_CLOCK_DIVIDER_1,
                           EPWM_HSCLOCK_DIVIDER_1);
    EPWM_setTimeBasePeriod(EPWM1_BASE, SAMPLE_PERIOD_EPWM_TICKS - 1U);
    EPWM_setTimeBaseCounter(EPWM1_BASE, 0U);
    EPWM_setTimeBaseCounterMode(EPWM1_BASE, EPWM_COUNTER_MODE_STOP_FREEZE);
    EPWM_disablePhaseShiftLoad(EPWM1_BASE);

    /* SOCA pulse on every counter-zero event -> one ADC sample per period. */
    EPWM_setADCTriggerSource(EPWM1_BASE, EPWM_SOC_A, EPWM_SOC_TBCTR_ZERO);
    EPWM_setADCTriggerEventPrescale(EPWM1_BASE, EPWM_SOC_A, 1U);
    EPWM_enableADCTrigger(EPWM1_BASE, EPWM_SOC_A);

    /* Release the global time-base clock so the counter can run when we
     * switch it to COUNTER_MODE_UP during capture. */
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_TBCLKSYNC);
}

/* AD8334 + TLV9354 powered, gain pins to their default (highest) setting. */
static void ndt_initAFE(void)
{
    GPIO_writePin(PIN_ANALOG_EN, 1U);
    DEVICE_DELAY_US(500U);
    GPIO_writePin(PIN_AFE_GAIN_A1, 1U);
    GPIO_writePin(PIN_AFE_GAIN_A2, 1U);
    GPIO_writePin(PIN_AFE_GAIN_B1, 1U);
    GPIO_writePin(PIN_AFE_GAIN_B2, 1U);
}

/* MAX14808 in octal three-level mode (MODE0=1, MODE1=0). */
static void ndt_initPulser(void)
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

    max14808_err_t err = max14808_init(&g_pulser, MAX14808_VARIANT_14808,
                                       &pins, ndt_gpio_write, ndt_gpio_read,
                                       ndt_delay_us);
    if (err != MAX14808_OK) { ESTOP0; }

    max14808_set_current(&g_pulser, MAX14808_CURRENT_2A);

    err = max14808_set_mode(&g_pulser, MAX14808_MODE_OCTAL_3LEVEL);
    if (err != MAX14808_OK) { ESTOP0; }
}

/* WC pin low, transport bind, probe, record store bind. A missing or failing
 * EEPROM must not brick the scanner: set STATUS_EEPROM_FAIL and carry on —
 * sweeps still work, only storage is unavailable. */
static void ndt_initEeprom(void)
{
    const m24m01e_io_t io = {
        .write         = i2ca_ep_write,
        .write_read    = i2ca_ep_write_read,
        .delay_ms      = i2ca_ep_delay_ms,
        .probe_no_stop = NULL,
        .ctx           = NULL
    };

    GPIO_writePin(PIN_EEPROM_WC, 0U);   /* writes enabled */

    if (m24m01e_init(&g_eeprom, &io, 0U)    != M24M01E_OK ||
        m24m01e_probe(&g_eeprom)            != M24M01E_OK ||
        ndt_store_init(&g_store, &g_eeprom) != NDT_STORE_OK)
    {
        g_statusFlags |= STATUS_EEPROM_FAIL;
    }
}

/* Bind the buffers the I2CB slave is allowed to serve. The record streams are
 * retargeted per selection; only the fixed ones are bound here.
 *
 * There is exactly ONE record to serve, not a table of them: a sweep writes
 * each channel to the EEPROM as it goes, so RAM only ever holds the latest.
 * A master wanting an earlier channel loads it back with command 0x07 first,
 * which lands in this same buffer. */
static void ndt_initSlave(void)
{
    const ndt_i2cb_streams_t streams = {
        .status         = &g_statusFlags,
        .taps           = g_voltBuf,
        .tap_count      = NUM_TAPS,
        .summary_stream = g_summaryStream,
        .summary_len    = NDT_SUMMARY_STREAM_LEN,
        .info_stream    = g_infoStream,
        .info_len       = NDT_INFO_STREAM_LEN,
        .env_info       = NDT_acqRecordInfo(),
        .env_pool       = NDT_acqRecord(),
        .env_samples    = NDT_REC_WINDOW,
        .env_count      = NDT_REC_PER_CH
    };
    ndt_i2cb_init(&streams);
}

void NDT_initAll(void)
{
    Device_init();
    Interrupt_initModule();
    Interrupt_initVectorTable();
    Board_init();          /* SysConfig: pinmux, ADCs, ADCINTs, PPBs, I2C */

    ndt_initTimers();
    ndt_initAFE();
    ndt_initPulser();
    NDT_acqInit();         /* PPB trip threshold; the capture loop polls */
    ndt_initEeprom();
    ndt_initSlave();

    /* Last: nothing above may run with the watchdog armed, because the EEPROM
     * probe can take tens of milliseconds and the AFE/pulser settles block. */
    NDT_wdInit();
}

/* ═══════════════════════════════════════════════════════════════════════════
 * Supply rails
 * ═══════════════════════════════════════════════════════════════════════════ */
static bool ndt_tapInRange(uint16_t meas, uint16_t expected)
{
    uint16_t margin = (uint16_t)(((uint32_t)expected * TAP_TOL_PCT) / 100U);
    return (meas >= (uint16_t)(expected - margin)) &&
           (meas <= (uint16_t)(expected + margin));
}

uint16_t NDT_checkSupplies(void)
{
    uint16_t flags = 0U;
    uint16_t i;

    ADC_clearInterruptStatus(ADCA_BASE, ADC_INT_NUMBER2);

    ADC_forceMultipleSOC(ADCA_BASE,
        ADC_FORCE_SOC4 | ADC_FORCE_SOC5 | ADC_FORCE_SOC6 |
        ADC_FORCE_SOC7 | ADC_FORCE_SOC8);

    /* ADCINT2 is sourced from EOC8 and enabled in SysConfig, so this flag
     * does latch. Five 640 ns windows plus conversions is well under 10 us. */
    while (ADC_getInterruptStatus(ADCA_BASE, ADC_INT_NUMBER2) == false) { }
    ADC_clearInterruptStatus(ADCA_BASE, ADC_INT_NUMBER2);

    for (i = 0U; i < NUM_TAPS; i++)
    {
        uint16_t meas = ADC_readResult(ADCARESULT_BASE, g_tapSoc[i]);
        g_voltBuf[i]  = meas;
        if (ndt_tapInRange(meas, g_tapExpected[i]))
        {
            flags |= g_tapOkBit[i];
        }
    }
    return flags;
}

/* ═══════════════════════════════════════════════════════════════════════════
 * Receive path
 * ═══════════════════════════════════════════════════════════════════════════ */


/*Determines which physical Analog-to-Digital Converter (ADC A or ADC C)
* is wired to the requested pulser channel by checking the pre-configured
* hardware map, returning its hardware base memory address.
*/
uint32_t NDT_rxBase(uint16_t ch)
{
    if (ch >= NDT_CH_COUNT) { return 0UL; }
    return (k_rxMap[ch].adc == NDT_RX_ADCA) ? ADCA_BASE : ADCC_BASE;
}


/* Configures the appropriate ADC to actively listen to the specified
 *pulser channel. It dynamically maps the correct analog pin to
*Start-of-Conversion 0 (SOC0), sets the hardware trigger to the 1 µs
*ePWM timer, applies a 160 ns sample window, and returns the base
*address of the configured ADC so the capture loop knows where
*to read the incoming data.
*/
uint32_t NDT_rxSelect(uint16_t ch)
{
    uint32_t base;

    if (ch >= NDT_CH_COUNT) { return 0UL; }

    base = NDT_rxBase(ch);

    /* One SOC, paced by ePWM1 SOCA at 1.000 us. The ACQPS argument below is
     * the tSH half of that budget: tSH = (ACQPS+1) SYSCLK = 17 x 10 ns =
     * 170 ns, and tEOC at ADCCLK:SYSCLK = 8 is 81 SYSCLK = 810 ns (datasheet
     * SPRSP45C Table 6-14), so 980 ns of the 1000 ns slot with 20 ns spare.
     * The old comment here said 160 ns and "30 ns of slack" -- it used ACQPS
     * rather than ACQPS+1. Raising ACQPS costs that margin one SYSCLK at a
     * time; 18 would exactly fill the slot and 19 would overrun it. */
    ADC_setupSOC(base, ADC_SOC_NUMBER0, ADC_TRIGGER_EPWM1_SOCA,
                 (ADC_Channel)k_rxMap[ch].chan, 16U);

    return base;
}

/* ═══════════════════════════════════════════════════════════════════════════
 * Tone burst
 * ═══════════════════════════════════════════════════════════════════════════ */


static inline void ndt_burstWait(uint32_t *t_ref, uint32_t ticks)
{
    while ((uint32_t)(*t_ref - CPUTimer_getTimerCount(CPUTIMER0_BASE))
           < ticks) { }
    *t_ref -= ticks;
}

/* N-cycle bipolar tone-burst on a single channel, via direct GPIO register
 * writes. Each half-cycle swap is clear-then-set (brief both-low gap -> no
 * P/N shoot-through).
 *
 * At 100 kHz both half-periods are exactly 500 SYSCLK ticks, so unlike the
*/
#pragma CODE_SECTION(NDT_burst, ".TI.ramfunc")
void NDT_burst(uint16_t ch, uint16_t cycles)
{
    uint32_t t_ref;
    uint32_t p_a, p_b, n_a, n_b;
    uint16_t i;

    /* Refuse rather than fire the wrong element: in pulse-echo a mis-indexed
     * burst means transmitting on one transducer and listening on another. */
    if (ch >= NDT_CH_COUNT) { return; }

    p_a = k_chMask[ch].p_a;
    p_b = k_chMask[ch].p_b;
    n_a = k_chMask[ch].n_a;
    n_b = k_chMask[ch].n_b;

    /* Start from a known all-low state. enter_receive_mode() leaves every
     * DINP/DINN high (clamp + damp) and max14808_set_mode() only touches the
     * MODE pins, so without this the first half-cycle would begin from
     * clamp/damp instead of clamp-off — and that first edge is exactly what
     * every recorded arrival time is referenced to. */
    HWREG(GPIODATA_BASE + GPIO_O_GPACLEAR) = GPIOA_ALL_MASK;
    HWREG(GPIODATA_BASE + GPIO_O_GPBCLEAR) = GPIOB_ALL_MASK;

    t_ref = CPUTimer_getTimerCount(CPUTIMER0_BASE);

    for (i = 0U; i < cycles; i++)
    {
        /* Positive half-cycle: DINP = 1, DINN = 0 */
        HWREG(GPIODATA_BASE + GPIO_O_GPACLEAR) = n_a;
        HWREG(GPIODATA_BASE + GPIO_O_GPBCLEAR) = n_b;
        HWREG(GPIODATA_BASE + GPIO_O_GPASET)   = p_a;
        HWREG(GPIODATA_BASE + GPIO_O_GPBSET)   = p_b;
        ndt_burstWait(&t_ref, BURST_HALF_TICKS);

        /* Negative half-cycle: DINP = 0, DINN = 1 */
        HWREG(GPIODATA_BASE + GPIO_O_GPACLEAR) = p_a;
        HWREG(GPIODATA_BASE + GPIO_O_GPBCLEAR) = p_b;
        HWREG(GPIODATA_BASE + GPIO_O_GPASET)   = n_a;
        HWREG(GPIODATA_BASE + GPIO_O_GPBSET)   = n_b;
        ndt_burstWait(&t_ref, BURST_HALF_TICKS);
    }

    /* Every drive pin LOW — clamped / zero-volt state on all eight channels,
     * not just the one that fired. */
    HWREG(GPIODATA_BASE + GPIO_O_GPACLEAR) = GPIOA_ALL_MASK;
    HWREG(GPIODATA_BASE + GPIO_O_GPBCLEAR) = GPIOB_ALL_MASK;
}
