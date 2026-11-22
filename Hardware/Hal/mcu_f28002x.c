/* F280025 adapter for the MCU port: clocks, GPIO, watchdog, timers, ePWM pacer.
 * Selected by NDT_MCU; compiles to nothing when another MCU is chosen. */

#include "Policy/ndt_config.h"

#if (NDT_MCU == NDT_MCU_F28002X)

#include "ndt_mcu.h"
#include "driverlib.h"
#include "device.h"
#include "board.h"

static volatile uint32_t s_msTicks = 0U;
static uint32_t s_msPrevTick;   /* CPU Timer 0 count at the last call */
static uint32_t s_msNsAccum;    /* sub-millisecond remainder, ns */

uint32_t ndt_mcu_millis(void)
{
    uint32_t now = CPUTimer_getTimerCount(CPUTIMER0_BASE);

    /* Down-counter: elapsed = previous - now, unsigned wrap handles roll-under. */
    s_msNsAccum += (uint32_t)(s_msPrevTick - now) * CPUTIMER_NS_PER_TICK;
    s_msPrevTick = now;

    s_msTicks  += s_msNsAccum / 1000000UL;
    s_msNsAccum = s_msNsAccum % 1000000UL;

    return s_msTicks;
}

void ndt_mcu_delay_us(uint32_t us)
{
    DEVICE_DELAY_US(us);
}

void ndt_mcu_gpio_write(uint32_t pin, uint32_t val)
{
    GPIO_writePin(pin, val);
}

uint32_t ndt_mcu_gpio_read(uint32_t pin)
{
    return GPIO_readPin(pin);
}

void ndt_mcu_gpio_toggle(uint32_t pin)
{
    GPIO_togglePin(pin);
}

static bool s_wasWdReset = false;

/* Longest unserviced stretch is a silent listen window plus post half and HV
 * settle: 40 + 0.512 + 0.5 = ~41 ms, against a 209.7 ms timeout (5.1x). The
 * ~97 ms EEPROM save services the watchdog once per page. */
void ndt_mcu_wd_init(void)
{
    uint32_t cause = SysCtl_getResetCause();

    /* Latched here, read back via ndt_mcu_was_watchdog_reset(), so this file
     * never needs to know the application's STATUS_* bits. */
    s_wasWdReset = ((cause & SYSCTL_CAUSE_WDRS) != 0U);

    SysCtl_clearResetCause(SYSCTL_CAUSE_WDRS | SYSCTL_CAUSE_NMIWDRS |
                           SYSCTL_CAUSE_POR  | SYSCTL_CAUSE_XRS);

#if (NDT_WD_ENABLED != 0)
    /* WDCLK = INTOSC1 10 MHz / 512 / 16 = 1220.7 Hz; 256 periods = 209.7 ms. */
    SysCtl_setWatchdogPredivider(SYSCTL_WD_PREDIV_512);
    SysCtl_setWatchdogPrescaler(SYSCTL_WD_PRESCALE_16);
    SysCtl_setWatchdogMode(SYSCTL_WD_MODE_RESET);
    SysCtl_serviceWatchdog();          /* start from a full counter */
    SysCtl_enableWatchdog();
#endif
}

void ndt_mcu_wd_service(void)
{
#if (NDT_WD_ENABLED != 0)
    SysCtl_serviceWatchdog();
#endif
}

bool ndt_mcu_was_watchdog_reset(void)
{
    return s_wasWdReset;
}

static void mcu_initTimers(void)
{
    /* CPU Timer 0: 32-bit down-counter at SYSCLK -> 10 ns/tick, free-running. */
    CPUTimer_setPeriod(CPUTIMER0_BASE, 0xFFFFFFFFUL);
    CPUTimer_setPreScaler(CPUTIMER0_BASE, 0U);
    CPUTimer_setEmulationMode(CPUTIMER0_BASE, CPUTIMER_EMULATIONMODE_RUNFREE);
    CPUTimer_reloadTimerCounter(CPUTIMER0_BASE);
    CPUTimer_startTimer(CPUTIMER0_BASE);

    /* Seed the polled clock so the first millis() call measures an interval. */
    s_msPrevTick = CPUTimer_getTimerCount(CPUTIMER0_BASE);
    s_msNsAccum  = 0U;

    /* CPU Timer 1: time-of-flight deadline, armed per shot by NDT_acqMarkFire();
     * the capture loop polls TCR.TIF. The interrupt is deliberately disabled —
     * an ISR at the 40 ms mark would cost the sample the loop is waiting for. */
    CPUTimer_stopTimer(CPUTIMER1_BASE);
    CPUTimer_setPeriod(CPUTIMER1_BASE, NDT_TOF_TICKS - 1UL);
    CPUTimer_setPreScaler(CPUTIMER1_BASE, 0U);
    CPUTimer_setEmulationMode(CPUTIMER1_BASE, CPUTIMER_EMULATIONMODE_RUNFREE);
    CPUTimer_disableInterrupt(CPUTIMER1_BASE);
    CPUTimer_reloadTimerCounter(CPUTIMER1_BASE);
    CPUTimer_clearOverflowFlag(CPUTIMER1_BASE);

    /* F28002x has no ePWM clock divider: EPWMCLK = SYSCLK = 100 MHz, so one
     * TBCLK tick is 10 ns and 100 ticks = 1.000 us. Do not reintroduce a
     * SYSCLK/2 assumption — it halves the sample period to 500 ns. */
    EPWM_setClockPrescaler(EPWM1_BASE, EPWM_CLOCK_DIVIDER_1,
                           EPWM_HSCLOCK_DIVIDER_1);
    EPWM_setTimeBasePeriod(EPWM1_BASE, SAMPLE_PERIOD_EPWM_TICKS - 1U);
    EPWM_setTimeBaseCounter(EPWM1_BASE, 0U);
    EPWM_setTimeBaseCounterMode(EPWM1_BASE, EPWM_COUNTER_MODE_STOP_FREEZE);
    EPWM_disablePhaseShiftLoad(EPWM1_BASE);

    /* SOCA on every counter-zero -> one ADC sample per period. */
    EPWM_setADCTriggerSource(EPWM1_BASE, EPWM_SOC_A, EPWM_SOC_TBCTR_ZERO);
    EPWM_setADCTriggerEventPrescale(EPWM1_BASE, EPWM_SOC_A, 1U);
    EPWM_enableADCTrigger(EPWM1_BASE, EPWM_SOC_A);

    /* Release TBCLK so the counter runs once capture switches it to COUNT_UP. */
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_TBCLKSYNC);
}

void ndt_mcu_init(void)
{
    Device_init();
    Interrupt_initModule();
    Interrupt_initVectorTable();
    Board_init();          /* SysConfig: pinmux, ADCs, ADCINTs, PPBs, I2C */

    mcu_initTimers();
}

void ndt_mcu_irq_enable(void)
{
    Interrupt_enableGlobal();
}

void ndt_mcu_fatal(void)
{
    ESTOP0;
    for (;;) { }   /* no debugger attached: stay stopped, do not run on */
}

#endif /* NDT_MCU == NDT_MCU_F28002X */
