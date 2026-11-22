/* Single-element pulse-echo acquisition: CPU-polled capture into a ring with
 * pre/post-trigger halves, unwrapped into one record per shot. */

#include "ndt_acq.h"
#include "ndt_init.h"
#include "Hardware/Hal/ndt_mcu.h"   /* watchdog service */
#include "Hardware/Hal/ndt_afe.h"   /* receive-path retarget */
#include "driverlib.h"
#include "device.h"
#include "board.h"


#if (NDT_WD_ENABLED != 0)
#define NDT_WD_KICK()                                              \
    do {                                                           \
        EALLOW;                                                    \
        HWREGH(WD_BASE + SYSCTL_O_WDKEY) = SYSCTL_WD_ENRSTKEY;     \
        HWREGH(WD_BASE + SYSCTL_O_WDKEY) = SYSCTL_WD_RSTKEY;       \
        EDIS;                                                      \
    } while (0)
#else
#define NDT_WD_KICK()   do { } while (0)
#endif


static uint16_t           g_window[NDT_REC_WINDOW];
static uint16_t           g_record[NDT_REC_WINDOW];
static ndt_env_info_t     g_info;
static ndt_sweep_result_t g_res;

static uint16_t g_cmdId     = 0u;
static bool     g_sweeping  = false;
static uint16_t g_threshold = NDT_PPB_TRIP_COUNTS;
static uint32_t g_tFire     = 0u;   /* CPU Timer 0 snapshot at burst start  */
static uint32_t g_startDelayNs;     /* fire -> first sample of the shot     */

/* The capture loop records only these; derived fields are computed after it
 * returns, so per-sample work stays constant inside the 1 us slot. */
static uint16_t g_trigIdx;          /* RING index of the crossing sample    */
static uint32_t g_trigSample;       /* crossing, in samples since the start */
static uint16_t g_tripFlags;        /* trip flags as latched at the crossing*/
static uint16_t g_chEarly;          /* trips suppressed during the pre-fill */


#pragma CODE_SECTION(ndt_captureWindow, ".TI.ramfunc")
static bool ndt_captureWindow(uint32_t base, uint32_t resultBase)
{
    const uint32_t aFlg = base + ADC_O_INTFLG;      /* conversion complete   */
    const uint32_t aClr = base + ADC_O_INTFLGCLR;
    const uint32_t aEvt = base + ADC_O_EVTSTAT;     /* PPB1 trip flags       */
    const uint32_t aEvC = base + ADC_O_EVTCLR;
    const uint32_t aRes = resultBase + ADC_O_RESULT0;
    const uint32_t aOvf = base + ADC_O_INTOVF;

    /* ToF deadline, armed at burst start by NDT_acqMarkFire(). Polling TCR.TIF
     * measures real time, so it survives a TBPRD change; no interrupt is
     * enabled on this timer so the deadline cannot itself cost a sample. */
    const uint32_t aTof = CPUTIMER1_BASE + CPUTIMER_O_TCR;

    const uint16_t kTrip = (uint16_t)(ADC_EVTSTAT_PPB1TRIPHI |
                                      ADC_EVTSTAT_PPB1TRIPLO);

    uint16_t w       = 0u;      /* ring write index                          */
    uint16_t banked  = 0u;      /* pre-trigger samples collected so far      */
    uint16_t post    = 0u;      /* samples stored since the crossing         */
    uint32_t s       = 0u;      /* samples since the window opened           */
    bool     armed   = false;   /* the pre-trigger half holds real data      */
    bool     tripped = false;

    for (;;)
    {
        uint16_t v;
        uint16_t trips;

        /* If the flag is already set we were elsewhere — ADCINTOVF records it. */
        while ((HWREGH(aFlg) & ADC_INTFLG_ADCINT1) == 0u) { }
        HWREGH(aClr) = ADC_INTFLG_ADCINT1;

        v     = HWREGH(aRes);
        trips = (uint16_t)(HWREGH(aEvt) & kTrip);

        /* Write-1-to-clear: a direct store avoids driverlib's read-back. */
        if (trips != 0u) { HWREGH(aEvC) = trips; }

        g_window[w] = v;
        w = (uint16_t)((w + 1u) & NDT_REC_MASK);
        s++;

        if (tripped)
        {
            post++;
            if (post >= NDT_REC_POST_SAMPLES)
            {
                /* Sampled here, while the pacer still runs: read after the
                 * caller freezes the ePWM it would always be set, since a
                 * conversion lands during the stop with nobody polling. */
                g_res.missed += ((HWREGH(aOvf) & ADC_INTOVF_ADCINT1) != 0u)
                                ? 1u : 0u;
                NDT_WD_KICK();                      /* record complete      */
                return true;
            }
        }
        else if (!armed)
        {
            /* Before the pre-trigger half is full a crossing would be reported
             * against stale samples. Doubles as the ringdown blank. */
            banked++;
            if (banked >= NDT_REC_ARM_SAMPLES) { armed = true; }

            /* Counted, not discarded: all-echoes-in-the-blind-zone must not
             * look like a dead board. */
            if (trips != 0u) { g_chEarly++; }
        }
        else if (trips != 0u)
        {
            tripped     = true;
            g_trigIdx   = (uint16_t)((w - 1u) & NDT_REC_MASK);
            g_trigSample = s - 1u;
            g_tripFlags = trips;
            post        = 1u;          /* the crossing is post sample 0 */

            NDT_WD_KICK();                          /* crossing found       */
        }
        else if ((HWREGH(aTof) & CPUTIMER_TCR_TIF) != 0u)
        {
            /* Bounds the pre-trigger half only — once tripped, the post half
             * always runs to completion. */
            g_res.missed += ((HWREGH(aOvf) & ADC_INTOVF_ADCINT1) != 0u)
                            ? 1u : 0u;
            return false;
        }
        else
        {
            /* still listening */
        }
    }
}

/* Reading out from NDT_REC_PRE_SAMPLES behind the crossing walks the ring
 * exactly once, so the unwrap is a rotation: two straight copies, no
 * per-sample masking. Not in .TI.ramfunc — the pacer is frozen by now, and
 * RAMM0 has only ~200 words spare for the capture loop.
 *
 * On return g_record is in time order, crossing at NDT_REC_PRE_SAMPLES. */
static void ndt_buildRecord(void)
{
    const uint16_t start =
        (uint16_t)((g_trigIdx + NDT_REC_WINDOW - NDT_REC_PRE_SAMPLES) &
                   NDT_REC_MASK);
    const uint16_t firstRun = (uint16_t)(NDT_REC_WINDOW - start);
    uint16_t i;

    for (i = 0u; i < firstRun; i++)
    {
        g_record[i] = g_window[(uint16_t)(start + i)];
    }
    for (i = 0u; i < start; i++)
    {
        g_record[(uint16_t)(firstRun + i)] = g_window[i];
    }
}

void NDT_acqInit(void)
{
    NDT_acqSetThreshold(g_threshold);
}

void NDT_acqSetThreshold(uint16_t counts)
{
    if (counts < NDT_PPB_TRIP_MIN) { counts = NDT_PPB_TRIP_MIN; }
    if (counts > NDT_PPB_TRIP_MAX) { counts = NDT_PPB_TRIP_MAX; }

    g_threshold = counts;

    /* Both ADCs: a sweep walks channels across the pair. */
    ADC_setPPBTripLimits(ADCA_BASE, ADC_PPB_NUMBER1,
                         (int32_t)counts, -(int32_t)counts);
    ADC_setPPBTripLimits(ADCC_BASE, ADC_PPB_NUMBER1,
                         (int32_t)counts, -(int32_t)counts);
}

uint16_t NDT_acqThreshold(void) { return g_threshold; }

void NDT_acqBeginSweep(uint16_t cmd_id)
{
    uint16_t i;

    g_info.cmd_id     = cmd_id;
    g_info.channel    = 0u;
    g_info.t_ns       = 0u;
    g_info.range_cm   = 0u;
    g_info.peak       = 0u;
    g_info.trip_flags = 0u;
    g_info.trig_index = NDT_REC_PRE_SAMPLES;
    g_info.samples    = NDT_REC_WINDOW;
    g_info.valid      = 0u;

    g_res.cmd_id        = cmd_id;
    g_res.count         = 0u;
    g_res.early         = 0u;
    g_res.timedout      = 0u;
    g_res.missed        = 0u;
    g_res.channels_done = 0u;
    for (i = 0u; i < NDT_CH_COUNT; i++) { g_res.per_ch[i] = 0u; }

    g_cmdId    = cmd_id;
    g_sweeping = true;
}

void NDT_acqMarkFire(void)
{
    /* TIF is write-1-to-clear and CPUTimer_startTimer() does NOT clear it, so
     * a stale flag from the previous shot would expire this one immediately. */
    CPUTimer_stopTimer(CPUTIMER1_BASE);
    CPUTimer_setPeriod(CPUTIMER1_BASE, NDT_TOF_TICKS - 1UL);
    CPUTimer_reloadTimerCounter(CPUTIMER1_BASE);
    CPUTimer_clearOverflowFlag(CPUTIMER1_BASE);
    CPUTimer_startTimer(CPUTIMER1_BASE);

    g_tFire = CPUTimer_getTimerCount(CPUTIMER0_BASE);
}

bool NDT_acqRunChannel(uint16_t ch)
{
    uint32_t base;
    uint32_t resultBase;
    uint32_t tArm;
    uint32_t tCross;
    uint16_t peak;
    uint16_t i;
    bool     got;

    if ((ch >= NDT_CH_COUNT) || !g_sweeping) { return false; }

    /* Point the single RF SOC at this element. */
    base = ndt_afe_rx_select(ch);
    if (base == 0UL) { return false; }
    resultBase = (base == ADCA_BASE) ? ADCARESULT_BASE : ADCCRESULT_BASE;

    g_chEarly   = 0u;
    g_trigIdx   = 0u;
    g_trigSample = 0u;
    g_tripFlags = 0u;

    /* The previous record dies with the ring. */
    g_info.valid = 0u;

    ADC_clearPPBEventStatus(base, ADC_PPB_NUMBER1,
                            ADC_EVT_TRIPHI | ADC_EVT_TRIPLO);
    ADC_clearInterruptStatus(base, ADC_INT_NUMBER1);
    ADC_clearInterruptOverflowStatus(base, ADC_INT_NUMBER1);

    /* Fire -> first sample, in ns; Timer 0 counts down, so elapsed = old - new.
     * Taken before the pacer is released, so it covers the burst, the dead time
     * and the T/R switch.
     *
     * Known bias: ePWM1 issues its first SOCA one full period after release, so
     * the true delay is ~SAMPLE_PERIOD_NS + tSH longer (<1.2 us, ~1.6 mm —
     * inside the 2.65 mm one-sample resolution). Recorded, not guessed at. */
    tArm           = CPUTimer_getTimerCount(CPUTIMER0_BASE);
    g_startDelayNs = (uint32_t)(g_tFire - tArm) * CPUTIMER_NS_PER_TICK;

    EPWM_setTimeBaseCounter(EPWM1_BASE, 0u);
    EPWM_setTimeBaseCounterMode(EPWM1_BASE, EPWM_COUNTER_MODE_UP);

    got = ndt_captureWindow(base, resultBase);

    EPWM_setTimeBaseCounterMode(EPWM1_BASE, EPWM_COUNTER_MODE_STOP_FREEZE);
    CPUTimer_stopTimer(CPUTIMER1_BASE);        /* disarm the ToF deadline */

    /* The capture loop already counted ADCINTOVF into g_res.missed. On a polled
     * capture it means one thing: the CPU was in an interrupt and a sample was
     * lost, shifting everything after it. Cleared so the next shot is clean. */
    ADC_clearInterruptOverflowStatus(base, ADC_INT_NUMBER1);

    g_res.early = (uint16_t)(g_res.early + g_chEarly);
    g_res.channels_done++;

    if (!got)
    {
        /* No crossing: no record, per_ch[ch] stays 0, caller skips the save. */
        g_res.timedout++;
        g_res.per_ch[ch] = 0u;
        ndt_mcu_wd_service();
        return false;
    }

    /* Only after this returns does a complete, time-ordered record exist. */
    ndt_buildRecord();

    peak = 0u;
    for (i = 0u; i < NDT_REC_WINDOW; i++)
    {
        int16_t d = (int16_t)((int16_t)g_record[i] - 2048);
        if (d < 0) { d = (int16_t)-d; }
        if ((uint16_t)d > peak) { peak = (uint16_t)d; }
    }

    /* Arrival time of the CROSSING; the first sample precedes it by
     * NDT_REC_PRE_SAMPLES. */
    tCross = g_startDelayNs + (g_trigSample * SAMPLE_PERIOD_NS);

    g_info.cmd_id     = g_cmdId;
    g_info.channel    = ch;
    g_info.t_ns       = tCross;
    g_info.range_cm   = (uint16_t)NDT_acqRangeCm(tCross);
    g_info.peak       = peak;
    g_info.trip_flags = g_tripFlags;
    g_info.trig_index = NDT_REC_PRE_SAMPLES;
    g_info.samples    = NDT_REC_WINDOW;
    g_info.valid      = 1u;

    g_res.per_ch[ch] = 1u;
    g_res.count      = (uint16_t)(g_res.count + 1u);

    ndt_mcu_wd_service();
    return true;
}

void NDT_acqEndSweep(void)
{
    g_sweeping = false;
}

const ndt_sweep_result_t *NDT_acqResult(void) { return &g_res; }

const ndt_env_info_t *NDT_acqRecordInfo(void)    { return &g_info; }
ndt_env_info_t       *NDT_acqRecordInfoMut(void) { return &g_info; }
uint16_t             *NDT_acqRecord(void)        { return g_record; }

uint32_t NDT_acqRangeCm(uint32_t t_ns)
{
    /* range = cp * t / 2, grouped to stay inside 32 bits: t_us * cp / 2e4
     * peaks at 40 000 * 5300 = 212e6. Result in cm. */
    return ((t_ns / 1000u) * NDT_CP_MPS_NOM) / 20000u;
}
