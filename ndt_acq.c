/**
 * @file  ndt_acq.c
 * @brief Single-element pulse-echo acquisition, CPU-polled, ring-buffered
 *        pre/post-trigger recording — see ndt_acq.h.
 */

#include "ndt_acq.h"
#include "ndt_init.h"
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

/* ═══════════════════════════════════════════════════════════════════════════
 * Sample storage — one ring and one record, and nothing else.
 *
 * g_window is the capture ring. The capture loop writes it circularly and
 * forever, so the crossing can land anywhere in it; nothing outside that
 * loop should read it, because it is not in time order.
 *
 * g_record is the deliverable: one contiguous, chronologically ordered
 * NDT_REC_WINDOW-sample window with the crossing at index
 * NDT_REC_PRE_SAMPLES, assembled once per shot and then left alone until the
 * EEPROM writer has taken it. It exists as its own buffer rather than being
 * streamed out of the ring because a slow consumer must read from storage
 * that is complete and frozen — the EEPROM save is ~97 ms, by which time the
 * ring would long since have been overwritten by the next shot.
 *
 * Together these are 2 KB + 2 KB, against the 12.8 KB pool they replace.
 * ═══════════════════════════════════════════════════════════════════════════ */
static uint16_t           g_window[NDT_REC_WINDOW];
static uint16_t           g_record[NDT_REC_WINDOW];
static ndt_env_info_t     g_info;
static ndt_sweep_result_t g_res;

/* ── Sweep state ─────────────────────────────────────────────────────────── */
static uint16_t g_cmdId     = 0u;
static bool     g_sweeping  = false;
static uint16_t g_threshold = NDT_PPB_TRIP_COUNTS;
static uint32_t g_tFire     = 0u;   /* CPU Timer 0 snapshot at burst start  */
static uint32_t g_startDelayNs;     /* fire -> first sample of the shot     */

/* ── Shot results, handed back by the capture loop ───────────────────────── */
/* The loop records only these; every derived field is computed afterwards,
 * so the per-sample work stays constant and nothing bursty happens inside a
 * 1 us slot. */
static uint16_t g_trigIdx;          /* RING index of the crossing sample    */
static uint32_t g_trigSample;       /* crossing, in samples since the start */
static uint16_t g_tripFlags;        /* trip flags as latched at the crossing*/
static uint16_t g_chEarly;          /* trips suppressed during the pre-fill */


/* ═══════════════════════════════════════════════════════════════════════════
 * Capture — the only timing-critical code. Runs from RAM.
 *
 * One conversion arrives every SAMPLE_PERIOD_NS, i.e. every 100 CPU cycles.
 * The body has to read ADCRESULT0 before the next conversion overwrites it;
 * everything it does not strictly need per sample (peak, range, the unwrap)
 * is left to the caller. If it ever does fall behind, ADCINTOVF latches that
 * and the shot is reported as degraded rather than quietly trusted.
 *
 * Returns true when a record was captured, false when the ToF deadline on
 * CPU Timer 1 expired with no crossing.
 * ═══════════════════════════════════════════════════════════════════════════ */

#pragma CODE_SECTION(ndt_captureWindow, ".TI.ramfunc")
static bool ndt_captureWindow(uint32_t base, uint32_t resultBase)
{
    const uint32_t aFlg = base + ADC_O_INTFLG;      /* conversion complete   */
    const uint32_t aClr = base + ADC_O_INTFLGCLR;
    const uint32_t aEvt = base + ADC_O_EVTSTAT;     /* PPB1 trip flags       */
    const uint32_t aEvC = base + ADC_O_EVTCLR;
    const uint32_t aRes = resultBase + ADC_O_RESULT0;
    const uint32_t aOvf = base + ADC_O_INTOVF;

    /* The ToF deadline, armed at burst start by NDT_acqMarkFire(). Polling
     * TCR.TIF is one register read and a mask — the same cost as the sample
     * counter it replaces, but it measures real time, so it stays correct if
     * TBPRD ever changes. No interrupt is enabled on this timer, precisely
     * so the deadline cannot itself cost a sample. */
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

        /* Wait for this sample. If the flag is already set we were elsewhere
         * — ADCINTOVF records that for us, checked once after the window. */
        while ((HWREGH(aFlg) & ADC_INTFLG_ADCINT1) == 0u) { }
        HWREGH(aClr) = ADC_INTFLG_ADCINT1;

        v     = HWREGH(aRes);
        trips = (uint16_t)(HWREGH(aEvt) & kTrip);

        /* Write-1-to-clear: a direct store beats driverlib's |= here, which
         * would read the clear register back before writing it. */
        if (trips != 0u) { HWREGH(aEvC) = trips; }

        g_window[w] = v;
        w = (uint16_t)((w + 1u) & NDT_REC_MASK);
        s++;

        if (tripped)
        {
            post++;
            if (post >= NDT_REC_POST_SAMPLES)
            {
                /* Sample the overflow flag HERE, while the pacer is still
                 * running and we have just serviced a conversion. Reading it
                 * after the caller freezes the ePWM would always find it
                 * set: one or two more conversions land during the stop
                 * sequence with nobody polling, which is not a lost sample. */
                g_res.missed += ((HWREGH(aOvf) & ADC_INTOVF_ADCINT1) != 0u)
                                ? 1u : 0u;
                NDT_WD_KICK();                      /* record complete      */
                return true;
            }
        }
        else if (!armed)
        {
            /* Until the ring holds a full pre-trigger half, a crossing would
             * be reported against samples left over from the last shot — or,
             * on the first shot, against nothing at all. This doubles as the
             * pulse-ringdown blank (see NDT_REC_ARM_SAMPLES). */
            banked++;
            if (banked >= NDT_REC_ARM_SAMPLES) { armed = true; }

            /* Counted, not silently discarded: a board whose echoes all
             * arrive inside the blind zone looks identical to a dead one
             * unless this is reported. */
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
            /* ToF expired with no echo. Bounds the pre-trigger half only —
             * once tripped, the post half above always runs to completion. */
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

/* Stage 2: turn the ring into the record.
 *
 * The crossing sits at ring index g_trigIdx, and the NDT_REC_PRE_SAMPLES
 * samples before it are the pre-trigger half. Reading out from
 * NDT_REC_PRE_SAMPLES behind the crossing therefore walks the whole ring
 * exactly once, so the unwrap is a plain rotation: one run from the start
 * point to the end of the ring, then one run from the base up to the start
 * point. Two straight copies, no per-sample masking.
 *
 * Deliberately NOT in .TI.ramfunc — the pacer is frozen by the time this
 * runs, so there is no deadline to meet, and RAMM0 has only ~200 words spare
 * for the capture loop that genuinely needs them.
 *
 * On return g_record holds the window in time order, oldest first, with the
 * crossing at index NDT_REC_PRE_SAMPLES. */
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

/* ═══════════════════════════════════════════════════════════════════════════
 * Configuration
 * ═══════════════════════════════════════════════════════════════════════════ */

void NDT_acqInit(void)
{
    NDT_acqSetThreshold(g_threshold);
}

void NDT_acqSetThreshold(uint16_t counts)
{
    if (counts < NDT_PPB_TRIP_MIN) { counts = NDT_PPB_TRIP_MIN; }
    if (counts > NDT_PPB_TRIP_MAX) { counts = NDT_PPB_TRIP_MAX; }

    g_threshold = counts;

    /* Both ADCs: a sweep walks channels across the pair, and the threshold is
     * a property of the measurement, not of the element. */
    ADC_setPPBTripLimits(ADCA_BASE, ADC_PPB_NUMBER1,
                         (int32_t)counts, -(int32_t)counts);
    ADC_setPPBTripLimits(ADCC_BASE, ADC_PPB_NUMBER1,
                         (int32_t)counts, -(int32_t)counts);
}

uint16_t NDT_acqThreshold(void) { return g_threshold; }

/* ═══════════════════════════════════════════════════════════════════════════
 * Sweep control
 * ═══════════════════════════════════════════════════════════════════════════ */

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
    /* Arm the ToF deadline. TIF is write-1-to-clear and CPUTimer_startTimer()
     * does NOT clear it (it masks the bit off before writing), so it has to be
     * cleared explicitly or a stale flag from the previous shot would expire
     * this one immediately. */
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
    base = NDT_rxSelect(ch);
    if (base == 0UL) { return false; }
    resultBase = (base == ADCA_BASE) ? ADCARESULT_BASE : ADCCRESULT_BASE;

    g_chEarly   = 0u;
    g_trigIdx   = 0u;
    g_trigSample = 0u;
    g_tripFlags = 0u;

    /* Last channel's record is about to be destroyed along with the ring. */
    g_info.valid = 0u;

    ADC_clearPPBEventStatus(base, ADC_PPB_NUMBER1,
                            ADC_EVT_TRIPHI | ADC_EVT_TRIPLO);
    ADC_clearInterruptStatus(base, ADC_INT_NUMBER1);
    ADC_clearInterruptOverflowStatus(base, ADC_INT_NUMBER1);

    /* Fire moment -> first sample, in ns. CPU Timer 0 is a down-counter, so
     * elapsed = old - new. Snapshotted before the pacer is released, so it
     * covers the burst, the transmit-to-receive dead time and the T/R switch.
     *
     * Known systematic offset: ePWM1 generates its first SOCA one full period
     * after the counter is released, not at the instant of release, so the
     * true fire -> first-sample delay is about SAMPLE_PERIOD_NS + tSH longer
     * than this. That is under 1.2 us, i.e. ~1.6 mm of range at cp nominal —
     * well inside the 2.65 mm one-sample resolution, so it is recorded as a
     * known bias rather than corrected by a guess. Measure it on hardware if
     * absolute range accuracy below one sample ever matters. */
    tArm           = CPUTimer_getTimerCount(CPUTIMER0_BASE);
    g_startDelayNs = (uint32_t)(g_tFire - tArm) * CPUTIMER_NS_PER_TICK;

    /* Arm the pacer: counter to zero, then run. */
    EPWM_setTimeBaseCounter(EPWM1_BASE, 0u);
    EPWM_setTimeBaseCounterMode(EPWM1_BASE, EPWM_COUNTER_MODE_UP);

    got = ndt_captureWindow(base, resultBase);

    EPWM_setTimeBaseCounterMode(EPWM1_BASE, EPWM_COUNTER_MODE_STOP_FREEZE);
    CPUTimer_stopTimer(CPUTIMER1_BASE);        /* disarm the ToF deadline */

    /* ── Post-window bookkeeping ─────────────────────────────────────────── */

    /* The capture loop already read ADCINTOVF — it had to, while the pacer
     * was still running — and counted it into g_res.missed. A conversion that
     * completed while the previous flag was still pending means, on a polled
     * capture, exactly one thing: the CPU was inside an interrupt and a
     * sample was lost. Every sample after that point in the shot is shifted,
     * so the shot is reported as degraded rather than silently trusted. Clear
     * it here so the next shot starts clean. */
    ADC_clearInterruptOverflowStatus(base, ADC_INT_NUMBER1);

    g_res.early = (uint16_t)(g_res.early + g_chEarly);
    g_res.channels_done++;

    if (!got)
    {
        /* No crossing inside the ToF deadline. No record, nothing to save;
         * per_ch[ch] stays 0 and the caller skips the EEPROM write. */
        g_res.timedout++;
        g_res.per_ch[ch] = 0u;
        NDT_wdService();
        return false;
    }

    /* Unwrap the ring into the record. Only after this returns does a
     * complete, time-ordered record exist — and only then is it handed to a
     * consumer. This is the seam the whole arrangement exists to create. */
    ndt_buildRecord();

    /* Derive everything the capture loop deliberately did not compute. */
    peak = 0u;
    for (i = 0u; i < NDT_REC_WINDOW; i++)
    {
        int16_t d = (int16_t)((int16_t)g_record[i] - 2048);
        if (d < 0) { d = (int16_t)-d; }
        if ((uint16_t)d > peak) { peak = (uint16_t)d; }
    }

    /* t_ns is the arrival time of the CROSSING, not of the record's first
     * sample — the first sample precedes it by NDT_REC_PRE_SAMPLES. */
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

    NDT_wdService();
    return true;
}

void NDT_acqEndSweep(void)
{
    g_sweeping = false;
}

/* ═══════════════════════════════════════════════════════════════════════════
 * Accessors
 * ═══════════════════════════════════════════════════════════════════════════ */

const ndt_sweep_result_t *NDT_acqResult(void) { return &g_res; }

const ndt_env_info_t *NDT_acqRecordInfo(void)    { return &g_info; }
ndt_env_info_t       *NDT_acqRecordInfoMut(void) { return &g_info; }
uint16_t             *NDT_acqRecord(void)        { return g_record; }

uint32_t NDT_acqRangeCm(uint32_t t_ns)
{
    /* range = cp * t / 2. Grouped to stay inside 32 bits: t_us * cp / 2e4
     * peaks at 40 000 * 5300 = 212e6, well under 2^32, giving cm. */
    return ((t_ns / 1000u) * NDT_CP_MPS_NOM) / 20000u;
}
