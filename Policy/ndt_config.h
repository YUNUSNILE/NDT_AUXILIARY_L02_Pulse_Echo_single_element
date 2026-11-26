/**
 * @file  ndt_config.h
 * @brief Single place for every application-level policy AND board constant.
 * ── Method: L(0,2) pulse-echo, single element ──────────────────────────────
 * One FIRE command performs EIGHT separate pulse-echo shots, strictly one
 * after another. An element pulses, flips to receive, and listens for its
 * entire 100 m round-trip window; only when that window closes does the next
 * element pulse. No two elements are ever active at the same time, and
 * nothing is sampled on any channel other than the one that just fired.
 *
 * That serialisation is what makes a single 1 MSps ADC sufficient: the whole
 * conversion budget goes to one channel instead of being shared eight ways.
 */

#ifndef NDT_CONFIG_H
#define NDT_CONFIG_H

/* ═══════════════════════════════════════════════════════════════════════════
 * Build mode — PRODUCTION (real collar: MAX14808, AD8334/TLV9354, taps, EEPROM)
 *
 * Supply rails are verified before HV, the THP over-temperature input is read,
 * and sweeps start on the I2CB FIRE command. This is the shipping state.
 *
 * Three knobs can take this to a bare-LaunchPad bench build for scope work on
 * the excitation waveform. They are independent; flip only what the bench
 * actually lacks:
 *
 *   knob                       production   bench (LAUNCHXL-F280025C)
 *   NDT_TRIGGER_SOURCE         NDT_TRIG_I2C NDT_TRIG_PERIODIC
 *   NDT_TAPS_ENABLED           1            0   (no tap divider fitted)
 *   NDT_THERMAL_CHECK_ENABLED  1            0   (THP floats, no pulser)
 *
 * Each has its own block below explaining what breaks if it is wrong for the
 * hardware in front of you. The two 0 settings are NOT cosmetic: taps off
 * energises HV without verifying a single rail, and the thermal check off
 * keeps driving a MAX14808 that is reporting over-temperature. Neither may
 * reach the real collar.
 *
 * Nothing in the signal path is conditional — the burst generator, the 1 MSps
 * capture, the channel/receive maps and every timing constant are the same in
 * both modes, which is what makes the bench trace meaningful.
 * ═══════════════════════════════════════════════════════════════════════════ */

/* ═══════════════════════════════════════════════════════════════════════════
 * Hardware composition — which adapter implements each port
 *
 * Every port in Hal/ is a vendor-neutral header with one or more adapters
 * behind it. These three lines choose which adapter compiles; the unselected
 * ones guard themselves out and become empty translation units, so the whole
 * folder can stay in the build and no .cproject edit is ever needed.
 *
 * ── To retarget the MCU ──────────────────────────────────────────────────
 *   1. Write Hal/mcu_<part>.c against Hal/ndt_mcu.h.
 *   2. Add NDT_MCU_<PART> below and point NDT_MCU at it.
 *   3. Replace the SysConfig board files and the linker command file.
 * Nothing in Policy/, main.c or Drivers/ changes — none of them can see a
 * register. The two exceptions are called out in Hal/ndt_mcu.h: the capture
 * loop in ndt_acq.c and the tone-burst generator are both cycle-budgeted and
 * stay device-specific on purpose.
 *
 * ── To change the pulser or the EEPROM ───────────────────────────────────
 * Same shape: a new adapter against Hal/ndt_pulser.h or Hal/ndt_nvm.h, plus
 * the matching line here. The chip driver itself lives in Drivers/ and the
 * adapter is what binds it to this board's pins and transport.
 * ═══════════════════════════════════════════════════════════════════════════ */
#define NDT_MCU_F28002X          (1)
#define NDT_MCU                  NDT_MCU_F28002X

#define NDT_PULSER_MAX14808      (1)
#define NDT_PULSER               NDT_PULSER_MAX14808

#define NDT_NVM_M24M01E          (1)
#define NDT_NVM                  NDT_NVM_M24M01E

/* The analog front end is part of the MCU adapter set (it is ADC and GPIO on
 * the same device), so it follows NDT_MCU rather than having a knob of its
 * own. Split it out if a board ever puts the AFE behind a separate part. */

/* ═══════════════════════════════════════════════════════════════════════════
 * GPIO pin IDs (F280025 GPIO indices; chip package pins in comments)
 * ═══════════════════════════════════════════════════════════════════════════ */

/* ── MAX14808 mode / current / fault pins ───────────────────────────────── */
#define PIN_MODE0       39U   /* chip pin 56 — HIGH = octal three-level      */
#define PIN_MODE1       42U   /* chip pin 57 — LOW  = octal three-level      */
#define PIN_THP         13U   /* chip pin 35 — thermal fault, active-low     */

/* ── Board-level enables / status ───────────────────────────────────────── */
#define PIN_PULSER_EN   25U   /* chip pin 42 — HV supply enable              */
#define PIN_ANALOG_EN   17U   /* chip pin 40 — AD8334 + TLV9354 enable       */
#define PIN_MCU_LED     16U   /* chip pin 39                                 */
#define PIN_EEPROM_WC   33U   /* M24M01E write-control: LOW = writes enabled */

/* ── AFE gain-select pins (AD8334), four selectable levels ──────────────── */
#define PIN_AFE_GAIN_A1  31U
#define PIN_AFE_GAIN_A2  30U
#define PIN_AFE_GAIN_B1   4U
#define PIN_AFE_GAIN_B2   8U

/* ── Pulser DINP (A-side) and DINN (B-side) ─────────────────────────────── */
#define PIN_DINP_CH1     6U
#define PIN_DINP_CH2    15U
#define PIN_DINP_CH3    10U
#define PIN_DINP_CH4     5U
#define PIN_DINP_CH5     1U
#define PIN_DINP_CH6    40U
#define PIN_DINP_CH7    41U
#define PIN_DINP_CH8     7U

#define PIN_DINN_CH1    14U
#define PIN_DINN_CH2    34U
#define PIN_DINN_CH3     9U
#define PIN_DINN_CH4    45U
#define PIN_DINN_CH5     0U
#define PIN_DINN_CH6    23U
#define PIN_DINN_CH7    22U
#define PIN_DINN_CH8    44U

/* All drive pins, for the "everything low" clamp state.
 *   port A: DINP {1,5,6,7,10,15} + DINN {0,9,14,22,23}
 *   port B: DINP {40,41}         + DINN {34,44,45}      (bit = index - 32) */
#define GPIOA_ALL_MASK  0x00C0C6E3UL
#define GPIOB_ALL_MASK  0x00003304UL

#define NDT_CH_COUNT    (8u)

/*       ch       DINP                        DINN
 *                portA         portB         portA         portB           */
#define NDT_CH_MASKS_INIT \
  { /* 0 CH1 */ { 0x00000040UL, 0x00000000UL, 0x00004000UL, 0x00000000UL }, \
    /* 1 CH2 */ { 0x00008000UL, 0x00000000UL, 0x00000000UL, 0x00000004UL }, \
    /* 2 CH3 */ { 0x00000400UL, 0x00000000UL, 0x00000200UL, 0x00000000UL }, \
    /* 3 CH4 */ { 0x00000020UL, 0x00000000UL, 0x00000000UL, 0x00002000UL }, \
    /* 4 CH5 */ { 0x00000002UL, 0x00000000UL, 0x00000001UL, 0x00000000UL }, \
    /* 5 CH6 */ { 0x00000000UL, 0x00000100UL, 0x00800000UL, 0x00000000UL }, \
    /* 6 CH7 */ { 0x00000000UL, 0x00000200UL, 0x00400000UL, 0x00000000UL }, \
    /* 7 CH8 */ { 0x00000080UL, 0x00000000UL, 0x00000000UL, 0x00001000UL } }


#define NDT_RX_ADCA     (0u)
#define NDT_RX_ADCC     (1u)

/*            ch   which ADC     ADCIN index                                 */
#define NDT_RX_MAP_INIT \
  { /* 0 */ { NDT_RX_ADCA,  6u }, \
    /* 1 */ { NDT_RX_ADCC,  6u }, \
    /* 2 */ { NDT_RX_ADCA,  3u }, \
    /* 3 */ { NDT_RX_ADCA,  2u }, \
    /* 4 */ { NDT_RX_ADCA,  9u }, \
    /* 5 */ { NDT_RX_ADCC, 14u }, \
    /* 6 */ { NDT_RX_ADCC, 11u }, \
    /* 7 */ { NDT_RX_ADCC, 10u } }


#define PZT_FREQ_HZ           100000UL
#define BURST_HALF_TICKS      500U     /* 5.000 us at 10 ns/tick             */

#define HV_SETTLE_US          500U
#define CPUTIMER_NS_PER_TICK  10U      /* CPU Timer 0, prescaler 0, 100 MHz  */

/* 5 carrier cycles -> tenv = 50 us. This is the envelope duration every
 * geometry constant below is expressed in. */
#define NDT_BURST_CYCLES_MIN     (5u)
#define NDT_BURST_CYCLES_MAX     (10u)
#define NDT_BURST_CYCLES_DEFAULT (5u)

#define NDT_TENV_US              (50u)


#define NDT_TR_DEADTIME_US       (5u)

/* ── Sample pacer ─────────────────────────────────────────────────────────
 * F28002x has NO ePWM clock divider: there is no PERCLKDIVSEL register, no
 * SysCtl_setEPWMClockDivider(), and no divider node in the SysConfig clock
 * tree. EPWMCLK = SYSCLK = 100 MHz, so one TBCLK tick is 10 ns with both
 * ePWM prescalers at /1. (epwm.h's "at reset EPWMCLK is half of SYSCLK" is
 * stale boilerplate for this part, and this file believed it until
 * 2026-10-13: EPWMCLK_TICK_NS used to read 20, which made every figure
 * derived from SAMPLE_PERIOD_NS a factor of two wrong.)
 *
 * Measured on a LAUNCHXL-F280025C by Envelope_record_of_1ms: 1000.01 ns per
 * sample with TBPRD = 99, confirmed independently by its plots showing a
 * 100 kHz carrier at 10 samples per cycle. Hal/mcu_f28002x.c derives TBPRD as
 * SAMPLE_PERIOD_EPWM_TICKS - 1, so 100 ticks here IS that measured setting.
 *
 * The ADC must keep up with this, and the budget closes at SYSCLK/8 with
 * room to spare. Per datasheet SPRSP45C Table 6-14, tEOC is tabulated per
 * prescaler in SYSCLK cycles -- it is NOT a fixed 10.5 ADCCLK across the
 * table (that figure is only the ratio-2 row; at ratio 8 it is 10.1 ADCCLK):
 *
 *   ADCCLK:SYSCLK = 8  ->  tEOC = 81 SYSCLK = 810 ns
 *   tSH = (ACQPS+1) x 10 ns = 170 ns at ACQPS 16
 *   ------------------------------------------------
 *   total                      980 ns of the 1000 ns slot
 *
 * tEOC is measured from the END of the S+H window (same table's definition),
 * so those two add rather than overlap. That leaves 190 ns of slot for S+H,
 * against the 75 ns datasheet minimum and the 170 ns configured -- i.e. 20 ns
 * spare, and deterministically so: ePWM and ADC are both clocked from SYSCLK,
 * so there is no jitter to eat the margin.
 *
 * ADC_CLK_DIV_8_0 in ndt_board.syscfg is therefore correct and deliberate.
 * Do not "fix" it to /4 on the assumption that 10.5 ADCCLK applies at every
 * prescaler -- that mistake was made and reverted on 2026-10-18. */
#define EPWMCLK_TICK_NS            10U
#define SAMPLE_PERIOD_EPWM_TICKS   100U
#define SAMPLE_PERIOD_NS           (SAMPLE_PERIOD_EPWM_TICKS * EPWMCLK_TICK_NS)

/* Samples per microsecond — exact only because SAMPLE_PERIOD_NS is 1000. */
#define NDT_SAMPLES_PER_US         (1000U / SAMPLE_PERIOD_NS)

#define NDT_CP_MPS_SLOW          (5290u)
#define NDT_CP_MPS_NOM           (5300u)
#define NDT_RANGE_M              (100u)


/* ═══════════════════════════════════════════════════════════════════════════
 * Record geometry — ring + post-trigger window
 *
 * Ported from Envelope_record_of_1ms, the bench model of this capture path.
 * ONE FIRE produces EIGHT records, one per channel, and nothing more: each
 * shot keeps the first honoured threshold crossing and discards the rest of
 * its listen window. (The scheme this replaced kept up to eight 100-sample
 * echoes per channel, 64 per sweep, and had no pre-trigger history at all —
 * its record began AT the crossing, so the rise out of the noise was never
 * captured.)
 *
 * A single ring of PRE+POST samples is used rather than a free-running ring
 * plus a second buffer started on the trip. The sample that trips is the one
 * being written, so it belongs to both halves, and switching destinations
 * between two conversions costs time the 1 us slot does not have. Reading
 * the one ring out from PRE samples behind the crossing is the same window
 * with no seam and no sample that can fall between the halves.
 *
 * NDT_REC_WINDOW must stay a power of two — the capture loop masks the ring
 * index instead of comparing it.
 *
 * Range consequences at NDT_CP_MPS_NOM, 1 us/sample:
 *   - the ring must bank NDT_REC_ARM_SAMPLES samples before a crossing can
 *     be honoured, so the first 512 us after the burst is BLIND. Minimum
 *     one-way range is therefore ~1.36 m; echoes nearer than that are
 *     suppressed (counted in ndt_sweep_result_t.early) and the shot keeps
 *     waiting for a later crossing.
 *   - the post half carries 512 us of echo tail, another ~1.36 m of range.
 *   - the record spans 1024 us in total, ~20 envelope durations at
 *     NDT_TENV_US, with the crossing exactly in the middle.
 * ═══════════════════════════════════════════════════════════════════════════ */
#define NDT_REC_PRE_SAMPLES      (512u)
#define NDT_REC_POST_SAMPLES     (512u)
#define NDT_REC_WINDOW           (NDT_REC_PRE_SAMPLES + NDT_REC_POST_SAMPLES)
#define NDT_REC_MASK             (NDT_REC_WINDOW - 1u)

/* Records per channel. One, by construction — see above. */
#define NDT_REC_PER_CH           (1u)

/* ── Time-of-flight deadline ──────────────────────────────────────────────
 * How long one element may listen without a crossing before the shot is
 * given up and the next element fires. Bounds the PRE half only: once the
 * threshold trips, the POST half always runs to completion, or a late echo
 * would yield a truncated record.
 *
 * Enforced by CPU Timer 1 as real wall-clock time, not by counting samples.
 * A sample count is a duration only at one particular sample rate, and this
 * project has already been wrong about its own rate once (see the pacer note
 * above); a timer is right regardless of what TBPRD ends up being. CPU
 * Timer 1 runs with NO interrupt — the capture loop polls its TCR.TIF — so
 * the deadline itself cannot cost an ADC sample.
 *
 * Armed at burst start by NDT_acqMarkFire(), so it shares t = 0 with the
 * recorded arrival times. 40 ms covers 106 m one-way at NDT_CP_MPS_NOM,
 * against the NDT_RANGE_M screening requirement. */
#define NDT_TOF_TIMEOUT_MS       (40u)

/* No cast here on purpose: ndt_acq.h range-checks this in an #if, and the
 * preprocessor reads a cast as a call to an undefined identifier. The UL
 * literal is what forces the arithmetic wide enough. */
#define NDT_TOF_TICKS            ((NDT_TOF_TIMEOUT_MS * 1000000UL) / \
                                  CPUTIMER_NS_PER_TICK)

/* Pulse-ringdown blanking. Subsumed by the pre-trigger fill, which is longer
 * and mandatory, so this is documentation unless raised above
 * NDT_REC_PRE_SAMPLES. The capture loop arms on whichever is larger. */
#define NDT_BLANK_SAMPLES        (200u)

#define NDT_REC_ARM_SAMPLES      ((NDT_BLANK_SAMPLES > NDT_REC_PRE_SAMPLES) ? \
                                  NDT_BLANK_SAMPLES : NDT_REC_PRE_SAMPLES)


#define NDT_PPB_TRIP_COUNTS      (150u)
#define NDT_PPB_TRIP_MIN         (4u)
#define NDT_PPB_TRIP_MAX         (2047u)

/* Legacy names retained where the meaning is unchanged, so ndt_store.h and
 * the I2CB stream descriptors keep reading naturally. */
#define NDT_ASCAN_CHANNELS       NDT_CH_COUNT

/* ═══════════════════════════════════════════════════════════════════════════
 * Watchdog
 *
 * Device_init() disables the watchdog; Hal/mcu_f28002x.c re-enables it.
 *
 *   WDCLK   = INTOSC1 (10 MHz) / 512 / 16 = 1220.7 Hz
 *   timeout = 256 WDCLK / 1220.7 Hz       = 209.7 ms
 *
 * Serviced at: the top of every ndt_sm_step(), FIRE start, the threshold
 * crossing and the completion of the record inside the capture loop, and
 * each EEPROM page write. Deliberately NOT serviced on every sample, so a
 * capture loop that stops making progress — or a wedged main loop — still
 * resets the device.
 *
 * Worst case between services is one silent channel window (the full ToF
 * deadline, no crossing, so no in-loop service) plus the post half and HV
 * settle: 40 + 0.512 + 0.5 = ~41 ms, a 5.1x margin. Any increase to
 * NDT_TOF_TIMEOUT_MS must be checked against this. The per-channel EEPROM
 * save is ~97 ms but services the watchdog once per 256-byte page.
 * ═══════════════════════════════════════════════════════════════════════════ */
#define NDT_WD_ENABLED           (1)
#define NDT_WD_TIMEOUT_MS        (209u)   /* informational; set by the divisors */

/* ═══════════════════════════════════════════════════════════════════════════
 * Supply-rail monitoring
 *
 * NDT_TAPS_ENABLED 1 (production): ndt_afe_check_supplies() forces ADCA SOC4-8,
 * compares each tap against g_tapExpected within TAP_TOL_PCT, and returns the
 * STATUS_*_OK bits. NDT_ST_FIRE diverts to NDT_ST_VOLTAGE_FAULT unless all
 * five are in range, so HV is never energised on an unverified rail.
 *
 * Set to 0 ONLY for a board with no tap divider fitted (a bare LaunchPad).
 * There, every tap reads near 0 counts, no rail bit is ever set, and every
 * sweep would divert to NDT_ST_VOLTAGE_FAULT — nothing would pulse. At 0,
 * ndt_afe_check_supplies() zeroes the tap buffer and returns
 * STATUS_ALL_RAILS_OK without converting, which also avoids its unbounded
 * `while (!ADC_getInterruptStatus(ADCA_BASE, ADC_INT_NUMBER2))` spin.
 *
 * That bypass reports rails it has not measured, so it must not ship. It also
 * compiles out g_tapExpected / g_tapOkBit / g_tapSoc and afe_tapInRange() in
 * Hal/afe_f28002x.c — purely to keep the build warning-clean; the expected
 * values themselves are never conditional.
 *
 * ADCA SOC4-8 and ADCINT2 are configured in ndt_board.syscfg and are
 * software-forced only, so the syscfg needs no change either way.
 * ═══════════════════════════════════════════════════════════════════════════ */
#define NDT_TAPS_ENABLED (1)

#define NUM_TAPS         5U
#define ADC_VREF_MV      3300U
#define ADC_FULL_COUNTS  4095U
#define MV_TO_COUNTS(mv) ((uint16_t)(((uint32_t)(mv) * ADC_FULL_COUNTS) / ADC_VREF_MV))
#define TAP_TOL_PCT      5U

/* ═══════════════════════════════════════════════════════════════════════════
 * Status-flag word (I2CB cmd 0x03)
 * ═══════════════════════════════════════════════════════════════════════════ */
#define STATUS_VPP_OK        0x0001U
#define STATUS_12V_OK        0x0002U
#define STATUS_7V_VFD_OK     0x0004U
#define STATUS_5V_PULSE_OK   0x0008U
#define STATUS_5V_VFD_OK     0x0010U
#define STATUS_DATA_VALID    0x0020U   /* record buffer holds a valid record  */
#define STATUS_THERMAL_FAULT 0x0040U
#define STATUS_VOLTAGE_FAULT 0x0080U
#define STATUS_EEPROM_BUSY   0x0100U
#define STATUS_EEPROM_FAIL   0x0200U
#define STATUS_ACQ_DEGRADED  0x0400U   /* sample lost — time axis suspect     */
#define STATUS_WD_RESET      0x0800U   /* last boot was a watchdog reset      */
#define STATUS_SWEEP_ABORTED 0x1000U   /* sweep stopped before channel 7      */
#define STATUS_LOG_PENDING   0x2000U   /* log holds an unacknowledged entry   */
#define STATUS_CMD_IGNORED   0x4000U   /* a command was refused as busy       */
#define STATUS_THERMAL_ACTIVE 0x8000U  /* THP asserted RIGHT NOW              */

/* The word is now full: bits 0..15 are all assigned.
 *
 * Note the thermal pair, which exist because they answer different questions:
 *   STATUS_THERMAL_FAULT  (bit 6)  set on entry, never cleared — "an
 *                                  over-temperature has happened since boot"
 *   STATUS_THERMAL_ACTIVE (bit 15) tracks the pin — "it is happening now"
 * Bit 6 keeps its existing sticky behaviour precisely so no master that
 * already reads it changes meaning; bit 15 is what resolves the ambiguity.
 * Clearing bit 15 is only possible because the state machine now reports
 * leaving the fault through the on_event hook — see ndt_sm.h.
 *
 * STATUS_LOG_PENDING is about unread entries, NOT about the log being
 * healthy. A dead log is reported in the cmd 0x0E stream header instead:
 * folding it into STATUS_EEPROM_FAIL would collide with that bit's
 * per-sweep clear in hook_fire_begin() and make a dead log appear to
 * recover once every sweep.                                               */

#define STATUS_ALL_RAILS_OK  (STATUS_VPP_OK | STATUS_12V_OK | STATUS_7V_VFD_OK | \
                              STATUS_5V_PULSE_OK | STATUS_5V_VFD_OK)

/* ═══════════════════════════════════════════════════════════════════════════
 * Trigger policy — how a sweep gets started
 * ═══════════════════════════════════════════════════════════════════════════ */
#define NDT_TRIG_I2C             (0)
#define NDT_TRIG_PERIODIC        (1)
#define NDT_TRIG_BOTH            (2)

/* NDT_TRIG_I2C (production): a sweep starts only on the I2CB FIRE command,
 * which carries the 16-bit command ID that every record of that sweep is
 * stamped with. The periodic branch in step_idle() is compiled out entirely.
 *
 * Note the asymmetry: under NDT_TRIG_PERIODIC *only*, a commanded sweep is
 * ignored — periodic is exclusive, not additive. That drop happens in
 * ndt_trigger_command() (ndt_trigger.c), which is compiled out of the post
 * entirely, not in the state machine. NDT_TRIG_BOTH is the setting that
 * accepts both a timer tick and a master command. */
#define NDT_TRIGGER_SOURCE       NDT_TRIG_I2C

/* Period between sweep STARTS, not between sweeps: accept_trigger() stamps
 * s_lastTrigMs before the eight shots run, so a sweep eats into its own
 * period rather than delaying the next tick.
 *
 * DORMANT under NDT_TRIG_I2C — the periodic branch that reads it is compiled
 * out, so this value has no effect in the current build. It is kept at a
 * known-safe setting rather than left at a stale one, so that enabling
 * NDT_TRIG_PERIODIC or NDT_TRIG_BOTH stays a one-line change.
 *
 * A sweep on the real board is ~1.1 s — eight shots, each writing its own
 * 2 KB record to the EEPROM before the next element fires — so any periodic
 * period must stay comfortably above that or every tick is overrun. 5 s gives
 * a 4.5x margin. Do not shorten it below ~1.5 s. (On a bench board with no
 * EEPROM and taps off the sweep collapses to roughly 13 ms, so the margin
 * there is far larger and a much shorter period would also work.) */
#define NDT_TRIG_PERIOD_MS       (5000u)

/* Periodic source only: what to do when a sweep overruns the period, so one
 * or more ticks were missed.
 *   1 = skip them; the next sweep starts one full period from now
 *   0 = catch up; fire again immediately until the schedule is met         */
#define NDT_TRIG_SKIP_MISSED     (1)


/* ═══════════════════════════════════════════════════════════════════════════
 * Fault policy
 *
 * NDT_THERMAL_CHECK_ENABLED 1 (production): hook_thermal_fault() in main.c
 * reads PIN_THP, the MAX14808 open-drain active-low over-temperature flag,
 * pulled up on the aux board. A fault is caught in step_idle() before a sweep
 * and again between shots in NDT_ST_FIRE_CH, which aborts the sweep, drops HV
 * and puts the pulser in MAX14808_MODE_TX_DISABLE.
 *
 * Set to 0 ONLY when no pulser is fitted. ndt_board.syscfg configures GPIO13
 * as a plain input with GPIO_PIN_TYPE_STD — no internal pull-up, because the
 * external one is assumed — so with the MAX14808 absent the pin floats, and a
 * float settling low reads as a latched over-temperature fault: step_idle()
 * would park the board in NDT_ST_THERMAL_FAULT on its very first pass and
 * never fire a burst. At 0, hook_thermal_fault() returns false without
 * reading the pin; the state, its blink and the mid-sweep abort all stay
 * compiled in, so only the pin read is stubbed.
 *
 * A standing bench target is better served by adding GPIO_PIN_TYPE_PULLUP to
 * GPIO13 in SysConfig — harmless here (an internal pull-up in parallel with
 * the external one cannot mask an actively-driven low) and it leaves the
 * fault path live rather than stubbed.
 * ═══════════════════════════════════════════════════════════════════════════ */
#define NDT_THERMAL_CHECK_ENABLED (1)

/* 1 = thermal fault is latched until power cycle.
 * 0 = the machine returns to IDLE once THP releases.                       */
#define NDT_THERMAL_LATCHED      (0)

/* Blink period of the fault LED while in the thermal state, in ms.         */
#define NDT_THERMAL_BLINK_MS     (100u)

/* ═══════════════════════════════════════════════════════════════════════════
 * I2CB slave interface
 * ═══════════════════════════════════════════════════════════════════════════ */
#define NDT_I2CB_ADDRESS         (0x21u)

/* There is no event queue depth to set. The ISR -> main-loop handoff is one
 * flag plus one argument word per event, and a command the board cannot serve
 * is ignored rather than buffered: TRIGGER, STORE_SAVE and STORE_LOAD are
 * accepted only while the machine is IDLE, SET_BURST and SET_THRESHOLD are
 * accepted in every state. ndt_sm_ignored() counts the refusals. See the
 * header comment in ndt_sm.h before changing that policy.                  */

/* ═══════════════════════════════════════════════════════════════════════════
 * Diagnostic event log — the 2 KB tail of the EEPROM
 *
 * 128 entries of 16 bytes at 0x1F800 (pages 504..511), a ring like the record
 * store and recovered the same way: by scanning at boot, with no on-chip
 * superblock. The region is the slack left by 56 x 2304 = 129024 = 0x1F800;
 * no code touched it before this log existed.
 *
 * RATE LIMITING IS NOT OPTIONAL HERE. NDT_THERMAL_LATCHED is 0, so the
 * machine leaves NDT_ST_THERMAL_FAULT the moment THP releases and re-enters
 * when it asserts again. A chattering THP line would otherwise append two
 * entries per cycle, ~200/s, overwriting the whole ring in under a second —
 * losing the first and only useful entry. The limits below are what stop
 * that; interface/ndt_log.c is where they are enforced.
 *
 * Note same-id de-duplication does NOT solve it: THERMAL_ENTER and
 * THERMAL_LEAVE alternate, so neither ever matches its predecessor. The
 * coalescing is by event CLASS, not by id.
 * ═══════════════════════════════════════════════════════════════════════════ */
#define NDT_LOG_ENABLED              (1)

#define NDT_LOG_BASE_ADDR            (0x1F800UL)
#define NDT_LOG_ENTRY_BYTES          (16u)
#define NDT_LOG_ENTRIES              (128u)
#define NDT_LOG_STREAM_LEN           (20u)

/* No coalescing rewrite of a slot within this interval; repeats accumulate in
 * RAM instead. The FIRST occurrence of an event is never deferred, so a reset
 * inside the window loses a repeat COUNT, never the fact that it happened. */
#define NDT_LOG_MIN_WRITE_MS         (1000u)

/* A dirty pending entry is flushed after this long even with no new event, so
 * a burst that simply stops still reaches the EEPROM. */
#define NDT_LOG_COALESCE_MS          (10000u)

/* Hard ceiling on physical page programs since reset. The last permitted
 * write is spent on NDT_LOGEV_LOG_BUDGET, so the log says why it went quiet
 * rather than just stopping. */
#define NDT_LOG_MAX_WRITES_PER_BOOT  (64u)

/* `repeat` is one byte on the wire. */
#define NDT_LOG_REPEAT_MAX           (0xFFu)

/* 1 = every sweep offers a summary; identical results coalesce, so a run of
 * good sweeps costs one slot. Raise it if NDT_TRIGGER_SOURCE ever becomes
 * periodic and the coalescing is not enough. */
#define NDT_LOG_SWEEP_EVERY_N        (1u)

/* Event ids. 0x00 and 0xFF are reserved so that neither a blank page (0xFF)
 * nor a zeroed one can present a valid id. 0x0C..0x7F are free for new ids
 * WITHOUT a version bump: an unknown id with a good CRC is still a
 * well-formed entry that a master can display as "unknown".               */
#define NDT_LOGEV_BOOT           (0x01u)
#define NDT_LOGEV_THERMAL_ENTER  (0x02u)
#define NDT_LOGEV_THERMAL_LEAVE  (0x03u)
#define NDT_LOGEV_THERMAL_CYCLE  (0x04u)
#define NDT_LOGEV_VOLTAGE_FAULT  (0x05u)
/* 0x06 was SWEEP_ABORT. There is no such event: fire_end(true) is reached
 * only from the thermal and voltage paths, both of which already write a more
 * specific entry, and STATUS_SWEEP_ABORTED is set before that entry's status
 * snapshot is taken. A separate abort event would duplicate both. */
#define NDT_LOGEV_SWEEP_DONE     (0x07u)
#define NDT_LOGEV_EEPROM_FAIL    (0x08u)
#define NDT_LOGEV_CMD_IGNORED    (0x09u)
#define NDT_LOGEV_ACQ_DEGRADED   (0x0Au)
#define NDT_LOGEV_LOG_BUDGET     (0x0Bu)

/* Sentinel for THERMAL_ENTER's detail when the fault was not caught during a
 * sweep, so a real channel number 0..7 is never ambiguous. */
#define NDT_LOG_CH_NONE          (0xFFu)

#endif /* NDT_CONFIG_H */
