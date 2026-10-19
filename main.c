/**
 * @file main.c
 * @brief F280025 NDT Auxiliary Board — composition root.
 *        L(0,2) pulse-echo, single element.
 *
 * This file is deliberately thin: it holds the state-machine hooks and main().
 * Everything else lives next door.
 *
 *   ndt_config.h  every policy knob, pin number, tick count and channel map.
 *   ndt_init.c    peripheral bring-up, shared state, per-channel tone burst.
 *   ndt_acq.c     CPU-polled acquisition, ring-buffered pre/post-trigger
 *                 recording gated by the PPB threshold.
 *   ndt_sm.c      when things happen (states, events, triggers). No driverlib.
 *   ndt_i2cb.c    the I2CB slave protocol and its ISR.
 *   ndt_store.c   one-record-per-nine-pages format on top of the EEPROM.
 *
 * ── Sweep flow ────────────────────────────────────────────────────────────
 *   A FIRE command carries a 16-bit command ID. Supply rails are checked
 *   once (ADCA SOC4-8); the sweep is blocked if any is out of tolerance.
 *   HV on. Then eight STRICTLY SERIAL pulse-echo shots, each of which
 *   produces EXACTLY ONE record and stores it before the next element fires:
 *
 *     for ch = 0 .. 7:
 *         settle 500 us, 5-cycle 100 kHz burst on ch alone  (50 us)
 *         5 us dead time — T/R stays open through the ringdown
 *         T/R switch to receive
 *         listen on ch alone until the threshold is crossed, or until the
 *           40 ms time-of-flight deadline expires  (106 m round trip)
 *         save that channel's 2 KB record to the EEPROM      (~97 ms)
 *
 *   One element is the transmitter and, after the T/R switch flips, the only
 *   receiver for its own window. Only when that window closes — and its
 *   record is in the EEPROM — does the next element pulse. No two are ever
 *   active at once. ~1.1 s per sweep, most of it EEPROM write cycles.
 *
 *   Within a shot the CPU polls every conversion into a 1024-sample ring,
 *   discarding nothing and examining nothing. When the PPB says a sample
 *   crossed the threshold, the loop keeps going for 512 more samples and
 *   stops; the ring is then unwrapped into ONE contiguous 1024-sample record
 *   with the crossing at index 512, so the echo's rise out of the noise —
 *   which precedes the crossing — is in the record too. That record is
 *   stamped with the command ID, the channel and the arrival time, and
 *   written to the EEPROM immediately.
 *
 *   Saving per channel is what keeps RAM to one record: 2 KB of ring plus
 *   2 KB of record, rather than a pool holding the whole sweep. The next
 *   shot overwrites both.
 *
 * ── Receive map (channel -> ADC input) ────────────────────────────────────
 *   In pulse-echo the transmitter IS the receiver, so this mapping is load-
 *   bearing. It lives in NDT_RX_MAP_INIT in ndt_config.h; see the warning
 *   there before trusting any range figure.
 *
 *     ch0 tlv1_out1  ADCA IN6     ch4 tlv2_out1  ADCA IN9
 *     ch1 tlv1_out2  ADCC IN6     ch5 tlv2_out2  ADCC IN14
 *     ch2 tlv1_out3  ADCA IN3     ch6 tlv2_out3  ADCC IN11
 *     ch3 tlv1_out4  ADCA IN2     ch7 tlv2_out4  ADCC IN10
 *
 * ── Voltage-tap map (g_voltBuf index, ADCA SOC4-8) ────────────────────────
 *   [0] vpp_tap      ADCIN12  2.912 V   [3] 5v_pulse_tap ADCIN11  1.250 V
 *   [1] 12V_tap      ADCIN5   1.714 V   [4] 5v_vfd_tap   ADCIN0   1.250 V
 *   [2] 7v_vfd_tap   ADCIN1   1.750 V
 */

#include "driverlib.h"
#include "device.h"
#include "ndt_config.h"
#include "ndt_init.h"
#include "ndt_acq.h"
#include "ndt_store.h"
#include "ndt_sm.h"
#include "ndt_i2cb.h"

/* ═══════════════════════════════════════════════════════════════════════════
 * Sweep-local state
 * ═══════════════════════════════════════════════════════════════════════════ */

/* Configurable excitation burst length (I2CB cmd 0x02). */
static uint16_t g_burstCycles = NDT_BURST_CYCLES_DEFAULT;

/* Where this sweep's records landed, published in the summary stream so the
 * master can load them back without rescanning the store. Filled in as the
 * sweep saves channel by channel: g_saveFirstSlot is latched from the store
 * cursor when the first record of the sweep is written, and g_saveCount
 * counts the writes that succeeded. Both zero until then. */
static uint16_t g_saveFirstSlot = 0U;
static uint16_t g_saveCount     = 0U;

/* ═══════════════════════════════════════════════════════════════════════════
 * State-machine hooks — the only surface ndt_sm.c sees of this board
 * ═══════════════════════════════════════════════════════════════════════════ */

static bool hook_thermal_fault(void)
{
    /* MAX14808 THP: open-drain, active-low over-temp flag. */
    return (GPIO_readPin(PIN_THP) == 0U);
}

static bool hook_supplies_ok(void)
{
    uint16_t rails;

    g_statusFlags &= ~(STATUS_DATA_VALID | STATUS_VOLTAGE_FAULT |
                       STATUS_ALL_RAILS_OK);

    rails = NDT_checkSupplies();
    g_statusFlags |= rails;

    return (rails & STATUS_ALL_RAILS_OK) == STATUS_ALL_RAILS_OK;
}

/* Open a sweep: HV up, record metadata cleared, read side frozen.
 *
 * The freeze lasts the whole ~1.1 s sweep, so the record streams cannot be
 * read half-written — and under per-channel saving the buffer really is
 * rewritten eight times during that window. STATUS and TAPS stay readable
 * throughout — see ndt_i2cb.c — because a master blind to STATUS for a second
 * cannot tell a running sweep from a hung board. */
static void hook_fire_begin(uint16_t cmd_id)
{
    ndt_i2cb_lock_tx(true);

    g_statusFlags &= ~(STATUS_ACQ_DEGRADED | STATUS_SWEEP_ABORTED |
                       STATUS_EEPROM_FAIL);

    g_saveFirstSlot = 0U;
    g_saveCount     = 0U;

    NDT_acqBeginSweep(cmd_id);

    GPIO_writePin(PIN_PULSER_EN, 1U);

    /* Watchdog serviced at FIRE start, before anything long-running. */
    NDT_wdService();
}

/* Save the record this shot just produced. Called from inside the sweep, so
 * the next element cannot pulse — and overwrite the record buffer — until the
 * EEPROM has it. ~97 ms of page writes, watchdog serviced per page.
 *
 * A failure is recorded and the sweep carries on: losing one channel's record
 * to a bus fault is better than abandoning the remaining elements. */
static void hook_save_channel(void)
{
    ndt_store_status_t rc;
    uint16_t slot = 0U;

    g_statusFlags |= STATUS_EEPROM_BUSY;

    rc = ndt_store_save_record(&g_store, NDT_acqRecordInfo(), NDT_acqRecord(),
                               g_statusFlags, &slot);

    g_statusFlags &= ~STATUS_EEPROM_BUSY;

    if (rc == NDT_STORE_OK)
    {
        /* First record of this sweep fixes where the master should start
         * reading; the rest follow it consecutively (modulo the ring). */
        if (g_saveCount == 0U) { g_saveFirstSlot = slot; }
        g_saveCount++;
    }
    else
    {
        g_statusFlags |= STATUS_EEPROM_FAIL;
    }
}

/* One pulse-echo shot, start to stored. Blocking for the whole listen window
 * AND the EEPROM write: that is what guarantees element ch+1 cannot pulse
 * until ch has finished listening and its record is safely off the board. */
static void hook_fire_channel(uint16_t ch)
{
    DEVICE_DELAY_US(HV_SETTLE_US);

    /* NDT_acqRunChannel() points the receive SOC at this element itself, so
     * the ADC input it converts and the result register its capture loop reads
     * can never disagree about which channel is being listened to. */

    /* t = 0 for this shot's arrival time, and the moment the 40 ms
     * time-of-flight deadline on CPU Timer 1 starts running. */
    NDT_acqMarkFire();
    NDT_burst(ch, g_burstCycles);

    /* Transmit-to-receive dead time. The T/R switch stays OPEN through the
     * pulse's ringdown, so the element does not listen to itself and the
     * first "echo" is not the burst. NDT_burst() has already driven every
     * drive pin low, so the outputs are clamped for the whole wait. */
    DEVICE_DELAY_US(NDT_TR_DEADTIME_US);

    max14808_enter_receive_mode(&g_pulser, true);

    if (NDT_acqRunChannel(ch))
    {
        /* A record exists. Mark it readable and get it into the EEPROM before
         * the next shot overwrites the buffer. */
        g_statusFlags |= STATUS_DATA_VALID;

        /* Back to the octal-3L ready state BEFORE the ~97 ms save, so the
         * pulser is not left holding the T/R switch through it. */
        max14808_set_mode(&g_pulser, MAX14808_MODE_OCTAL_3LEVEL);

        hook_save_channel();
    }
    else
    {
        /* ToF expired with no crossing — nothing captured, nothing to save.
         * Counted in the sweep result as `timedout`.
         *
         * Clear DATA_VALID: the capture destroyed whatever record the buffer
         * held (NDT_acqRunChannel invalidates it on entry), so leaving the
         * flag set from the previous channel would have STATUS claim a valid
         * record while command 0x0A reports valid = 0. */
        g_statusFlags &= ~STATUS_DATA_VALID;

        max14808_set_mode(&g_pulser, MAX14808_MODE_OCTAL_3LEVEL);
    }

    NDT_wdService();
}

static void hook_fire_end(bool aborted)
{
    NDT_acqEndSweep();

    max14808_set_mode(&g_pulser, MAX14808_MODE_OCTAL_3LEVEL);
    GPIO_writePin(PIN_PULSER_EN, 0U);   /* HV off until the next sweep */

    if (aborted) { g_statusFlags |= STATUS_SWEEP_ABORTED; }

    ndt_i2cb_lock_tx(false);
}

static void hook_after_capture(void)
{
    const ndt_sweep_result_t *res = NDT_acqResult();

    /* A lost sample — the CPU was inside an interrupt when a conversion
     * completed — shifts every sample after it in that shot, so the sweep is
     * reported as degraded rather than silently trusted. */
    if (res->missed != 0U)
    {
        g_statusFlags |= STATUS_ACQ_DEGRADED;
    }

    /* STATUS_DATA_VALID is about the record in RAM, not about the sweep: each
     * channel set it as it captured, and the buffer still holds the LAST
     * channel's record. Earlier channels are in the EEPROM — the master walks
     * them with 0x07 from g_saveFirstSlot. */

    ndt_store_summary_to_stream(res, g_statusFlags,
                                g_saveFirstSlot, g_saveCount, g_summaryStream);
}

static void hook_on_voltage_fault(void)
{
    g_statusFlags |= STATUS_VOLTAGE_FAULT;
    GPIO_writePin(PIN_PULSER_EN, 0U);
}

static void hook_on_thermal_enter(void)
{
    g_statusFlags |= STATUS_THERMAL_FAULT;
    GPIO_writePin(PIN_PULSER_EN, 0U);
    max14808_set_mode(&g_pulser, MAX14808_MODE_TX_DISABLE);
}

static void hook_thermal_blink(void)
{
    GPIO_togglePin(PIN_MCU_LED);
}

static void hook_set_burst_cycles(uint16_t cycles)
{
    if (cycles < NDT_BURST_CYCLES_MIN) { cycles = NDT_BURST_CYCLES_MIN; }
    if (cycles > NDT_BURST_CYCLES_MAX) { cycles = NDT_BURST_CYCLES_MAX; }
    g_burstCycles = cycles;
}

static void hook_set_threshold(uint16_t counts)
{
    NDT_acqSetThreshold(counts);        /* clamps internally */
}

/* I2CB 0x06 — DEPRECATED, retained as a no-op that republishes the summary.
 *
 * Under per-channel saving the sweep stores itself: by the time FIRE returns,
 * all eight records are already in the EEPROM and g_saveFirstSlot /
 * g_saveCount say where. There is nothing left for an explicit save to do —
 * and nothing it COULD do, since RAM holds only the last channel's record, so
 * re-saving would append a duplicate of that one record rather than a sweep.
 *
 * The command is still accepted rather than dropped so an existing master
 * that issues it is not left waiting on a stream that never updates. */
static void hook_store_save(uint16_t cmd_id)
{
    (void)cmd_id;

    ndt_store_summary_to_stream(NDT_acqResult(), g_statusFlags,
                                g_saveFirstSlot, g_saveCount, g_summaryStream);
}

/* I2CB 0x07 — pull one stored record back into the single RAM record buffer.
 *
 * This is how the master reads any channel but the last: the sweep left each
 * record in the EEPROM, and this is the only way back. It overwrites whatever
 * the buffer held, including a record a sweep just captured. */
static void hook_store_load(uint16_t slot)
{
    ndt_store_status_t rc;
    ndt_env_info_t    *info = NDT_acqRecordInfoMut();

    g_statusFlags |=  STATUS_EEPROM_BUSY;
    g_statusFlags &= ~(STATUS_EEPROM_FAIL | STATUS_DATA_VALID);

    /* The load rewrites the record in place — freeze the read side. */
    ndt_i2cb_lock_tx(true);
    rc = ndt_store_load_slot(&g_store, slot, info, NDT_acqRecord());
    ndt_i2cb_lock_tx(false);

    if (rc == NDT_STORE_OK)
    {
        g_statusFlags |= STATUS_DATA_VALID;
        ndt_store_info_to_stream(info, g_infoStream);
    }
    else
    {
        info->valid = 0U;
        g_statusFlags |= STATUS_EEPROM_FAIL;
    }

    g_statusFlags &= ~STATUS_EEPROM_BUSY;
}

static const ndt_sm_hooks_t g_hooks = {
    .millis           = NDT_millis,
    .service_watchdog = NDT_wdService,
    .thermal_fault    = hook_thermal_fault,
    .supplies_ok      = hook_supplies_ok,
    .fire_begin       = hook_fire_begin,
    .fire_channel     = hook_fire_channel,
    .fire_end         = hook_fire_end,
    .after_capture    = hook_after_capture,
    .on_voltage_fault = hook_on_voltage_fault,
    .on_thermal_enter = hook_on_thermal_enter,
    .thermal_blink    = hook_thermal_blink,
    .store_save       = hook_store_save,
    .store_load       = hook_store_load,
    .set_burst_cycles = hook_set_burst_cycles,
    .set_threshold    = hook_set_threshold
};

/* ═══════════════════════════════════════════════════════════════════════════
 * main — bring the hardware up, wire the modules, run.
 * ═══════════════════════════════════════════════════════════════════════════ */
void main(void)
{
    NDT_initAll();

    /* The state machine must be wired before the first interrupt: the I2CB
     * ISR posts into its event queue. */
    ndt_sm_init(&g_hooks);

    Interrupt_enableGlobal();

    GPIO_writePin(PIN_MCU_LED, 1U);   /* initialisation complete */

    for (;;)
    {
        ndt_sm_step();
    }
}
