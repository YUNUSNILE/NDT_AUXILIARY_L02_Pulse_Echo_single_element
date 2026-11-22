/* Sweep orchestration — this board's ndt_sm_hooks_t. Above the Hal ports and
 * the acq/store services, below the state machine, which reaches it only
 * through the hook table. Every function runs in main-loop context, so
 * g_statusFlags keeps its single-writer property. */

#include "ndt_sweep.h"
#include "ndt_init.h"
#include "ndt_acq.h"
#include "ndt_store.h"
#include "Policy/ndt_config.h"
#include "Policy/ndt_trigger.h"
#include "Hardware/Platform/ndt_i2cb.h"
#include "Hardware/Hal/ndt_mcu.h"
#include "Hardware/Hal/ndt_afe.h"
#include "Hardware/Hal/ndt_pulser.h"
#include "Hardware/Hal/ndt_nvm.h"

/* Excitation burst length (I2CB cmd 0x02). */
static uint16_t g_burstCycles = NDT_BURST_CYCLES_DEFAULT;

/* Where this sweep's records landed, published in the summary stream. Latched
 * from the store cursor on the first successful write; both zero until then. */
static uint16_t g_saveFirstSlot = 0U;
static uint16_t g_saveCount     = 0U;

static bool hook_thermal_fault(void)
{
    return ndt_pulser_overtemp();
}

static bool hook_supplies_ok(void)
{
    uint16_t rails;

    g_statusFlags &= ~(STATUS_DATA_VALID | STATUS_VOLTAGE_FAULT |
                       STATUS_ALL_RAILS_OK);

    rails = ndt_afe_check_supplies(g_voltBuf, NUM_TAPS);
    g_statusFlags |= rails;

    return (rails & STATUS_ALL_RAILS_OK) == STATUS_ALL_RAILS_OK;
}

/* The read-side freeze lasts the whole ~1.1 s sweep, which rewrites the record
 * buffer eight times. STATUS and TAPS stay readable throughout, so a master
 * can still tell a running sweep from a hung board. */
static void hook_fire_begin(uint16_t cmd_id)
{
    ndt_i2cb_lock_tx(true);

    g_statusFlags &= ~(STATUS_ACQ_DEGRADED | STATUS_SWEEP_ABORTED |
                       STATUS_EEPROM_FAIL);

    g_saveFirstSlot = 0U;
    g_saveCount     = 0U;

    NDT_acqBeginSweep(cmd_id);

    ndt_pulser_hv(true);

    ndt_mcu_wd_service();
}

/* ~97 ms of page writes, watchdog serviced per page. A failure is recorded and
 * the sweep carries on — losing one record beats abandoning the rest. */
static void hook_save_channel(void)
{
    ndt_store_status_t rc;
    uint16_t slot = 0U;

    g_statusFlags |= STATUS_EEPROM_BUSY;

    rc = ndt_store_save_record(ndt_nvm_store(), NDT_acqRecordInfo(),
                               NDT_acqRecord(), g_statusFlags, &slot);

    g_statusFlags &= ~STATUS_EEPROM_BUSY;

    if (rc == NDT_STORE_OK)
    {
        /* The first record fixes where the master starts reading; the rest
         * follow consecutively, modulo the ring. */
        if (g_saveCount == 0U) { g_saveFirstSlot = slot; }
        g_saveCount++;
    }
    else
    {
        g_statusFlags |= STATUS_EEPROM_FAIL;
    }
}

/* One shot, start to stored. Blocking for the listen window AND the EEPROM
 * write: that is what keeps element ch+1 from pulsing until ch is saved. */
static void hook_fire_channel(uint16_t ch)
{
    ndt_mcu_delay_us(HV_SETTLE_US);

    /* t = 0 for this shot, and the start of the 40 ms ToF deadline. */
    NDT_acqMarkFire();
    ndt_pulser_burst(ch, g_burstCycles);

    /* Dead time: the T/R switch stays OPEN through the ringdown so the element
     * does not record its own burst. Drive pins are already clamped low. */
    ndt_mcu_delay_us(NDT_TR_DEADTIME_US);

    ndt_pulser_receive();

    if (NDT_acqRunChannel(ch))
    {
        g_statusFlags |= STATUS_DATA_VALID;

        /* TX-ready before the ~97 ms save, so the T/R switch is not held. */
        ndt_pulser_ready();

        hook_save_channel();
    }
    else
    {
        /* ToF expired with no crossing; counted as `timedout`. The capture
         * invalidated the buffer on entry, so DATA_VALID must not stay set
         * from the previous channel. */
        g_statusFlags &= ~STATUS_DATA_VALID;

        ndt_pulser_ready();
    }

    ndt_mcu_wd_service();
}

static void hook_fire_end(bool aborted)
{
    NDT_acqEndSweep();

    ndt_pulser_ready();
    ndt_pulser_hv(false);               /* HV off until the next sweep */

    if (aborted) { g_statusFlags |= STATUS_SWEEP_ABORTED; }

    ndt_i2cb_lock_tx(false);
}

static void hook_after_capture(void)
{
    const ndt_sweep_result_t *res = NDT_acqResult();

    /* A lost sample shifts everything after it, so report degraded. */
    if (res->missed != 0U)
    {
        g_statusFlags |= STATUS_ACQ_DEGRADED;
    }

    /* DATA_VALID describes the record in RAM — the LAST channel's. Earlier
     * channels are in the EEPROM, walked with 0x07 from g_saveFirstSlot. */

    ndt_store_summary_to_stream(res, g_statusFlags,
                                g_saveFirstSlot, g_saveCount, g_summaryStream);
}

static void hook_on_voltage_fault(void)
{
    g_statusFlags |= STATUS_VOLTAGE_FAULT;
    ndt_pulser_hv(false);
}

static void hook_on_thermal_enter(void)
{
    g_statusFlags |= STATUS_THERMAL_FAULT;
    ndt_pulser_hv(false);
    ndt_pulser_tx_disable();
}

static void hook_thermal_blink(void)
{
    ndt_mcu_gpio_toggle(PIN_MCU_LED);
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

/* I2CB 0x06 — DEPRECATED. The sweep stores itself per channel, and RAM holds
 * only the last record, so an explicit save has nothing to do. Still accepted
 * rather than dropped, so an older master is not left waiting. */
static void hook_store_save(uint16_t cmd_id)
{
    (void)cmd_id;

    ndt_store_summary_to_stream(NDT_acqResult(), g_statusFlags,
                                g_saveFirstSlot, g_saveCount, g_summaryStream);
}

/* I2CB 0x07 — the only way back to any channel but the last. Overwrites the
 * record buffer, including one a sweep just captured. */
static void hook_store_load(uint16_t slot)
{
    ndt_store_status_t rc;
    ndt_env_info_t    *info = NDT_acqRecordInfoMut();

    g_statusFlags |=  STATUS_EEPROM_BUSY;
    g_statusFlags &= ~(STATUS_EEPROM_FAIL | STATUS_DATA_VALID);

    /* Rewrites the record in place — freeze the read side. */
    ndt_i2cb_lock_tx(true);
    rc = ndt_store_load_slot(ndt_nvm_store(), slot, info, NDT_acqRecord());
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
    .millis           = ndt_mcu_millis,
    .service_watchdog = ndt_mcu_wd_service,
    .trigger_due      = ndt_trigger_due,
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

const ndt_sm_hooks_t *ndt_sweep_hooks(void)
{
    return &g_hooks;
}
