#include "ndt_sweep.h"
#include "ndt_init.h"
#include "ndt_acq.h"
#include "ndt_store.h"
#include "ndt_log.h"
#include "Policy/ndt_config.h"
#include "Policy/ndt_trigger.h"
#include "Hardware/Platform/ndt_i2cb.h"
#include "Hardware/Hal/ndt_mcu.h"
#include "Hardware/Hal/ndt_afe.h"
#include "Hardware/Hal/ndt_pulser.h"
#include "Hardware/Hal/ndt_nvm.h"

static uint16_t g_burstCycles = NDT_BURST_CYCLES_DEFAULT;

static uint16_t g_saveFirstSlot = 0U;
static uint16_t g_saveCount     = 0U;

static uint16_t g_lastIgnored   = 0U;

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

static void hook_fire_begin(uint16_t cmd_id)
{
    (void)ndt_log_flush(ndt_nvm_log());

    ndt_i2cb_lock_tx(true);

    g_statusFlags &= ~(STATUS_ACQ_DEGRADED | STATUS_SWEEP_ABORTED |
                       STATUS_EEPROM_FAIL  | STATUS_CMD_IGNORED);

    g_saveFirstSlot = 0U;
    g_saveCount     = 0U;

    NDT_acqBeginSweep(cmd_id);

    ndt_pulser_hv(true);

    ndt_mcu_wd_service();
}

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
        if (g_saveCount == 0U) { g_saveFirstSlot = slot; }
        g_saveCount++;
    }
    else
    {
        g_statusFlags |= STATUS_EEPROM_FAIL;

        (void)ndt_log_append(ndt_nvm_log(), NDT_LOGEV_EEPROM_FAIL,
                             (uint16_t)rc, g_statusFlags);
    }
}

static void hook_fire_channel(uint16_t ch)
{
    ndt_mcu_delay_us(HV_SETTLE_US);

    NDT_acqMarkFire();
    ndt_pulser_burst(ch, g_burstCycles);

    ndt_mcu_delay_us(NDT_TR_DEADTIME_US);

    ndt_pulser_receive();

    if (NDT_acqRunChannel(ch))
    {
        g_statusFlags |= STATUS_DATA_VALID;

        ndt_pulser_ready();

        hook_save_channel();
    }
    else
    {
        g_statusFlags &= ~STATUS_DATA_VALID;

        ndt_pulser_ready();
    }

    ndt_mcu_wd_service();
}

static void hook_fire_end(bool aborted)
{
    NDT_acqEndSweep();

    ndt_pulser_ready();
    ndt_pulser_hv(false);

    if (aborted) { g_statusFlags |= STATUS_SWEEP_ABORTED; }

    ndt_i2cb_lock_tx(false);
}

static void hook_after_capture(void)
{
    const ndt_sweep_result_t *res = NDT_acqResult();
    uint16_t                  ignored = ndt_sm_ignored();

    if (res->missed != 0U)
    {
        g_statusFlags |= STATUS_ACQ_DEGRADED;

        if (ndt_log_append(ndt_nvm_log(), NDT_LOGEV_ACQ_DEGRADED,
                           (res->missed > 0xFFU) ? 0xFFU : res->missed,
                           g_statusFlags) == NDT_LOG_OK)
        {
            g_statusFlags |= STATUS_LOG_PENDING;
        }
    }

    if (ignored != g_lastIgnored)
    {
        uint16_t delta = (uint16_t)(ignored - g_lastIgnored);

        g_lastIgnored  = ignored;
        g_statusFlags |= STATUS_CMD_IGNORED;

        if (ndt_log_append(ndt_nvm_log(), NDT_LOGEV_CMD_IGNORED,
                           (delta > 0xFFU) ? 0xFFU : delta,
                           g_statusFlags) == NDT_LOG_OK)
        {
            g_statusFlags |= STATUS_LOG_PENDING;
        }
    }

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
    g_statusFlags |= (STATUS_THERMAL_FAULT | STATUS_THERMAL_ACTIVE);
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
    NDT_acqSetThreshold(counts);
}

static void hook_store_save(uint16_t cmd_id)
{
    (void)cmd_id;

    ndt_store_summary_to_stream(NDT_acqResult(), g_statusFlags,
                                g_saveFirstSlot, g_saveCount, g_summaryStream);
}

static void hook_store_load(uint16_t slot)
{
    ndt_store_status_t rc;
    ndt_env_info_t    *info = NDT_acqRecordInfoMut();

    g_statusFlags |=  STATUS_EEPROM_BUSY;
    g_statusFlags &= ~(STATUS_EEPROM_FAIL | STATUS_DATA_VALID);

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

static void hook_on_event(uint16_t event, uint16_t detail)
{
    ndt_log_status_t rc;

    switch (event)
    {
        case NDT_LOGEV_VOLTAGE_FAULT:
            detail = (uint16_t)(g_statusFlags & STATUS_ALL_RAILS_OK);
            break;

        case NDT_LOGEV_SWEEP_DONE:
        {
            const ndt_sweep_result_t *res = NDT_acqResult();
            uint16_t done = res->channels_done;
            uint16_t to   = res->timedout;

            if (done > 0x0FU) { done = 0x0FU; }
            if (to   > 0x0FU) { to   = 0x0FU; }

            detail = (uint16_t)((done << 4) | to);
            break;
        }

        case NDT_LOGEV_THERMAL_LEAVE:
            g_statusFlags &= ~STATUS_THERMAL_ACTIVE;
            break;

        default:
            break;
    }

    rc = ndt_log_append(ndt_nvm_log(), event, detail, g_statusFlags);

    if (rc == NDT_LOG_OK)
    {
        g_statusFlags |= STATUS_LOG_PENDING;
    }
}

static void hook_log_read(uint16_t index)
{
    ndt_log_status_t rc;

    g_statusFlags |= STATUS_EEPROM_BUSY;

    ndt_i2cb_lock_tx(true);
    rc = ndt_log_to_stream(ndt_nvm_log(), index, g_logStream);
    ndt_i2cb_lock_tx(false);

    g_statusFlags &= ~STATUS_EEPROM_BUSY;

    if ((index == 0U) && (rc == NDT_LOG_OK))
    {
        g_statusFlags &= ~STATUS_LOG_PENDING;
    }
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
    .on_event         = hook_on_event,
    .log_read         = hook_log_read,
    .store_save       = hook_store_save,
    .store_load       = hook_store_load,
    .set_burst_cycles = hook_set_burst_cycles,
    .set_threshold    = hook_set_threshold
};

const ndt_sm_hooks_t *ndt_sweep_hooks(void)
{
    return &g_hooks;
}
