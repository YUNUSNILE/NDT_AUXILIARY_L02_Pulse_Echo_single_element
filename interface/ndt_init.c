/* Composition root — bring-up order and the shared buffers. No registers here. */

#include "ndt_init.h"
#include "ndt_acq.h"
#include "Hardware/Platform/ndt_i2cb.h"
#include "Hardware/Hal/ndt_mcu.h"
#include "Hardware/Hal/ndt_afe.h"
#include "Hardware/Hal/ndt_pulser.h"
#include "Hardware/Hal/ndt_nvm.h"

/* Shared state (declared extern in ndt_init.h) */
volatile uint16_t g_voltBuf[NUM_TAPS] = {0};
volatile uint16_t g_statusFlags       = 0U;
volatile uint16_t g_summaryStream[NDT_SUMMARY_STREAM_LEN] = {0};
volatile uint16_t g_infoStream[NDT_INFO_STREAM_LEN]       = {0};

/* Binds only the fixed buffers; the record streams are retargeted per selection. */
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
    ndt_mcu_init();
    ndt_afe_init();

    /* Fatal: a pulser that would not take its mode must not get high voltage. */
    if (!ndt_pulser_init()) { ndt_mcu_fatal(); }

    NDT_acqInit();

    /* Non-fatal: a missing EEPROM costs persistence, not the scanner. */
    if (!ndt_nvm_init()) { g_statusFlags |= STATUS_EEPROM_FAIL; }

    ndt_initSlave();

    /* Last — every step above out-blocks the ~209.7 ms watchdog timeout. */
    ndt_mcu_wd_init();

    if (ndt_mcu_was_watchdog_reset()) { g_statusFlags |= STATUS_WD_RESET; }
}
