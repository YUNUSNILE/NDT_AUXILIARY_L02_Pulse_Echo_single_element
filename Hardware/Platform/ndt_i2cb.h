/**
 * @file  ndt_i2cb.h
 * @brief I2CB slave command/stream interface to the master MCU.
 *        SDA = GPIO2 (chip pin 61), SCL = GPIO3 (chip pin 60), address 0x21.
 *
 * The peripheral itself is configured by SysConfig (Board_init); this module
 * owns only the protocol.
 *
 * ── Protocol ──────────────────────────────────────────────────────────────
 *   WRITE [0x01][idL][idH]  FIRE: eight serial pulse-echo shots, each
 *                           producing ONE record, every record stamped with
 *                           this 16-bit command ID and saved to the EEPROM
 *                           as the sweep goes. Takes ~1.1 s.
 *   WRITE [0x02][n]         set burst cycles (clamped by the state machine)
 *   WRITE [0x03]            select STATUS stream    -> READ 2 bytes
 *   WRITE [0x05]            select TAPS stream      -> READ taps*2 bytes
 *   WRITE [0x06][idL][idH]  DEPRECATED no-op, republishes SUMMARY. The sweep
 *                           saves itself; see below.
 *   WRITE [0x07][sL][sH]    load EEPROM slot s into the record buffer
 *   WRITE [0x09]            select SUMMARY stream   -> READ 28 bytes
 *   WRITE [0x0A][k]         select RECORD INFO      -> READ 18 bytes
 *   WRITE [0x0B][k]         select RECORD SAMPLES   -> READ 2048 bytes
 *   WRITE [0x0C][tL][tH]    set PPB trip threshold, in ADC counts
 *   WRITE [0x0D][iL][iH]    fetch log entry i into the log stream, i = 0 is
 *                           the NEWEST. Asynchronous: the main loop does the
 *                           EEPROM read, so poll 0x03 until
 *                           STATUS_EEPROM_BUSY clears (~2 ms) before 0x0E.
 *                           Refused unless the machine is IDLE.
 *   WRITE [0x0E]            select LOG stream       -> READ 20 bytes
 *   READ                    bytes of the selected stream, wrapping at length
 *
 * Commands 0x04 (8-channel waveform) and 0x08 (A-scan header) are retired:
 * neither data shape exists in a single-element pulse-echo build.
 *
 * ── Reading the event log ─────────────────────────────────────────────────
 * 0x0D then 0x0E, in that order, with a poll between them — the split exists
 * because an EEPROM read cannot happen in this ISR (it shares the unlocked
 * I2CA transport with the record store). The 20 bytes are:
 *   [0..1] index served   [2] absolute ring slot
 *   [3]    fetch status: 0 ok, 1 blank, 2 corrupt (bad CRC), 3 log down
 *   [4..19] the raw 16-byte entry, verbatim even when rejected
 * Byte 3 matters: a torn entry is reported rather than left to be inferred
 * from garbage. Entry layout and the event ids are in interface/ndt_log.h and
 * Policy/ndt_config.h. STATUS_LOG_PENDING (bit 13) says there is something
 * unread; fetching index 0 is what acknowledges it.
 *
 * ── Reading a sweep ───────────────────────────────────────────────────────
 * There is ONE record in RAM, not a table, so the `k` parameter of 0x0A and
 * 0x0B is vestigial (any value selects the one buffer). A FIRE leaves the
 * LAST channel's record there; every channel's record is in the EEPROM.
 *
 * The sequence is therefore:
 *
 *   0x01 FIRE  ->  wait for the sweep (poll STATUS; allow > 1.5 s)
 *   0x09 SUMMARY -> read save_first_slot and save_count
 *   for i in 0 .. save_count-1:
 *       0x07 load slot (save_first_slot + i) mod NDT_STORE_SLOT_COUNT
 *       0x0A read the record's metadata   (which channel, t_ns, trig_index)
 *       0x0B read its 2048 bytes of samples
 *
 * per_ch[] in the SUMMARY is 0 or 1 per channel — one record each, and 0
 * where that element never crossed the threshold inside its ToF deadline.
 * This replaces the old k = channel * NDT_ENV_PER_CH + echo addressing,
 * which indexed up to eight short envelopes per channel held in RAM at once.
 *
 * Note that 0x0B is now 2048 bytes rather than 200. At 400 kHz that is about
 * 46 ms per record on the wire.
 *
 * ── ISR discipline ────────────────────────────────────────────────────────
 * The ISR does three things and nothing else:
 *   1. RX  : accumulate at most two parameter bytes, then either retarget the
 *            TX descriptor (a few stores) or latch one event for the state
 *            machine. No clamping, no EEPROM work, no state changes.
 *   2. TX  : one indexed fetch through a descriptor prepared when the stream
 *            was selected — constant time per byte, instead of a per-byte
 *            switch that re-derives source and length 200 times per envelope.
 *   3. STOP: reset the byte pointers.
 * Interpretation of the commands happens in main-loop context.
 */

#ifndef NDT_I2CB_H
#define NDT_I2CB_H

#include <stdint.h>
#include <stdbool.h>
#include "interface/ndt_acq.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Views the slave may serve. All buffers are owned by the caller and must
 * outlive the interface (globals in ndt_init.c, statics in ndt_acq.c).
 *
 * `info_stream` is writable because selecting an envelope serialises its
 * metadata into it, and that has to happen in the ISR: a master may issue the
 * read immediately after the selecting write, with no main-loop turn in
 * between. `env_info` is the table that serialisation reads from.
 */
typedef struct {
    const volatile uint16_t *status;          /**< 1 word, served LE         */
    const volatile uint16_t *taps;            /**< tap_count words, LE       */
    uint16_t                 tap_count;
    const volatile uint16_t *summary_stream;  /**< summary_len byte values   */
    uint16_t                 summary_len;
    volatile uint16_t       *info_stream;     /**< info_len byte values      */
    uint16_t                 info_len;
    /* const, unlike info_stream: the main loop fills this one on a 0x0D
     * fetch (the fill reads the EEPROM, which the ISR must not do), so the
     * ISR is a pure reader here. */
    const volatile uint16_t *log_stream;      /**< log_len byte values       */
    uint16_t                 log_len;
    const ndt_env_info_t    *env_info;        /**< env_count entries, i.e. 1 */
    const volatile uint16_t *env_pool;        /**< env_count x env_samples   */
    uint16_t                 env_samples;
    uint16_t                 env_count;
} ndt_i2cb_streams_t;

/**
 * @brief Bind the served buffers and reset the protocol state.
 * @note  Call before Interrupt_enableGlobal().
 */
void ndt_i2cb_init(const ndt_i2cb_streams_t *streams);

/**
 * @brief Freeze the record read side while the buffer is being rewritten.
 *
 * While locked the slave answers 0xFF for the record info and sample
 * streams, so a master read that overlaps a sweep or an EEPROM load cannot
 * return a torn record. Cheaper than double-buffering, which would cost
 * another 2 KB of the 24 KB SRAM — and during a sweep the buffer is genuinely
 * rewritten eight times, once per channel.
 *
 * STATUS and TAPS are deliberately NOT frozen: a sweep takes ~1.1 s, and a
 * master that cannot read STATUS for that long cannot distinguish a running
 * sweep from a hung board.
 *
 * Safe to call from the main loop; the ISR only reads the flag.
 */
void ndt_i2cb_lock_tx(bool locked);

/** @brief Envelope slot the master last selected (0 if none). Diagnostic. */
uint16_t ndt_i2cb_selected_slot(void);

/** @brief Count of unknown command bytes seen (diagnostic). */
uint16_t ndt_i2cb_bad_commands(void);

#ifdef __cplusplus
}
#endif

#endif /* NDT_I2CB_H */
