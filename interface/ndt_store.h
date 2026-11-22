/**
 * @file  ndt_store.h
 * @brief Envelope record store for the NDT auxiliary board.
 *
 * Layer position:
 *
 *     ndt_store.c   <- record format: magic, slots, sequence, checksum
 *          |            (this file — application knowledge)
 *     m24m01e.c     <- chip: 17-bit addressing, 256-byte pages, ACK polling
 *          |
 *     i2ca_eeprom.c <- MCU: F280025 I2CA register access
 *
 * The store knows nothing about I2C, and the chip driver knows nothing about
 * echoes. Swapping the memory part touches only the middle layer; changing
 * the record format touches only this one.
 *
 * ── One record, nine pages ────────────────────────────────────────────────
 * A record is NDT_REC_WINDOW samples — 1024, i.e. 2048 bytes — plus 32 bytes
 * of metadata, so the old "one envelope, one 256-byte page" format is gone.
 * A slot is now nine pages: one for the metadata and eight for the samples.
 * It stays a whole number of pages because the M24M01E wraps a page write
 * back to the start of the same page instead of advancing, so no write may
 * ever straddle a page boundary.
 *
 *   ┌ slot k, base = k * 2304 ─────────────────────────────────────────────┐
 *   │ page 0  [ 0.. 31] metadata: magic, cmd_id, channel, t_ns, range,     │
 *   │                   trig_index, samples, seq, cksum                    │
 *   │         [32..255] unused                                             │
 *   │ pages 1..8        1024 samples, little-endian uint16                 │
 *   └──────────────────────────────────────────────────────────────────────┘
 *
 * 2304 bytes gives 56 slots in the 128 KB part, which is exactly seven
 * eight-channel sweeps — so a sweep never straddles the end of the ring and
 * slot k belongs to sweep k/8, channel k%8.
 *
 * The metadata page is written LAST. The directory scan keys on the magic in
 * page 0, so a save torn by a reset leaves a slot that still reads as blank
 * rather than as a record with garbage samples. This preserves the "never
 * visible half-formed" property that a single-page write used to give free.
 *
 * Slots are written as a ring in sequence order, oldest evicted first. The
 * write cursor and next sequence number are recovered by a directory scan in
 * ndt_store_init() — 56 reads of 32 bytes, about 44 ms at 400 kHz, paid once
 * at boot rather than on every save. There is deliberately no on-chip
 * superblock holding the cursor: a torn superblock write would lose the whole
 * store's ordering, and the scan cannot.
 *
 * Not internally locked: call from one context only (the main loop).
 */

#ifndef NDT_STORE_H
#define NDT_STORE_H

#include <stdint.h>
#include <stdbool.h>
#include "Policy/ndt_config.h"
#include "ndt_acq.h"
#include "Hardware/Drivers/m24m01e.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ── Derived geometry ────────────────────────────────────────────────────── */
#define NDT_STORE_PAGE_SIZE   M24M01E_PAGE_SIZE
#define NDT_STORE_CAPACITY    M24M01E_SIZE_BYTES

/** Metadata block, alone in page 0 of every slot. */
#define NDT_STORE_META_BYTES  (32u)

/** Samples, in bytes. One record. */
#define NDT_STORE_DATA_BYTES  (NDT_REC_WINDOW * 2u)              /* 2048 */

/** Pages of samples, and the page the samples start on. */
#define NDT_STORE_DATA_PAGES  (NDT_STORE_DATA_BYTES / NDT_STORE_PAGE_SIZE)
#define NDT_STORE_DATA_PAGE0  (1u)

/** Pages per slot: one metadata page plus the sample pages. */
#define NDT_STORE_SLOT_PAGES  (NDT_STORE_DATA_PAGE0 + NDT_STORE_DATA_PAGES)
#define NDT_STORE_SLOT_BYTES  (NDT_STORE_SLOT_PAGES * NDT_STORE_PAGE_SIZE)

/** Byte offset of the samples within a slot. */
#define NDT_STORE_DATA_OFFSET (NDT_STORE_DATA_PAGE0 * NDT_STORE_PAGE_SIZE)

#define NDT_STORE_SLOT_COUNT  ((uint16_t)(NDT_STORE_CAPACITY / NDT_STORE_SLOT_BYTES))

/* The whole point of the format: no write may straddle a page boundary,
 * because the M24M01E wraps a page write back to the start of the same page
 * instead of advancing. A slot is therefore a whole number of pages, and the
 * samples begin on a page boundary. */
#if (NDT_STORE_DATA_BYTES % NDT_STORE_PAGE_SIZE) != 0u
#error "Record samples are not a whole number of EEPROM pages"
#endif

#if NDT_STORE_META_BYTES > NDT_STORE_PAGE_SIZE
#error "Metadata block exceeds one 256-byte EEPROM page"
#endif

/* Spelled out rather than using NDT_STORE_SLOT_COUNT: that carries a
 * uint16_t cast for the C code, and the preprocessor reads a cast as a call
 * to an undefined identifier. */
#if (NDT_STORE_CAPACITY / NDT_STORE_SLOT_BYTES) < NDT_CH_COUNT
#error "Store cannot hold even one full sweep"
#endif

/* ── I2CB stream lengths (bytes) ─────────────────────────────────────────── */
#define NDT_SUMMARY_STREAM_LEN  (28u)

/* 18, not 16: the record now carries a threshold-crossing index, and a master
 * cannot place the samples on a time axis without it. The first 16 bytes are
 * unchanged, so a master still reading 16 loses only that field. */
#define NDT_INFO_STREAM_LEN     (18u)

/* ── Status ──────────────────────────────────────────────────────────────── */
typedef enum {
    NDT_STORE_OK = 0,
    NDT_STORE_ERR_PARAM,      /**< NULL pointer or geometry mismatch        */
    NDT_STORE_ERR_RANGE,      /**< Slot index out of range                  */
    NDT_STORE_ERR_IO,         /**< Underlying EEPROM driver reported a fault*/
    NDT_STORE_ERR_NOT_FOUND,  /**< No record carries the requested ID       */
    NDT_STORE_ERR_CORRUPT,    /**< Checksum mismatch on load                */
    NDT_STORE_ERR_EMPTY       /**< Nothing valid was offered to save        */
} ndt_store_status_t;

/* ── Handle ──────────────────────────────────────────────────────────────── */
typedef struct {
    m24m01e_t *dev;        /**< Bound memory device (not owned)             */
    uint16_t   cursor;     /**< Next slot to write                          */
    uint32_t   next_seq;   /**< Sequence number for the next envelope saved */
} ndt_store_t;

/* ── API ─────────────────────────────────────────────────────────────────── */

/**
 * Bind the store to an already-initialised, already-probed EEPROM handle and
 * recover the write cursor by scanning the directory.
 *
 * @note Blocking, roughly 0.3 s at 400 kHz. Call before the watchdog is
 *       enabled, or service the watchdog from the scan.
 */
ndt_store_status_t ndt_store_init(ndt_store_t *st, m24m01e_t *dev);

/**
 * @brief Save ONE record at the store's cursor and advance it.
 *
 * This is what the per-channel save calls: a sweep writes each channel's
 * record here as soon as the capture produces it, so RAM never holds more
 * than one record. The cursor wraps round the ring, evicting the oldest.
 *
 * Writes the sample pages first and the metadata page last, so a save torn
 * by a reset leaves a slot the directory scan still reads as blank.
 *
 * @param info          Metadata for this record. Ignored if `valid` is 0.
 * @param data          NDT_REC_WINDOW samples, time-ordered.
 * @param status_flags  Board status word to stamp into the record.
 * @param slot          Out: the slot written. Optional.
 *
 * @return NDT_STORE_ERR_EMPTY if @p info was not marked valid.
 *
 * @note Blocking, ~97 ms: nine pages, each a 256-byte transfer plus up to
 *       5 ms of internal write cycle. The watchdog is serviced per page.
 */
ndt_store_status_t ndt_store_save_record(ndt_store_t *st,
                                         const ndt_env_info_t *info,
                                         const uint16_t *data,
                                         uint16_t status_flags,
                                         uint16_t *slot);

/**
 * @brief Load one slot's metadata and samples.
 * @param data Destination for NDT_REC_WINDOW words, or NULL for a
 *             metadata-only query.
 * @return NDT_STORE_ERR_CORRUPT still returns the data, so the caller may
 *         inspect it.
 * @note Blocking, ~70 ms for the eight sample pages at 400 kHz (reads have
 *       no write cycle to wait on). The watchdog is serviced per page.
 */
ndt_store_status_t ndt_store_load_slot(ndt_store_t *st, uint16_t slot,
                                       ndt_env_info_t *info, uint16_t *data);

/* ── I2CB serialisation ──────────────────────────────────────────────────── */

/**
 * @brief Serialise a sweep result into the 28-byte little-endian stream
 *        served by I2CB command 0x09:
 *        cmd_id(2) status(2) count(2) early(2) timedout(2) missed(2)
 *        channels_done(2) per_ch(8x1) sample_period_ns(2)
 *        save_first_slot(2) save_count(2)
 *
 * `early` and `timedout` hold the positions the retired `dropped` and
 * `truncated` fields had, so the stream length and every offset are
 * unchanged — only those two meanings moved. See ndt_sweep_result_t.
 *
 * The last two fields close the save/load round trip: a FIRE saves each
 * channel as it goes, so by the time the sweep ends the master already knows
 * where its records landed and can walk slots save_first_slot ..
 * save_first_slot + save_count - 1 (each taken modulo NDT_STORE_SLOT_COUNT)
 * with command 0x07. `save_count` is 8 when every element echoed and less
 * when some timed out.
 *
 * One byte value per array element (C28x has no 8-bit storage).
 */
void ndt_store_summary_to_stream(const ndt_sweep_result_t *res,
                                 uint16_t status_flags,
                                 uint16_t save_first_slot,
                                 uint16_t save_count,
                                 volatile uint16_t *out);

/**
 * @brief Serialise record metadata into the 18-byte little-endian stream
 *        served by I2CB command 0x0A:
 *        cmd_id(2) channel(1) valid(1) t_ns(4) range_cm(2) peak(2)
 *        trip_flags(1) pad(1) samples(2) trig_index(2)
 *
 * t_ns is the arrival time of the CROSSING, which sits at sample
 * `trig_index` — not at sample 0. Sample i is therefore at
 * t_ns + (i - trig_index) * sample_period_ns, with the samples before the
 * crossing carrying negative offsets.
 */
void ndt_store_info_to_stream(const ndt_env_info_t *info,
                              volatile uint16_t *out);

/** @brief Human-readable status text, for logging. */
const char *ndt_store_strerror(ndt_store_status_t s);

#ifdef __cplusplus
}
#endif

#endif /* NDT_STORE_H */
