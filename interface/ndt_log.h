/**
 * @file  ndt_log.h
 * @brief Diagnostic event log — boots, faults and sweep outcomes, persisted.
 *
 * A sibling of ndt_store.c, not an extension of it: same layer, same chip,
 * deliberately separate format. Two reasons that matter more than taste.
 * ndt_store.c holds one 256-byte staging buffer across the whole nine-page
 * save loop, so a log write landing inside a record save would clobber it
 * mid-record; a separate 16-word buffer makes that impossible by
 * construction rather than by convention. And ndt_store.h is part of the NVM
 * port's surface (Hardware/Hal/ndt_nvm.h includes it), which should not grow
 * to carry a diagnostic format. The two also version independently —
 * STORE_VERSION must not have to move because a log field changed.
 *
 * ── Where it lives ───────────────────────────────────────────────────────
 * 0x1F800..0x1FFFF: the 2 KB the record ring leaves over, because
 * 56 slots x 2304 bytes = 129024 = 0x1F800 exactly. 128 entries of 16 bytes,
 * 16 entries per 256-byte page, so no entry ever straddles a page — the same
 * invariant the record format is built around, for the same reason (the
 * M24M01E wraps a page write back to the start of the same page instead of
 * advancing). The region also sits wholly inside the upper 64 KB half, so no
 * access needs the A16 device-select restart.
 *
 * ── Integrity: the CRC is the ONLY mechanism ──────────────────────────────
 * One entry is one 16-byte write, hence one page-program cycle, and there is
 * NO ordering guarantee inside a page program: a supply collapse during the
 * internal write cycle can leave any subset of the sixteen bytes programmed.
 * So the record store's "metadata page last" trick (ndt_store.h) has no
 * analogue here, and putting the CRC at the end buys nothing structurally —
 * it is the CRC value itself that detects a torn entry, not its position.
 * This is worth stating plainly because the record store's genuinely-correct
 * ordering trick invites exactly the wrong intuition.
 *
 * CRC-16 rather than the additive env_checksum() in ndt_store.c, and that
 * divergence is deliberate — do not "harmonise" them. An additive sum is the
 * right trade over 2048 sample bytes, where a table-free CRC would cost
 * 16384 iterations. Over 14 bytes it is weak against the dominant EEPROM
 * failure mode, a run of bytes left unprogrammed at 0xFF, while a bitwise
 * CRC-16 costs 112 iterations — microseconds against a 5 ms write.
 *
 * ── Rate limiting is load-bearing, not a refinement ──────────────────────
 * See the block comment on NDT_LOG_MIN_WRITE_MS in Policy/ndt_config.h, and
 * ndt_log_append() in ndt_log.c. A chattering THP line can drive the state
 * machine through THERMAL_FAULT <-> IDLE at ~100 Hz; without coalescing that
 * is ~200 entries/s and the whole ring is overwritten in 0.64 s, destroying
 * the first and only interesting entry.
 *
 * ── Endurance ────────────────────────────────────────────────────────────
 * The M24M01E write-cycle rating is NOT recorded anywhere in this tree.
 * Confirm it, and its units, in DS13858 Rev 4 before shipping: specifically
 * whether the rating is per page or per byte, and whether a 16-byte partial
 * page write consumes a cycle for the other 240 bytes. That answer moves the
 * wear arithmetic by 16x. The limits in ndt_config.h are sized for the
 * pessimistic per-page reading, so a per-byte rating only adds margin.
 *
 * Not internally locked: call from one context only (the main loop), and
 * never from inside an ndt_store_* call. See ndt_nvm_log().
 */

#ifndef NDT_LOG_H
#define NDT_LOG_H

#include <stdint.h>
#include <stdbool.h>
#include "Policy/ndt_config.h"
#include "ndt_store.h"
#include "Hardware/Drivers/m24m01e.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ── Entry geometry ──────────────────────────────────────────────────────── */
#define NDT_LOG_MAGIC0    (0x4Cu)   /* 'L' */
#define NDT_LOG_MAGIC1    (0x47u)   /* 'G' */
#define NDT_LOG_VERSION   (0x01u)

/** Total bytes the log occupies. */
#define NDT_LOG_BYTES     (NDT_LOG_ENTRIES * NDT_LOG_ENTRY_BYTES)

/* ── Layout guards ───────────────────────────────────────────────────────── */

#if (NDT_LOG_BASE_ADDR % NDT_STORE_PAGE_SIZE) != 0u
#error "Log region must start on a 256-byte EEPROM page boundary"
#endif

/* An entry that straddled a page would be wrapped back to the page start by
 * the device, silently corrupting a neighbour. */
#if (NDT_STORE_PAGE_SIZE % NDT_LOG_ENTRY_BYTES) != 0u
#error "Log entries must tile a page exactly, or one would straddle a page"
#endif

#if (NDT_LOG_BASE_ADDR + NDT_LOG_BYTES) > NDT_STORE_CAPACITY
#error "Log region runs past the end of the device"
#endif

/* A16 lives in the I2C device-select byte, so a region spanning 0x10000 would
 * force a transport restart mid-entry. It does not today (0x1F800..0x1FFFF). */
#if (NDT_LOG_BASE_ADDR >> 16) != ((NDT_LOG_BASE_ADDR + NDT_LOG_BYTES - 1u) >> 16)
#error "Log region straddles the 64 KB A16 boundary"
#endif

/* THE IMPORTANT ONE. The record ring ends at exactly 0x1F800 today, so there
 * is ZERO slack between it and this region. Raising NDT_REC_PRE_SAMPLES or
 * NDT_REC_POST_SAMPLES grows the slot stride and shrinks the slot count, and
 * the product can then exceed the base address — a 2048-sample window gives
 * 30 slots x 4352 bytes = 130560, which runs 1536 bytes INTO the log.
 *
 * The division is spelled out rather than using NDT_STORE_SLOT_COUNT because
 * that macro carries a (uint16_t) cast and the preprocessor reads a cast as a
 * call to an undefined identifier — the same reason ndt_store.h spells out
 * its own capacity guard. */
#if ((NDT_STORE_CAPACITY / NDT_STORE_SLOT_BYTES) * NDT_STORE_SLOT_BYTES) \
     > NDT_LOG_BASE_ADDR
#error "Record ring overlaps the log region: shrink the record window"
#endif

/* ── Status ──────────────────────────────────────────────────────────────── */
typedef enum {
    NDT_LOG_OK = 0,
    NDT_LOG_ERR_PARAM,      /**< NULL pointer or bad argument               */
    NDT_LOG_ERR_RANGE,      /**< Entry index out of range                   */
    NDT_LOG_ERR_IO,         /**< EEPROM driver reported a fault             */
    NDT_LOG_ERR_BLANK,      /**< That entry has never been written          */
    NDT_LOG_ERR_CORRUPT,    /**< Magic, version or CRC rejected the entry   */
    NDT_LOG_ERR_DOWN,       /**< Latched off after a write failure          */
    NDT_LOG_ERR_BUDGET,     /**< Per-boot write budget exhausted            */
    NDT_LOG_ERR_DEFERRED    /**< Coalesced into the pending entry, not written */
} ndt_log_status_t;

/* ── Fetch status, as reported in the cmd 0x0E stream header ─────────────── */
#define NDT_LOG_FETCH_OK       (0u)
#define NDT_LOG_FETCH_BLANK    (1u)
#define NDT_LOG_FETCH_CORRUPT  (2u)
#define NDT_LOG_FETCH_DOWN     (3u)

/* ── Handle ──────────────────────────────────────────────────────────────── */
typedef struct {
    m24m01e_t *dev;          /**< Bound memory device (not owned)            */
    uint16_t   cursor;       /**< Next entry index to allocate               */
    uint32_t   next_seq;     /**< Sequence number for the next entry         */
    uint16_t   writes;       /**< Physical page programs since reset         */
    uint16_t   down;         /**< Sticky: a write failed, stop touching bus  */
    uint16_t   valid;        /**< Valid entries found by the boot scan       */
    uint16_t   pendSlot;     /**< Ring index the RAM-mirrored entry occupies */
    uint16_t   pendDirty;    /**< Mirror holds repeats not yet programmed    */
    uint32_t   lastWriteMs;  /**< millis() of the last physical program      */
} ndt_log_t;

/* ── API ─────────────────────────────────────────────────────────────────── */

/**
 * Bind the log to an already-initialised, already-probed EEPROM handle and
 * recover the ring cursor by scanning all NDT_LOG_ENTRIES entries.
 *
 * There is deliberately no on-chip cursor, for the same reason the record
 * store has no superblock: a torn cursor write would lose the whole log's
 * ordering, and a scan cannot.
 *
 * @note Blocking, ~58 ms (128 reads of 16 bytes at 400 kHz). The watchdog is
 *       serviced per entry, so this is safe even if wd_init() ever moves
 *       earlier than it is today — which is the only reason that servicing
 *       is there, since at present the watchdog is not yet armed.
 */
ndt_log_status_t ndt_log_init(ndt_log_t *lg, m24m01e_t *dev);

/**
 * Append the boot entry, carrying the reset cause in @p status_flags.
 *
 * Call AFTER the watchdog-reset cause has been latched into the status word,
 * or the entry records the wrong cause.
 *
 * Contains the reset-loop guard: if the newest entry is already a BOOT whose
 * status shows STATUS_WD_RESET, this rewrites that entry's repeat count
 * instead of consuming a new slot. Without it, a watchdog firing every
 * 210 ms would write ~5 entries/s indefinitely — neither the per-boot budget
 * nor the write interval survives a reset, but the entry on the chip does.
 */
ndt_log_status_t ndt_log_boot(ndt_log_t *lg, uint16_t status_flags);

/**
 * Offer one event to the log. Whether it becomes a bus transaction is this
 * function's decision, not the caller's — see the rate-limit rules in
 * Policy/ndt_config.h.
 *
 * @param event         One of the NDT_LOGEV_* ids.
 * @param detail        Event-specific; 0 when unused. Truncated to 8 bits.
 * @param status_flags  Snapshot stored with the entry, so it is self-describing.
 *
 * @return NDT_LOG_OK when a new entry was programmed, NDT_LOG_ERR_DEFERRED
 *         when it coalesced into the pending entry (not an error — the
 *         caller uses this to decide whether to raise STATUS_LOG_PENDING),
 *         or an error.
 *
 * @note Blocking: ~5 ms when it writes, ~32 ms if the device NACKs, and
 *       immediate when deferred, down, or over budget. Never call this
 *       between a fault being detected and HV being dropped.
 */
ndt_log_status_t ndt_log_append(ndt_log_t *lg, uint16_t event,
                                uint16_t detail, uint16_t status_flags);

/**
 * Program the pending entry if it holds repeats that are not yet on the chip.
 * Called when the loop has time to spare — at the start of a sweep — so a
 * chatter burst that simply stopped does not sit in RAM indefinitely.
 */
ndt_log_status_t ndt_log_flush(ndt_log_t *lg);

/**
 * Read one entry into the I2CB stream buffer, newest-first.
 *
 * @param index  0 is the newest entry, up to NDT_LOG_ENTRIES-1. Relative
 *               rather than absolute because the cursor lives only in RAM,
 *               so a master has no other way to learn where the ring is.
 * @param out    NDT_LOG_STREAM_LEN byte values: [0..1] index served,
 *               [2] absolute slot, [3] NDT_LOG_FETCH_*, [4..19] raw entry.
 *
 * Always fills @p out, including on failure — byte 3 tells the master what
 * went wrong, so a torn entry is reported rather than inferred from garbage.
 *
 * @note Blocking, ~1 ms. Main-loop context only: this touches the same
 *       unlocked I2CA transport the record store uses.
 */
ndt_log_status_t ndt_log_to_stream(ndt_log_t *lg, uint16_t index,
                                   volatile uint16_t *out);

/** @brief Valid entries seen by the boot scan. Diagnostic. */
uint16_t ndt_log_count(const ndt_log_t *lg);

/** @brief Human-readable form of a status code. */
const char *ndt_log_strerror(ndt_log_status_t s);

#ifdef __cplusplus
}
#endif

#endif /* NDT_LOG_H */
