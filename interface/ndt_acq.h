/**
 * @file  ndt_acq.h
 * @brief Single-element pulse-echo acquisition: CPU-polled, PPB-gated,
 *        ring-buffered pre/post-trigger recording.
 *
 * One FIRE performs eight serial shots and produces EIGHT records — exactly
 * one per channel, NDT_REC_WINDOW samples each, with the threshold crossing
 * at index NDT_REC_PRE_SAMPLES. See the record-geometry block in
 * ndt_config.h for the window split and what it costs in minimum range.
 *
 * Three stages, deliberately separable (the arrangement this inherits from
 * Envelope_record_of_1ms):
 *
 *   capture   the ring fills forever, the PPB marks the crossing
 *   save      the ring is unwrapped into one time-ordered record
 *   transfer  the finished record is handed to a slow consumer
 *
 * The middle stage is the point. A ring is the only way to hold the samples
 * that preceded the trigger, but a ring is not a record — its indices mean
 * nothing without the trigger position, and it keeps being overwritten. The
 * record is the frozen, time-ordered block the EEPROM writer can work
 * through at its own pace while the ring is already gone.
 */

#ifndef NDT_ACQ_H
#define NDT_ACQ_H

#include <stdbool.h>
#include <stdint.h>
#include "Policy/ndt_config.h"

/* ═══════════════════════════════════════════════════════════════════════════
 * Compile-time invariants
 * ═══════════════════════════════════════════════════════════════════════════ */

/* The capture loop masks the ring index instead of comparing it. */
#if (NDT_REC_WINDOW & NDT_REC_MASK) != 0u
#error "NDT_REC_WINDOW must be a power of two"
#endif

#if NDT_REC_WINDOW < 2u
#error "Record must hold at least two samples"
#endif

/* The ring holds the whole window, so the pre-trigger half cannot exceed it
 * — and a post half of zero would make the crossing the last sample. */
#if NDT_REC_PRE_SAMPLES >= NDT_REC_WINDOW
#error "Pre-trigger half does not leave room for any post-trigger samples"
#endif

/* NDT_REC_ARM_SAMPLES is how long the loop refuses to honour a trip. If that
 * stretch outlasted the ToF deadline, every shot would time out before it
 * could ever arm and no echo could be recorded at all. */
#if ((NDT_REC_ARM_SAMPLES * SAMPLE_PERIOD_NS) >= \
     (NDT_TOF_TIMEOUT_MS * 1000000UL))
#error "Pre-trigger fill outlasts the ToF deadline: no crossing can be honoured"
#endif

/* CPU Timer 1 is a 32-bit down-counter. */
#if NDT_TOF_TICKS > 0xFFFFFFFFUL
#error "NDT_TOF_TIMEOUT_MS exceeds the range of CPU Timer 1"
#endif

/* ═══════════════════════════════════════════════════════════════════════════
 * Envelope metadata
 * ═══════════════════════════════════════════════════════════════════════════ */

/**
 * One recorded echo. This is the record the master asked for: which firing
 * command produced it, which element heard it, and when.
 *
 * `t_ns` has t = 0 at the start of that channel's excitation burst and marks
 * the sample that crossed the threshold. That sample is NOT the record's
 * first one — it sits at index `trig_index`, with `trig_index` samples of
 * pre-trigger history ahead of it. The time axis of sample i is therefore
 *
 *     t_ns + ((int32_t)i - trig_index) * SAMPLE_PERIOD_NS
 *
 * so samples before the crossing carry negative times relative to it. (In
 * the scheme this replaced the crossing WAS sample 0 and the pre-trigger
 * history did not exist; code that assumed `t_ns + i * period` must be
 * updated.)
 *
 * Note that a threshold crossing is not the echo's true onset: the envelope
 * rises out of the noise before it first exceeds the trip level, so t_ns
 * carries a small threshold-dependent bias. That rise is now actually in the
 * record — it is what the pre-trigger half is for — so off-board analysis
 * should fit it rather than take t_ns at face value.
 */
typedef struct
{
    uint16_t cmd_id;      /**< ID of the FIRE command that produced it      */
    uint16_t channel;     /**< 0..7 — transmitter and sole receiver         */
    uint32_t t_ns;        /**< burst start -> threshold crossing            */
    uint16_t range_cm;    /**< one-way range implied by t_ns at cp nominal  */
    uint16_t peak;        /**< peak |sample - 2048| over the record         */
    uint16_t trip_flags;  /**< ADC_EVT_TRIPHI / ADC_EVT_TRIPLO as latched   */
    uint16_t trig_index;  /**< record index of the crossing                 */
    uint16_t samples;     /**< record length, NDT_REC_WINDOW                */
    uint16_t valid;       /**< non-zero once fully populated                */
} ndt_env_info_t;

/**
 * Result of one eight-shot sweep.
 *
 * `count` is at most NDT_CH_COUNT now: one record per channel, so `per_ch[]`
 * is 0 or 1 per element and never more. A zero means that element never
 * crossed the threshold inside its ToF deadline.
 *
 * `early` and `timedout` occupy the wire positions the retired `dropped` and
 * `truncated` fields held in the 28-byte SUMMARY stream, so the stream
 * length and field offsets are unchanged — only the meanings are. Neither
 * old condition can arise any more: there is no slot set to exhaust, and the
 * post half always runs to completion so a record cannot be cut off.
 */
typedef struct
{
    uint16_t cmd_id;
    uint16_t count;                    /**< records stored, all channels    */
    uint16_t early;                    /**< trips suppressed during the
                                            pre-trigger fill                */
    uint16_t timedout;                 /**< shots whose ToF deadline expired
                                            with no crossing                */
    uint16_t missed;                   /**< shots that lost a sample to an
                                            interrupt (ADCINTOVF)           */
    uint16_t channels_done;            /**< shots completed (8 = full sweep)*/
    uint16_t per_ch[NDT_CH_COUNT];     /**< records stored per channel, 0/1 */
} ndt_sweep_result_t;

/* ═══════════════════════════════════════════════════════════════════════════
 * API
 * ═══════════════════════════════════════════════════════════════════════════ */

/**
 * One-time setup: programs the configured PPB trip threshold on both ADCs.
 *
 * Call after the ADCs and ePWM1 are configured; does not start conversions.
 * There is no DMA or interrupt to set up — the capture loop polls.
 */
void NDT_acqInit(void);

/**
 * Set the PPB trip threshold on both ADCs, in counts either side of the 2048
 * reference offset. Clamped to [NDT_PPB_TRIP_MIN, NDT_PPB_TRIP_MAX].
 *
 * Exposed because the shipped default is a guess: see ndt_config.h.
 */
void NDT_acqSetThreshold(uint16_t counts);

/** The threshold currently programmed. */
uint16_t NDT_acqThreshold(void);

/**
 * Start a sweep: clear the envelope table and tag everything recorded from
 * here until NDT_acqEndSweep() with @p cmd_id.
 */
void NDT_acqBeginSweep(uint16_t cmd_id);

/**
 * Snapshot CPU Timer 0 as t = 0 for the next shot AND arm the ToF deadline
 * on CPU Timer 1. Call immediately before ndt_pulser_burst(), so both the recorded
 * arrival time and the NDT_TOF_TIMEOUT_MS budget are referenced to burst
 * start.
 */
void NDT_acqMarkFire(void);

/**
 * Run one channel's listen window and, if the threshold is crossed, leave a
 * finished record in the record buffer.
 *
 * Blocking and CPU-bound: the capture loop polls every conversion, so the
 * only thing that runs concurrently is an interrupt — and each one costs a
 * sample. Duration is crossing-dependent: NDT_REC_POST_SAMPLES after the
 * crossing, or the full NDT_TOF_TIMEOUT_MS if there is none (~40.5 ms worst
 * case).
 *
 * Call immediately after that channel's tone burst, the transmit-to-receive
 * dead time, and the T/R switch. Exactly one record is produced per call —
 * the first honoured crossing wins and the shot ends; later echoes in the
 * same window are not recorded.
 *
 * On return the record buffer is overwritten, so the caller must transfer
 * the previous channel's record (to the EEPROM) before calling again.
 *
 * Out-of-range @p ch is ignored.
 *
 * @return true if a record was captured, false on ToF expiry.
 */
bool NDT_acqRunChannel(uint16_t ch);

/** Finish a sweep: no further recording until the next NDT_acqBeginSweep(). */
void NDT_acqEndSweep(void);

/** Result of the sweep in progress or just finished (statically owned). */
const ndt_sweep_result_t *NDT_acqResult(void);

/** Metadata of the record currently in RAM. */
const ndt_env_info_t *NDT_acqRecordInfo(void);

/**
 * The record currently in RAM: NDT_REC_WINDOW samples in time order, oldest
 * first, with the threshold crossing at index NDT_REC_PRE_SAMPLES.
 *
 * This is the one and only sample buffer the firmware publishes — the whole
 * point of saving channel by channel is that RAM never holds more than one
 * record. It is served directly as the I2CB sample stream and read directly
 * by ndt_store, so neither has to rearrange it.
 */
uint16_t *NDT_acqRecord(void);

/** Writable metadata, for ndt_store's load path. */
ndt_env_info_t *NDT_acqRecordInfoMut(void);

/** One-way range in centimetres implied by an arrival time, at cp nominal. */
uint32_t NDT_acqRangeCm(uint32_t t_ns);

#endif /* NDT_ACQ_H */
