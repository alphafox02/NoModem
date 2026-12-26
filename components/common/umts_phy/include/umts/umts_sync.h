/* SPDX-License-Identifier: GPL-3.0-or-later */
/* WCDMA cell-search correlators, 3GPP TS 25.214 sec 5 (initial cell search).
 *
 * All three stages run on CHIP-RATE complex baseband (1 sample/chip): the
 * front-end resampler (16 Msps -> 3.84 Mcps) feeds these. Portable C with a
 * single-precision FPU in mind (the S31 has one); also built on the PC.
 *
 * Stage 1  umts_psc_slot_sync  -> slot boundary (P-SCH, common to all cells)
 * Stage 2  umts_ssc_detect     -> per-slot SSC indices (S-SCH) -> code group
 * Stage 3  umts_cpich_id       -> primary scrambling code within the group
 */

#ifndef UMTS_UMTS_SYNC_H_
#define UMTS_UMTS_SYNC_H_

#include <stdint.h>
#include "umts/umts_codes.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Chip-rate complex baseband sample. */
typedef struct {
	float re, im;
} umts_cf;

/** Stage 1: find the slot boundary by folding the 256-chip PSC matched filter
 *  over @p nslots slots. @p x holds at least (nslots+1)*2560 chip-rate samples.
 *  @p slot_start <- best offset in 0..2559; @p peak_ratio <- peak/mean of the
 *  folded metric (a lock-quality figure, higher is cleaner). Returns 0, or
 *  -1 if there are too few samples. */
int umts_psc_slot_sync(const umts_cf *x, uint32_t nsamp, uint32_t nslots,
		       uint32_t *slot_start, float *peak_ratio);

/** Streaming form of stage 1, for when the chip-rate span is too large to hold
 *  in RAM: fold the PSC matched filter into one bin per slot-phase (0..2559) as
 *  chips arrive, keeping only a 256-chip window and the 2560 bins (~12 KB) rather
 *  than the whole span. Reset, push the chip stream in any block sizes, then read
 *  the result; equivalent to umts_psc_slot_sync over the same samples. */
struct umts_psc_fold {
	int8_t pre[UMTS_SYNC_CHIPS], pim[UMTS_SYNC_CHIPS]; /* the PSC */
	umts_cf win[UMTS_SYNC_CHIPS];                      /* circular 256-chip window */
	uint64_t count;                                    /* chips pushed so far */
	float bins[UMTS_CHIPS_PER_SLOT];                   /* folded |corr| per slot-phase */
};
void umts_psc_fold_reset(struct umts_psc_fold *f);
void umts_psc_fold_push(struct umts_psc_fold *f, const umts_cf *x, uint32_t n);
/** @p slot_start <- argmax bin (0..2559), @p peak_ratio <- peak/mean. Returns 0,
 *  or -1 if fewer than one full window was pushed. */
int umts_psc_fold_result(const struct umts_psc_fold *f, uint32_t *slot_start, float *peak_ratio);

/** Stage 2: with the slot boundary known, read the SSC index (0..15) present in
 *  each of the 15 slots of one frame. @p x starts at @p slot_start; needs
 *  15*2560 samples from there. @p seq <- 15 indices. Returns 0. */
int umts_ssc_detect(const umts_cf *x, uint32_t seq_len, int *seq);

/** Match a detected 15-slot SSC index sequence (0-based, from umts_ssc_detect)
 *  against 3GPP 25.213 Table 4. Sets @p group (0..63, the cell's scrambling code
 *  group) and @p frame_slot (0..14, the frame-slot of det[0], i.e. frame sync);
 *  returns the number of the 15 slots that matched (15 = exact, >=13 is a
 *  confident lock despite a few SSC slips). The 8 primary scrambling codes to
 *  try next (umts_cpich_id) are then codes group*8 .. group*8+7. */
int umts_ssc_match_group(const int *det, unsigned int *group, unsigned int *frame_slot);

/** Test/diagnostic view of the 25.213 Table 4 rows (SSC number 1..16, 64x15). */
const uint8_t (*umts_ssc_table(void))[15];

/** Stage 3: within @p code_group (0..63, from the S-SCH sequence) identify which
 *  of the 8 candidate primary scrambling codes the cell uses, by correlating the
 *  CPICH over @p corr_chips chips from @p x. Returns 0..7, or -1 on bad input. */
int umts_cpich_id(const umts_cf *x, unsigned int code_group, uint32_t corr_chips);

/** Stage 3, carrier-offset-robust. @p x must start at a FRAME boundary (the
 *  scrambling code restarts there). For each of the 8 primary codes of the group,
 *  descramble and integrate the CPICH in short coherent segments, combining the
 *  segment magnitudes non-coherently so a carrier offset cannot null it. @p scr_re
 *  /@p scr_im are caller scratch of @p corr_chips int8 each (so this needs no big
 *  static). @p conf <- winner metric / mean of the 8 (a confidence, >~1.5 is a
 *  clear pick). Returns 0..7, or -1 on bad input. */
int umts_cpich_seg_id(const umts_cf *x, unsigned int code_group, uint32_t corr_chips,
		      int8_t *scr_re, int8_t *scr_im, float *conf);

#ifdef __cplusplus
}
#endif

#endif /* UMTS_UMTS_SYNC_H_ */
