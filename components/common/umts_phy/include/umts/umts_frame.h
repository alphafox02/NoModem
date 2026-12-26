/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Frame-slot S-SCH accumulator for the WCDMA UE.
 *
 * A full 10 ms frame (160000 samples at 16 Msps) is longer than one gapless
 * esp_sdr span (46080 = 2.88 ms, ~4 slots), so the 15-slot S-SCH can't be read
 * in a single capture. But the SSC sequence is periodic with the frame, so we
 * accumulate: each captured slot's 16-way SSC correlation is folded into one of
 * 15 frame-slot bins, chosen from the slot's absolute chip index (derived from
 * the capture's t0 cycle count). After enough spans - taken at varied frame
 * phases - cover all 15 bins, the per-bin argmax gives the SSC sequence, which
 * umts_ssc_match_group turns into the code group and frame sync.
 *
 * Bins are numbered relative to the first slot seen (so the resolved sequence is
 * a cyclic rotation of the canonical one - which umts_ssc_match_group handles). */

#ifndef UMTS_UMTS_FRAME_H_
#define UMTS_UMTS_FRAME_H_

#include <stdint.h>
#include "umts/umts_sync.h"

#ifdef __cplusplus
extern "C" {
#endif

struct umts_ssc_acc {
	float mag[UMTS_SLOTS_PER_FRAME][UMTS_NUM_SSC]; /* summed |SSC corr| per bin */
	uint16_t count[UMTS_SLOTS_PER_FRAME];          /* slots folded into each bin */
	int64_t ref;                                   /* abs chip of bin-0 boundary */
	int have_ref;
};

/** Clear the accumulator. */
void umts_ssc_acc_reset(struct umts_ssc_acc *a);

/** Fold every complete slot of one chip-rate span into the accumulator.
 *  @p chips,@p nchips: the span, decimated to 1 sample/chip.
 *  @p base_chip: absolute chip index of chips[0] (from the capture's t0; any
 *    fixed per-span filter delay cancels because bins are relative).
 *  @p slot_phase: chip offset of the first slot boundary in this span (0..2559,
 *    from umts_psc_slot_sync). Returns how many of the 15 bins are now covered. */
int umts_ssc_acc_add(struct umts_ssc_acc *a, const umts_cf *chips, uint32_t nchips,
		     int64_t base_chip, uint32_t slot_phase);

/** Fold one already-isolated 256-chip SCH field (at absolute chip @p boundary_chip,
 *  a slot boundary) into the accumulator, using the P-SCH as phase pilot. For the
 *  streaming on-chip path, which never holds a whole span: the caller slices each
 *  slot out of the chip stream at the P-SCH boundary and passes it here. */
void umts_ssc_acc_add_slot(struct umts_ssc_acc *a, const umts_cf *field, int64_t boundary_chip);

/** @return How many of the 15 frame-slot bins have at least one slot. */
int umts_ssc_acc_bins(const struct umts_ssc_acc *a);

/** Resolve the 15-slot SSC index sequence (0-based) by per-bin argmax into
 *  @p seq. @return the smallest per-bin slot count (0 if any bin is empty, so
 *  the sequence is not yet complete). */
int umts_ssc_acc_resolve(const struct umts_ssc_acc *a, int *seq);

#ifdef __cplusplus
}
#endif

#endif /* UMTS_UMTS_FRAME_H_ */
