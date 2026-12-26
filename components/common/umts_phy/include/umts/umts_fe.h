/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Streaming receive front end for the WCDMA UE: 16 Msps complex in -> chip-rate
 * (3.84 Mcps) complex out, as a stateful pipeline so a long capture can be fed
 * in small blocks and only the chip-rate output is held. This is what lets the
 * cell search run in the S31's internal RAM (no PSRAM), the same way the LTE
 * PHY streams subframes rather than buffering a whole capture.
 *
 * Pipeline: polyphase resample 12/25 -> RRC matched filter (0.22) -> decimate
 * by 2 keeping one half-chip phase. It is exactly the umts_resamp -> umts_rrc ->
 * umts_decimate2 chain, just stateful across blocks (verified equivalent in the
 * host test). Call umts_resamp_init() and umts_rrc_init() once before use. */

#ifndef UMTS_UMTS_FE_H_
#define UMTS_UMTS_FE_H_

#include <stdint.h>
#include "umts/umts_sync.h"

#ifdef __cplusplus
extern "C" {
#endif

struct umts_fe {
	unsigned int phase;        /* decimation phase kept (0 or 1) */
	/* resampler stage: ring of 16 Msps inputs, output index */
	umts_cf rin[64];
	uint64_t nin;              /* inputs received */
	uint64_t rn;               /* next resampler output index */
	/* RRC stage: ring of 7.68 Msps samples, output index */
	umts_cf mr[64];
	uint64_t mc;               /* resampler outputs received (RRC inputs) */
	uint64_t my;               /* next RRC output index */
};

/** Start (or restart) the front end, keeping decimation @p phase (0 or 1). */
void umts_fe_reset(struct umts_fe *fe, unsigned int phase);

/** Feed @p n input samples (16 Msps). Chip-rate (3.84 Mcps) output samples are
 *  appended to @p out starting at @p *nout (updated), up to @p out_cap. Returns
 *  the number of chips appended by this call. Safe to call repeatedly. */
uint32_t umts_fe_push(struct umts_fe *fe, const umts_cf *in, uint32_t n,
		      umts_cf *out, uint32_t *nout, uint32_t out_cap);

#ifdef __cplusplus
}
#endif

#endif /* UMTS_UMTS_FE_H_ */
