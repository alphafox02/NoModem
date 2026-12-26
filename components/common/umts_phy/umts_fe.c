/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Streaming resample -> RRC -> decimate front end. See umts_fe.h. */

#include "umts/umts_fe.h"
#include "umts/umts_resamp.h"
#include "umts/umts_rrc.h"

#define RING 64U
#define RMASK (RING - 1U)

void umts_fe_reset(struct umts_fe *fe, unsigned int phase)
{
	fe->phase = phase & 1U;
	fe->nin = 0;
	fe->rn = 0;
	fe->mc = 0;
	fe->my = 0;
}

uint32_t umts_fe_push(struct umts_fe *fe, const umts_cf *in, uint32_t n,
		      umts_cf *out, uint32_t *nout, uint32_t out_cap)
{
	const float *proto = umts_resamp_proto();
	const float *taps = umts_rrc_taps();
	const uint32_t tpp = UMTS_RESAMP_TAPS_PER_PHASE;
	uint32_t produced = 0;

	for (uint32_t s = 0; s < n; s++) {
		fe->rin[fe->nin & RMASK] = in[s];
		fe->nin++;

		/* --- resampler: emit every output whose base input has arrived --- */
		while (((fe->rn * UMTS_RESAMP_M) / UMTS_RESAMP_L) <= fe->nin - 1) {
			uint64_t p = fe->rn * UMTS_RESAMP_M;
			uint64_t base = p / UMTS_RESAMP_L;
			uint32_t ph = (uint32_t)(p % UMTS_RESAMP_L);
			fe->rn++;
			if (base + 1 < tpp) continue; /* priming */
			float ar = 0.0f, ai = 0.0f;
			for (uint32_t j = 0; j < tpp; j++) {
				float h = proto[ph + j * UMTS_RESAMP_L];
				const umts_cf *x = &fe->rin[(base - j) & RMASK];
				ar += h * x->re;
				ai += h * x->im;
			}
			/* feed this 7.68 Msps sample into the RRC stage */
			fe->mr[fe->mc & RMASK].re = ar;
			fe->mr[fe->mc & RMASK].im = ai;
			fe->mc++;

			/* --- RRC matched filter (valid conv) + decimate by 2 --- */
			while (fe->my + UMTS_RRC_NTAPS <= fe->mc) {
				float yr = 0.0f, yi = 0.0f;
				for (uint32_t k = 0; k < UMTS_RRC_NTAPS; k++) {
					float t = taps[k];
					const umts_cf *m = &fe->mr[(fe->my + k) & RMASK];
					yr += t * m->re;
					yi += t * m->im;
				}
				uint64_t idx = fe->my; /* 7.68 Msps output index */
				fe->my++;
				if ((idx & 1U) == fe->phase && *nout < out_cap) {
					out[*nout].re = yr;
					out[*nout].im = yi;
					(*nout)++;
					produced++;
				}
			}
		}
	}
	return produced;
}
