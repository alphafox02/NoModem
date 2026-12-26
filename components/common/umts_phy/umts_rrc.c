/* SPDX-License-Identifier: GPL-3.0-or-later */
/* RRC matched filter + decimate. See umts_rrc.h. */

#include "umts/umts_rrc.h"

#include <math.h>

static float taps[UMTS_RRC_NTAPS];

void umts_rrc_init(void)
{
	const double a = UMTS_RRC_ALPHA;
	const int c = (int)(UMTS_RRC_NTAPS - 1) / 2;
	double energy = 0.0;
	for (int n = 0; n < (int)UMTS_RRC_NTAPS; n++) {
		double tau = (double)(n - c) / UMTS_RRC_NOS; /* time in chips */
		double h;
		if (fabs(tau) < 1e-9) {
			h = 1.0 - a + 4.0 * a / M_PI;
		} else if (fabs(fabs(tau) - 1.0 / (4.0 * a)) < 1e-6) {
			h = (a / sqrt(2.0)) * ((1.0 + 2.0 / M_PI) * sin(M_PI / (4.0 * a)) +
					       (1.0 - 2.0 / M_PI) * cos(M_PI / (4.0 * a)));
		} else {
			double num = sin(M_PI * tau * (1.0 - a)) +
				     4.0 * a * tau * cos(M_PI * tau * (1.0 + a));
			double den = M_PI * tau * (1.0 - (4.0 * a * tau) * (4.0 * a * tau));
			h = num / den;
		}
		taps[n] = (float)h;
		energy += h * h;
	}
	double g = 1.0 / sqrt(energy); /* unit energy -> matched-filter cascade is a clean RC */
	for (int n = 0; n < (int)UMTS_RRC_NTAPS; n++) taps[n] *= (float)g;
}

uint32_t umts_rrc_run(const umts_cf *in, uint32_t nin, umts_cf *out, uint32_t out_cap)
{
	if (nin < UMTS_RRC_NTAPS) return 0;
	uint32_t nout = nin - UMTS_RRC_NTAPS + 1;
	if (nout > out_cap) nout = out_cap;
	for (uint32_t i = 0; i < nout; i++) {
		float ar = 0.0f, ai = 0.0f;
		for (uint32_t k = 0; k < UMTS_RRC_NTAPS; k++) {
			float h = taps[k];
			ar += h * in[i + k].re;
			ai += h * in[i + k].im;
		}
		out[i].re = ar;
		out[i].im = ai;
	}
	return nout;
}

uint32_t umts_decimate2(const umts_cf *in, uint32_t nin, unsigned int phase,
			umts_cf *out, uint32_t out_cap)
{
	uint32_t nout = 0;
	for (uint32_t i = phase; i < nin && nout < out_cap; i += 2U)
		out[nout++] = in[i];
	return nout;
}

const float *umts_rrc_taps(void) { return taps; }
