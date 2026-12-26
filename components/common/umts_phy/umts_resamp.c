/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Exact rational 12/25 polyphase resampler, 16 Msps -> 7.68 Msps. See header. */

#include "umts/umts_resamp.h"

#include <math.h>

static float proto[UMTS_RESAMP_PROTO_LEN];

void umts_resamp_init(void)
{
	/* Windowed-sinc low-pass at the upsampled (16*12 = 192 MHz) rate. Cutoff =
	 * half the 7.68 MHz output rate = 3.84 MHz -> fc = 3.84/192 = 0.02. Hamming
	 * window. Normalised so the passband gain after downsampling is unity. */
	const double fc = 3.84 / 192.0;
	const double c = (UMTS_RESAMP_PROTO_LEN - 1) / 2.0;
	double sum = 0.0;
	for (unsigned int i = 0; i < UMTS_RESAMP_PROTO_LEN; i++) {
		double t = i - c;
		double s = (fabs(t) < 1e-9) ? 2.0 * fc : sin(2.0 * M_PI * fc * t) / (M_PI * t);
		double w = 0.54 - 0.46 * cos(2.0 * M_PI * i / (UMTS_RESAMP_PROTO_LEN - 1));
		proto[i] = (float)(s * w);
		sum += proto[i];
	}
	/* Scale so each L-spaced polyphase branch sums to 1 (DC gain = 1 per output). */
	float g = (float)(UMTS_RESAMP_L / sum);
	for (unsigned int i = 0; i < UMTS_RESAMP_PROTO_LEN; i++) proto[i] *= g;
}

uint32_t umts_resamp_run(const umts_cf *in, uint32_t nin, umts_cf *out, uint32_t out_cap)
{
	const uint32_t tpp = UMTS_RESAMP_TAPS_PER_PHASE;
	uint32_t nout = 0;
	/* Output n sits at upsampled position p = n*M; input_base = p/L, phase = p%L.
	 * y[n] = sum_j proto[phase + j*L] * in[input_base - j], j = 0..tpp-1. */
	for (uint32_t n = 0; nout < out_cap; n++) {
		uint32_t p = n * UMTS_RESAMP_M;
		uint32_t base = p / UMTS_RESAMP_L;
		uint32_t phase = p % UMTS_RESAMP_L;
		if (base + 1U < tpp) continue;        /* priming the history */
		if (base >= nin) break;               /* out of input */
		float ar = 0.0f, ai = 0.0f;
		for (uint32_t j = 0; j < tpp; j++) {
			float h = proto[phase + j * UMTS_RESAMP_L];
			const umts_cf *s = &in[base - j];
			ar += h * s->re;
			ai += h * s->im;
		}
		out[nout].re = ar;
		out[nout].im = ai;
		nout++;
	}
	return nout;
}

const float *umts_resamp_proto(void) { return proto; }
