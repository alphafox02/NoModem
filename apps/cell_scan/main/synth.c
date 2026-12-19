/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Test bursts for the selftest and the PC test: PSS and SSS of one cell (FDD, normal CP) in noise. */
#include <math.h>

#include "cell_search.h"

void cs_sss_values(int nid1, int nid2, int sf, int8_t d[62]);

void cs_synth_words(uint32_t *words, int n, int at, int pci, int sf, float cfo_hz, float amp, float noise,
		    uint32_t *seed)
{
	const int cp = 75, len = 1067, lead = 1067 + 75; /* 16 MS/s: CP 4.7 us, symbol 66.7 us */
	const float two_pi = 6.28318530718f, g = amp / sqrtf(62.0f);
	int8_t sss[62];
	float d[2][62][2], w[62][2], z[2][62][2];
	cs_sss_values(pci / 3, pci % 3, sf ? 1 : 0, sss);
	/* Tone i of symbol sym at sample k: d e^{j ph}, ph = 2 pi ((f_i + cfo) (k - at) + f_i (at - start)) / CS_RAW_HZ
	 * (start = at - sym * lead; the CP is the symbol's end). Linear in k: a phasor per tone, turned every sample. */
	for (int i = 0; i < 62; i++) {
		const float f = cs_tone_hz(i), step = two_pi * (f + cfo_hz) / CS_RAW_HZ;
		w[i][0] = cosf(step);
		w[i][1] = sinf(step);
		for (int sym = 0; sym < 2; sym++) {
			const float ph = two_pi * ((f + cfo_hz) * (float)(0 - at) + f * (float)(sym * lead)) / CS_RAW_HZ;
			d[sym][i][0] = sss[i];
			d[sym][i][1] = 0;
			if (sym == 0) cs_pss_value(pci % 3, i, &d[0][i][0], &d[0][i][1]);
			z[sym][i][0] = cosf(ph);
			z[sym][i][1] = sinf(ph);
		}
	}
	for (int k = 0; k < n; k++) {
		float re = noise * cs_gauss(seed), im = noise * cs_gauss(seed);
		for (int sym = 0; sym < 2; sym++) {
			const int start = at - sym * lead; /* sym 1: the SSS, the symbol before */
			const bool on = k >= start - cp && k < start + len;
			for (int i = 0; i < 62; i++) {
				const float c = z[sym][i][0], s = z[sym][i][1];
				if (on) {
					re += g * (d[sym][i][0] * c - d[sym][i][1] * s);
					im += g * (d[sym][i][0] * s + d[sym][i][1] * c);
				}
				z[sym][i][0] = c * w[i][0] - s * w[i][1];
				z[sym][i][1] = s * w[i][0] + c * w[i][1];
			}
		}
		const int qi = (int)lroundf(fmaxf(-512.0f, fminf(511.0f, re)));
		const int qq = (int)lroundf(fmaxf(-512.0f, fminf(511.0f, im)));
		words[k] = ((uint32_t)(qi & 0x3ff) << 10) | (uint32_t)(qq & 0x3ff);
	}
}
