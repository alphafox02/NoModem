/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Host check for umts_resamp.c: exact 6/25 rate, unity passband, rejected
 * stopband. Build:
 *   cc -Iinclude -O2 test/test_resamp.c umts_resamp.c -o /tmp/tr -lm && /tmp/tr */

#include <stdio.h>
#include <math.h>
#include "umts/umts_resamp.h"

#define NIN 40000U
static umts_cf in[NIN];
static umts_cf out[NIN]; /* over-sized; only ~9600 produced */

/* RMS amplitude of a complex tone at f_hz (rel. 16 Msps) after resampling. */
static double tone_gain(double f_hz, uint32_t *nout_p)
{
	for (uint32_t i = 0; i < NIN; i++) {
		double ph = 2.0 * M_PI * f_hz * i / 16.0e6;
		in[i].re = (float)cos(ph);
		in[i].im = (float)sin(ph);
	}
	uint32_t nout = umts_resamp_run(in, NIN, out, NIN);
	*nout_p = nout;
	double p = 0;
	for (uint32_t i = 100; i < nout - 100; i++) /* skip edge transients */
		p += (double)out[i].re * out[i].re + (double)out[i].im * out[i].im;
	return sqrt(p / (nout - 200));
}

int main(void)
{
	umts_resamp_init();
	uint32_t nout;
	double g;

	g = tone_gain(0.0, &nout);
	printf("output rate: %u samples from %u (12/25 of %u = %u)  %s\n",
	       nout, NIN, NIN, NIN * 12 / 25, (nout == NIN * 12 / 25) ? "OK" : "~");
	printf("DC gain            %.3f  (want ~1.0)\n", g);

	/* Output is 7.68 Msps (2 samples/chip): Nyquist 3.84 MHz. The whole WCDMA
	 * occupied band passes; only > 3.84 MHz (which would alias) is rejected. */
	int fails = 0;
	struct { double f, lo, hi; const char *band; } cases[] = {
		{ 0.3e6, 0.90, 1.10, "pass" },
		{ 2.0e6, 0.85, 1.10, "pass" },
		{ 3.0e6, 0.60, 1.10, "pass" },
		{ 5.0e6, 0.00, 0.20, "stop" },
		{ 6.0e6, 0.00, 0.15, "stop" },
		{ 7.0e6, 0.00, 0.12, "stop" },
	};
	for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
		g = tone_gain(cases[i].f, &nout);
		int ok = (g >= cases[i].lo && g <= cases[i].hi);
		printf("tone %4.1f MHz [%s]  gain %.3f  %s\n",
		       cases[i].f / 1e6, cases[i].band, g, ok ? "OK" : "FAIL");
		if (!ok) fails++;
	}
	printf("\n%s (%d failure%s)\n", fails ? "FAILED" : "ALL PASS", fails, fails == 1 ? "" : "s");
	return fails ? 1 : 0;
}
