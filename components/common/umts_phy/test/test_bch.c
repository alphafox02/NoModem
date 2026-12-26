/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Host round-trip for umts_bch: random 246-bit transport block -> full BCH TX
 * chain -> soft symbols + AWGN -> decode -> CRC must pass and the TB must match.
 * Build: cc -Iinclude -O2 test/test_bch.c umts_bch.c -lm -o /tmp/tbch && /tmp/tbch */

#include <stdio.h>
#include <math.h>
#include <string.h>
#include "umts/umts_bch.h"

static uint64_t s0 = 0xabcdef, s1 = 0x123456;
static double urand(void){ uint64_t x=s0,y=s1; s0=y; x^=x<<23; s1=x^y^(x>>17)^(y>>26); return ((s1+y)>>11)*(1.0/9007199254740992.0);}
static void gauss(float*a,float*b){ double u1=urand()+1e-12,u2=urand(),r=sqrt(-2*log(u1)); *a=(float)(r*cos(2*M_PI*u2)); *b=(float)(r*sin(2*M_PI*u2)); }

int main(void)
{
	printf("== BCH coding round-trip (246-bit TB, rate-1/2 K9, both interleavers, CRC16) ==\n");
	/* noiseless sanity first */
	{
		uint8_t tb[246], tb2[246], f0[270], f1[270];
		for (int i = 0; i < 246; i++) tb[i] = (uint8_t)(urand() < 0.5);
		float sf0[270], sf1[270];
		umts_bch_encode(tb, f0, f1);
		for (int i = 0; i < 270; i++) { sf0[i] = 1 - 2 * f0[i]; sf1[i] = 1 - 2 * f1[i]; }
		int ok = umts_bch_decode(sf0, sf1, tb2);
		printf("  noiseless: CRC %s, TB %s\n", ok ? "OK" : "FAIL",
		       (ok && !memcmp(tb, tb2, 246)) ? "matches" : "MISMATCH");
		if (!ok || memcmp(tb, tb2, sizeof tb)) return 1;
		/* alignment-agnostic path */
		int sw = -1; int ok2 = umts_bch_decode_either(sf1, sf0, tb2, &sw);
		printf("  decode_either(swapped input): CRC %s (swapped=%d), TB %s\n",
		       ok2 ? "OK" : "FAIL", sw, (ok2 && !memcmp(tb, tb2, 246)) ? "matches" : "MISMATCH");
		if (!ok2 || sw != 1 || memcmp(tb, tb2, sizeof tb)) return 1;
	}
	/* across Eb/N0 */
	for (double ebno = 5; ebno >= 0; ebno -= 1) {
		int pass = 0, exact = 0, trials = 200;
		double nstd = sqrt(1.0 / (2.0 * pow(10.0, ebno / 10.0) * 0.5)); /* rate 1/2 */
		for (int t = 0; t < trials; t++) {
			uint8_t tb[246], tb2[246], f0[270], f1[270];
			for (int i = 0; i < 246; i++) tb[i] = (uint8_t)(urand() < 0.5);
			umts_bch_encode(tb, f0, f1);
			float sf0[270], sf1[270];
			for (int i = 0; i < 270; i++) {
				float g1, g2; gauss(&g1, &g2);
				sf0[i] = (1 - 2 * f0[i]) + (float)nstd * g1;
				sf1[i] = (1 - 2 * f1[i]) + (float)nstd * g2;
			}
			uint8_t tb3[246];
			if (umts_bch_decode(sf0, sf1, tb3)) { pass++; if (!memcmp(tb, tb3, 246)) exact++; }
		}
		printf("  Eb/N0 %+2.0f dB: CRC pass %3d/%d, exact %3d/%d\n", ebno, pass, trials, exact, trials);
	}
	return 0;
}
