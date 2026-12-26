/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Host check for umts_codes.c against the validated Python reference values.
 * Build:  cc -I../include -O2 test_codes.c ../umts_codes.c -o test_codes && ./test_codes */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "umts/umts_codes.h"

static int fails;

static void expect(const char *what, long got, long want)
{
	int ok = (got == want);
	printf("  %-28s got %-6ld want %-6ld  %s\n", what, got, want, ok ? "OK" : "FAIL");
	if (!ok) fails++;
}

static void sum8(const int8_t *re, const int8_t *im, char *out)
{
	char *p = out;
	for (int i = 0; i < 8; i++) p += sprintf(p, "%+d%+dj ", re[i], im[i]);
}

int main(void)
{
	int8_t re[UMTS_CHIPS_PER_FRAME], im[UMTS_CHIPS_PER_FRAME];
	char buf[128];
	long sr, si;

	puts("PSC:");
	umts_psc(re, im);
	sum8(re, im, buf); printf("  first8: %s\n", buf);
	sr = si = 0; for (int i = 0; i < 256; i++) { sr += re[i]; si += im[i]; }
	expect("PSC sum re", sr, 16); expect("PSC sum im", si, 16);

	puts("SSC_1 (k=0):");
	umts_ssc(0, re, im);
	sum8(re, im, buf); printf("  first8: %s\n", buf);
	sr = si = 0; for (int i = 0; i < 256; i++) { sr += re[i]; si += im[i]; }
	expect("SSC_1 sum re", sr, -8); expect("SSC_1 sum im", si, -8);

	/* SSC orthogonality: every pair must be exactly 0 (Hadamard), auto = 512. */
	puts("SSC orthogonality:");
	static int8_t sre[16][256], sim[16][256];
	for (int k = 0; k < 16; k++) umts_ssc(k, sre[k], sim[k]);
	long maxcross = 0, autoc = 0;
	for (int a = 0; a < 16; a++)
		for (int b = 0; b < 16; b++) {
			long dot = 0; /* |<Ca,Cb>| real part of conj(Ca).Cb; codes are (re+j im), re==im */
			for (int i = 0; i < 256; i++)
				dot += (long)sre[a][i] * sre[b][i] + (long)sim[a][i] * sim[b][i];
			if (a == b) autoc = dot;
			else if (labs(dot) > maxcross) maxcross = labs(dot);
		}
	expect("SSC auto-corr", autoc, 512);
	expect("SSC max cross-corr", maxcross, 0);

	puts("DL scrambling code 0:");
	umts_dl_scramble(0, UMTS_CHIPS_PER_FRAME, re, im);
	sum8(re, im, buf); printf("  first8: %s\n", buf);
	expect("SCR_0[0] re", re[0], 1); expect("SCR_0[0] im", im[0], 1);
	sr = si = 0; for (int i = 0; i < UMTS_CHIPS_PER_FRAME; i++) { sr += re[i]; si += im[i]; }
	expect("SCR_0 sum re", sr, -92); expect("SCR_0 sum im", si, 150);

	puts("DL scrambling code 2048 (n=16*128):");
	umts_dl_scramble(2048, 8, re, im);
	sum8(re, im, buf); printf("  first8: %s\n", buf);
	/* expected: -1+1j +1+1j +1+1j -1-1j +1-1j +1+1j +1-1j -1+1j */
	static const int8_t ex_re[8] = {-1, 1, 1, -1, 1, 1, 1, -1};
	static const int8_t ex_im[8] = {1, 1, 1, -1, -1, 1, -1, 1};
	int ok = !memcmp(re, ex_re, 8) && !memcmp(im, ex_im, 8);
	printf("  SCR_2048 first8 match %s\n", ok ? "OK" : "FAIL");
	if (!ok) fails++;

	printf("\n%s (%d failure%s)\n", fails ? "FAILED" : "ALL PASS", fails, fails == 1 ? "" : "s");
	return fails ? 1 : 0;
}
