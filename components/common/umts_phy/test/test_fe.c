/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Host check: the streaming front end (umts_fe, fed in odd-sized blocks) must
 * produce the same chips as the one-shot resamp->RRC->decimate chain.
 * Build: cc -Iinclude -O2 test/test_fe.c umts_fe.c umts_resamp.c umts_rrc.c -o /tmp/tfe -lm */

#include <stdio.h>
#include <math.h>
#include "umts/umts_fe.h"
#include "umts/umts_resamp.h"
#include "umts/umts_rrc.h"

#define N 20000U
#define CAP 20000U
static umts_cf in[N], res[CAP], mf[CAP], ref[CAP], strm[CAP];

static unsigned rng = 99;
static int ir(int n){ rng=rng*1103515245u+12345u; return (int)((rng>>16)%(unsigned)n); }

int main(void)
{
	umts_resamp_init();
	umts_rrc_init();
	for (uint32_t i = 0; i < N; i++) { in[i].re = ir(2001)/1000.0f - 1.0f; in[i].im = ir(2001)/1000.0f - 1.0f; }

	int fails = 0;
	for (unsigned phase = 0; phase < 2; phase++) {
		/* one-shot reference */
		uint32_t nr = umts_resamp_run(in, N, res, CAP);
		uint32_t nm = umts_rrc_run(res, nr, mf, CAP);
		uint32_t nd = umts_decimate2(mf, nm, phase, ref, CAP);

		/* streaming, fed in varying small blocks */
		struct umts_fe fe;
		umts_fe_reset(&fe, phase);
		uint32_t ns = 0, i = 0;
		while (i < N) {
			uint32_t blk = 1 + (unsigned)ir(997);
			if (i + blk > N) blk = N - i;
			umts_fe_push(&fe, in + i, blk, strm, &ns, CAP);
			i += blk;
		}

		uint32_t ncmp = nd < ns ? nd : ns;
		double maxerr = 0;
		for (uint32_t k = 0; k < ncmp; k++) {
			double e = fabs(ref[k].re - strm[k].re) + fabs(ref[k].im - strm[k].im);
			if (e > maxerr) maxerr = e;
		}
		int ok = (ns == nd || (ns + 1 >= nd && ns <= nd + 1)) && maxerr < 1e-3;
		printf("phase %u: one-shot %u chips, streaming %u chips, max|diff|=%.2e  %s\n",
		       phase, nd, ns, maxerr, ok ? "OK" : "FAIL");
		if (!ok) fails++;
	}
	printf("\n%s\n", fails ? "FAILED" : "ALL PASS");
	return fails ? 1 : 0;
}
