/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Host check for umts_frame.c: reassemble the 15-slot S-SCH from many short,
 * gappy, differently-phased spans (as the on-chip multi-span capture will feed
 * it) and recover the code group. Build:
 *   cc -Iinclude -O2 test/test_frame.c umts_frame.c umts_ssc_table.c umts_codes.c -o /tmp/tf -lm */

#include <stdio.h>
#include <math.h>
#include "umts/umts_frame.h"
#include "umts/umts_sync.h"
#include "umts/umts_codes.h"

static uint64_t s0 = 0x1b2c3d4e5f, s1 = 0x6a7b8c9d0e;
static double urand(void){ uint64_t x=s0,y=s1; s0=y; x^=x<<23; s1=x^y^(x>>17)^(y>>26); return ((s1+y)>>11)*(1.0/9007199254740992.0);}
static void gauss(float*a,float*b){ double u1=urand()+1e-12,u2=urand(),r=sqrt(-2*log(u1)); *a=(float)(r*cos(2*M_PI*u2)); *b=(float)(r*sin(2*M_PI*u2)); }
static int irand(int n){ return (int)(urand()*n); }

#define SPAN_CHIPS (5U * UMTS_CHIPS_PER_SLOT)   /* ~5 slots per span */
static umts_cf chips[SPAN_CHIPS];

/* one trial: pick a group, stream spans from the "cell" timeline until all 15
 * frame-slot bins are covered, resolve + match. Returns 1 if the group matched. */
static int trial(unsigned g_true, double snr_db, int *nsp_out, int *hits_out)
{
	const uint8_t (*tbl)[15] = umts_ssc_table();
	int8_t pre[256], pim[256], cre[256], cim[256];
	umts_psc(pre, pim);

	struct umts_ssc_acc acc;
	umts_ssc_acc_reset(&acc);

	int64_t base = 1000000000LL + irand(100000); /* arbitrary absolute start */
	float nstd = (float)sqrt(2.0 / pow(10.0, snr_db / 10.0) / 2.0);
	int nsp = 0;
	while (umts_ssc_acc_bins(&acc) < (int)UMTS_SLOTS_PER_FRAME && nsp < 400) {
		int64_t base_i = base + (int64_t)nsp * 9931; /* gappy, phase-walking */
		uint32_t slot_phase = (uint32_t)((UMTS_CHIPS_PER_SLOT - (base_i % UMTS_CHIPS_PER_SLOT))
						 % UMTS_CHIPS_PER_SLOT);
		for (uint32_t j = 0; j < SPAN_CHIPS; j++) { chips[j].re = irand(2)*2-1; chips[j].im = irand(2)*2-1; }
		for (uint32_t s = 0;; s++) {
			uint32_t off = slot_phase + s * UMTS_CHIPS_PER_SLOT;
			if (off + 256U > SPAN_CHIPS) break;
			int64_t abs_slot = (base_i + off) / UMTS_CHIPS_PER_SLOT;
			unsigned f = (unsigned)(((abs_slot % UMTS_SLOTS_PER_FRAME) + UMTS_SLOTS_PER_FRAME) % UMTS_SLOTS_PER_FRAME);
			int ssc = tbl[g_true][f] - 1; /* 0-based */
			umts_ssc(ssc, cre, cim);
			for (uint32_t i = 0; i < 256U; i++) {
				chips[off+i].re += 0.5f*(pre[i]+cre[i]);
				chips[off+i].im += 0.5f*(pim[i]+cim[i]);
			}
		}
		/* a large carrier offset (25 kHz) + random start phase: a plain coherent
		 * SSC correlation would be destroyed, but the PSC-pilot derotation tracks
		 * it. The phase references absolute chip index so it is continuous across
		 * the gappy spans, as on the real cell. */
		double cfo_start = 2 * M_PI * 25000.0 * (double)base_i / UMTS_CHIP_RATE_HZ;
		for (uint32_t j = 0; j < SPAN_CHIPS; j++) {
			double ph = cfo_start + 2 * M_PI * 25000.0 * j / UMTS_CHIP_RATE_HZ;
			float r = chips[j].re, m = chips[j].im;
			chips[j].re = (float)(r * cos(ph) - m * sin(ph));
			chips[j].im = (float)(r * sin(ph) + m * cos(ph));
			float g1,g2; gauss(&g1,&g2);
			chips[j].re += nstd*g1; chips[j].im += nstd*g2;
		}
		umts_ssc_acc_add(&acc, chips, SPAN_CHIPS, base_i, slot_phase);
		nsp++;
	}
	int seq[UMTS_SLOTS_PER_FRAME];
	int mincount = umts_ssc_acc_resolve(&acc, seq);
	unsigned grp, fs;
	int hits = umts_ssc_match_group(seq, &grp, &fs);
	if (nsp_out) *nsp_out = nsp;
	if (hits_out) *hits_out = hits;
	(void)mincount;
	return grp == g_true && hits >= 13;
}

int main(void)
{
	for (double snr = 3; snr >= -6; snr -= 3) {
		int ok = 0, trials = 64, nsp_sum = 0, hit_sum = 0;
		for (int t = 0; t < trials; t++) {
			int nsp, hits;
			ok += trial((unsigned)t % 64, snr, &nsp, &hits);
			nsp_sum += nsp; hit_sum += hits;
		}
		printf("SNR %+3.0f dB: group recovered %2d/%d  (avg %d spans, avg %d/15 SSC match)\n",
		       snr, ok, trials, nsp_sum/trials, hit_sum/trials);
	}
	/* pass if the clean cases all recover */
	int ok3 = 0; for (int t = 0; t < 64; t++) ok3 += trial((unsigned)t, 3.0, NULL, NULL);
	printf("\n%s\n", ok3 == 64 ? "ALL PASS" : "FAILED");
	return ok3 == 64 ? 0 : 1;
}
