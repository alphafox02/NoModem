/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Host check: umts_cpich_seg_id picks the right primary scrambling code (0..7)
 * within a group, through a large carrier offset. Build:
 *   cc -Iinclude -O2 test/test_cpich.c umts_sync.c umts_codes.c -lm -o /tmp/tc && /tmp/tc */

#include <stdio.h>
#include <math.h>
#include "umts/umts_sync.h"
#include "umts/umts_codes.h"

static uint64_t s0 = 0x51ab, s1 = 0xf00d;
static double urand(void){ uint64_t x=s0,y=s1; s0=y; x^=x<<23; s1=x^y^(x>>17)^(y>>26); return ((s1+y)>>11)*(1.0/9007199254740992.0);}
static void gauss(float*a,float*b){ double u1=urand()+1e-12,u2=urand(),r=sqrt(-2*log(u1)); *a=(float)(r*cos(2*M_PI*u2)); *b=(float)(r*sin(2*M_PI*u2)); }
static int irand(int n){ return (int)(urand()*n); }

#define NCHIP UMTS_CHIPS_PER_SLOT
static umts_cf x[NCHIP];
static int8_t sre[NCHIP], sim[NCHIP], ar[NCHIP], ai[NCHIP];

int main(void)
{
	printf("== CPICH scrambling-code id, 25 kHz CFO, 1-slot corr ==\n");
	for (double snr = 3; snr >= -9; snr -= 3) {
		int hits = 0, trials = 40; double csum = 0;
		for (int t = 0; t < trials; t++) {
			unsigned group = (unsigned)irand(64), truek = (unsigned)irand(8);
			umts_dl_scramble(16U*(8U*group+truek), NCHIP, sre, sim); /* CPICH = scr * (1+j) */
			double nstd = sqrt(2.0 / pow(10.0, snr/10.0) / 2.0);
			for (uint32_t i = 0; i < NCHIP; i++) {
				double ph = 2*M_PI*25000.0*i/UMTS_CHIP_RATE_HZ;
				float sr = sre[i], si = sim[i]; /* (1+j)-type chip already in re/im */
				float g1,g2; gauss(&g1,&g2);
				x[i].re = (float)(sr*cos(ph) - si*sin(ph)) + (float)(nstd*g1);
				x[i].im = (float)(sr*sin(ph) + si*cos(ph)) + (float)(nstd*g2);
			}
			float conf;
			int k = umts_cpich_seg_id(x, group, NCHIP, ar, ai, &conf);
			if (k == (int)truek) hits++;
			csum += conf;
		}
		printf("  SNR %+3.0f dB: %2d/%d correct (avg confidence %.2f)\n", snr, hits, trials, csum/trials);
	}
	return 0;
}
