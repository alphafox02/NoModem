/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Host check for umts_sync.c: synthesize a P-SCH/S-SCH/CPICH field, add noise
 * and a carrier offset, and confirm slot sync, SSC recovery and scrambling-code
 * id across SNR. Build:
 *   cc -Iinclude -O2 -lm test/test_sync.c umts_sync.c umts_codes.c -o /tmp/ts && /tmp/ts */

#include <stdio.h>
#include <math.h>
#include "umts/umts_sync.h"

/* Small reproducible PRNG (xorshift128+) + Box-Muller, so the test is standalone. */
static uint64_t s0 = 0x123456789abcdefULL, s1 = 0xfedcba987654321ULL;
static double urand(void)
{
	uint64_t x = s0, y = s1;
	s0 = y;
	x ^= x << 23;
	s1 = x ^ y ^ (x >> 17) ^ (y >> 26);
	return ((s1 + y) >> 11) * (1.0 / 9007199254740992.0);
}
static void gauss(float *a, float *b)
{
	double u1 = urand() + 1e-12, u2 = urand();
	double r = sqrt(-2.0 * log(u1));
	*a = (float)(r * cos(2 * M_PI * u2));
	*b = (float)(r * sin(2 * M_PI * u2));
}
static int irand(int n) { return (int)(urand() * n); }

#define NSLOTS 15U
#define NSAMP  ((NSLOTS + 1U) * UMTS_CHIPS_PER_SLOT)
static umts_cf buf[NSAMP];

/* zsign table chooses an SSC per slot; here we inject a random sequence. */
static void build_frame(int off, float sig, float snr_db, int *true_seq)
{
	int8_t pre[256], pim[256], cre[256], cim[256];
	umts_psc(pre, pim);
	/* background: random QPSK chips (other physical channels) */
	for (uint32_t i = 0; i < NSAMP; i++) {
		buf[i].re = (irand(2) * 2 - 1);
		buf[i].im = (irand(2) * 2 - 1);
	}
	for (uint32_t s = 0; s < NSLOTS; s++) {
		true_seq[s] = irand(16);
		umts_ssc(true_seq[s], cre, cim);
		uint32_t p = off + s * UMTS_CHIPS_PER_SLOT;
		for (uint32_t i = 0; i < 256U; i++) { /* P-SCH + S-SCH in the first 256 chips */
			buf[p + i].re += sig * (pre[i] + cre[i]);
			buf[p + i].im += sig * (pim[i] + cim[i]);
		}
	}
	/* carrier offset ~1.5 kHz and AWGN at the requested SNR */
	double sp = 0;
	for (uint32_t i = 0; i < NSAMP; i++) sp += buf[i].re * buf[i].re + buf[i].im * buf[i].im;
	sp /= NSAMP;
	float nstd = (float)sqrt(sp / pow(10.0, snr_db / 10.0) / 2.0);
	for (uint32_t i = 0; i < NSAMP; i++) {
		double ph = 2 * M_PI * 1500.0 * i / UMTS_CHIP_RATE_HZ;
		float r = buf[i].re, m = buf[i].im;
		buf[i].re = (float)(r * cos(ph) - m * sin(ph));
		buf[i].im = (float)(r * sin(ph) + m * cos(ph));
		float g1, g2; gauss(&g1, &g2);
		buf[i].re += nstd * g1;
		buf[i].im += nstd * g2;
	}
}

int main(void)
{
	printf("== Stage 1: PSC slot sync ==\n");
	for (double snr = 3; snr >= -9; snr -= 3) {
		int hits = 0, trials = 20; double pr = 0;
		for (int t = 0; t < trials; t++) {
			int seq[15], off = irand(UMTS_CHIPS_PER_SLOT);
			build_frame(off, 0.5f, snr, seq);
			uint32_t ss; float ratio;
			umts_psc_slot_sync(buf, NSAMP, NSLOTS, &ss, &ratio);
			if ((int)ss == off) hits++;
			pr += ratio;
		}
		printf("  SNR %+3.0f dB: slot start %2d/%d exact, mean peak/mean=%.2f\n",
		       snr, hits, trials, pr / trials);
	}

	printf("\n== Stage 2: per-slot SSC id (slot sync assumed) ==\n");
	for (double snr = 3; snr >= -6; snr -= 3) {
		int correct = 0, total = 0;
		for (int t = 0; t < 20; t++) {
			int seq[15], est[15], off = irand(UMTS_CHIPS_PER_SLOT);
			build_frame(off, 0.5f, snr, seq);
			umts_ssc_detect(buf + off, 15, est);
			for (int s = 0; s < 15; s++) { total++; if (est[s] == seq[s]) correct++; }
		}
		printf("  SNR %+3.0f dB: SSC id %4.1f%%\n", snr, 100.0 * correct / total);
	}

	printf("\n== Stage 3: CPICH scrambling-code id (group known, 1-slot corr) ==\n");
	for (double snr = 3; snr >= -9; snr -= 3) {
		int hits = 0, trials = 40;
		int8_t cre[UMTS_CHIPS_PER_SLOT], cim[UMTS_CHIPS_PER_SLOT];
		for (int t = 0; t < trials; t++) {
			unsigned group = 11, truek = irand(8);
			uint32_t nchip = UMTS_CHIPS_PER_SLOT;
			umts_dl_scramble(16U * (8U * group + truek), nchip, cre, cim);
			double sp = 2.0; float nstd = (float)sqrt(sp / pow(10.0, snr / 10.0) / 2.0);
			for (uint32_t i = 0; i < nchip; i++) {
				float g1, g2; gauss(&g1, &g2);
				buf[i].re = cre[i] + nstd * g1;
				buf[i].im = cim[i] + nstd * g2;
			}
			if (umts_cpich_id(buf, group, nchip) == (int)truek) hits++;
		}
		printf("  SNR %+3.0f dB: %2d/%d correct\n", snr, hits, trials);
	}
	return 0;
}
