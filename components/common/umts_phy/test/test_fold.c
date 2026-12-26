/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Host check: the streaming folded PSC correlator (umts_psc_fold_*) must find
 * the same slot boundary as the batch umts_psc_slot_sync over the same samples,
 * when fed in arbitrary block sizes. Build:
 *   cc -Iinclude -O2 test/test_fold.c umts_sync.c umts_codes.c -lm -o /tmp/tfold && /tmp/tfold */

#include <stdio.h>
#include <math.h>
#include <stdlib.h>
#include "umts/umts_sync.h"

static uint64_t s0 = 0x9e3779b97f4a7c15ULL, s1 = 0xbf58476d1ce4e5b9ULL;
static double urand(void)
{
	uint64_t x = s0, y = s1;
	s0 = y; x ^= x << 23; s1 = x ^ y ^ (x >> 17) ^ (y >> 26);
	return ((s1 + y) >> 11) * (1.0 / 9007199254740992.0);
}
static void gauss(float *a, float *b)
{
	double u1 = urand() + 1e-12, u2 = urand(), r = sqrt(-2.0 * log(u1));
	*a = (float)(r * cos(2 * M_PI * u2)); *b = (float)(r * sin(2 * M_PI * u2));
}
static int irand(int n) { return (int)(urand() * n); }

/* ~2.1 slots, like the on-hardware span */
#define NSLOTS 2U
#define NSAMP  ((NSLOTS + 1U) * UMTS_CHIPS_PER_SLOT)
static umts_cf buf[NSAMP];

static double g_cfo_hz = 1500.0;
static void build(int off, float sig, float snr_db)
{
	int8_t pre[256], pim[256];
	umts_psc(pre, pim);
	for (uint32_t i = 0; i < NSAMP; i++) { buf[i].re = irand(2) * 2 - 1; buf[i].im = irand(2) * 2 - 1; }
	for (uint32_t s = 0; s * UMTS_CHIPS_PER_SLOT + off + 256U <= NSAMP; s++) {
		uint32_t p = off + s * UMTS_CHIPS_PER_SLOT;
		for (uint32_t i = 0; i < 256U; i++) { buf[p + i].re += sig * pre[i]; buf[p + i].im += sig * pim[i]; }
	}
	double sp = 0; for (uint32_t i = 0; i < NSAMP; i++) sp += buf[i].re * buf[i].re + buf[i].im * buf[i].im;
	sp /= NSAMP; float nstd = (float)sqrt(sp / pow(10.0, snr_db / 10.0) / 2.0);
	for (uint32_t i = 0; i < NSAMP; i++) {
		double ph = 2 * M_PI * g_cfo_hz * i / UMTS_CHIP_RATE_HZ;
		float r = buf[i].re, m = buf[i].im;
		buf[i].re = (float)(r * cos(ph) - m * sin(ph)); buf[i].im = (float)(r * sin(ph) + m * cos(ph));
		float g1, g2; gauss(&g1, &g2); buf[i].re += nstd * g1; buf[i].im += nstd * g2;
	}
}

int main(void)
{
	/* Partial-coherent detector must survive a large carrier offset: a full
	 * 256-chip coherent correlation dies by ~15 kHz; the S31 crystal error at
	 * 2.1 GHz can be tens of kHz. Prove it still locks at 25 kHz. */
	const double cfos[] = {1500.0, 25000.0};
	for (unsigned ci = 0; ci < 2; ci++) {
	g_cfo_hz = cfos[ci];
	printf("== streaming fold vs batch slot sync, CFO %.0f Hz (2.1-slot span, random blocks) ==\n", g_cfo_hz);
	for (double snr = 6; snr >= -9; snr -= 3) {
		int agree = 0, batch_ok = 0, fold_ok = 0, trials = 40;
		double prb = 0, prf = 0;
		for (int t = 0; t < trials; t++) {
			int off = irand(UMTS_CHIPS_PER_SLOT);
			build(off, 0.5f, snr);

			uint32_t ssb; float rb;
			umts_psc_slot_sync(buf, NSAMP, NSLOTS, &ssb, &rb);

			struct umts_psc_fold f;
			umts_psc_fold_reset(&f);
			for (uint32_t o = 0; o < NSAMP; ) {
				uint32_t blk = 1 + (uint32_t)irand(777);
				if (o + blk > NSAMP) blk = NSAMP - o;
				umts_psc_fold_push(&f, buf + o, blk);
				o += blk;
			}
			uint32_t ssf; float rf;
			umts_psc_fold_result(&f, &ssf, &rf);

			if (ssb == ssf) agree++;
			if ((int)ssb == off) batch_ok++;
			if ((int)ssf == off) fold_ok++;
			prb += rb; prf += rf;
		}
		printf("  SNR %+3.0f dB: agree %2d/%d | batch exact %2d/%d (pr %.2f) | fold exact %2d/%d (pr %.2f)\n",
		       snr, agree, trials, batch_ok, trials, prb / trials, fold_ok, trials, prf / trials);
	}
	}
	return 0;
}
