/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Host check for umts_rrc.c: (1) the RRC cascade is zero-ISI at chip spacing,
 * (2) a full TX-RRC -> AWGN -> RX-RRC -> decimate -> slot-sync chain locks.
 * Build: cc -Iinclude -O2 test/test_rrc.c umts_rrc.c umts_sync.c umts_codes.c -o /tmp/trc -lm */

#include <stdio.h>
#include <math.h>
#include "umts/umts_rrc.h"
#include "umts/umts_sync.h"

/* taps are file-static in umts_rrc.c; recompute the cascade from the public
 * behaviour by pushing a unit impulse through umts_rrc_run twice. */
static uint64_t s0 = 0xabcdef123ULL, s1 = 0x9876543210ULL;
static double urand(void){ uint64_t x=s0,y=s1; s0=y; x^=x<<23; s1=x^y^(x>>17)^(y>>26); return ((s1+y)>>11)*(1.0/9007199254740992.0);}
static void gauss(float*a,float*b){ double u1=urand()+1e-12,u2=urand(),r=sqrt(-2*log(u1)); *a=(float)(r*cos(2*M_PI*u2)); *b=(float)(r*sin(2*M_PI*u2)); }
static int irand(int n){ return (int)(urand()*n); }

#define NCH (17U*2560U)
static umts_cf ref[NCH], up[2U*NCH], tx[2U*NCH], rx[2U*NCH], dec[NCH];

int main(void)
{
	umts_rrc_init();
	int fails = 0;

	/* (1) zero-ISI: impulse -> RRC -> RRC = raised cosine; sample at chip offsets. */
	static umts_cf imp[UMTS_RRC_NTAPS * 4], a[UMTS_RRC_NTAPS * 4], rc[UMTS_RRC_NTAPS * 4];
	uint32_t ni = UMTS_RRC_NTAPS * 4;
	for (uint32_t i = 0; i < ni; i++) { imp[i].re = 0; imp[i].im = 0; }
	imp[ni / 2].re = 1.0f;
	uint32_t na = umts_rrc_run(imp, ni, a, ni);
	uint32_t nrc = umts_rrc_run(a, na, rc, ni);
	/* find peak */
	uint32_t pk = 0; float pv = -1;
	for (uint32_t i = 0; i < nrc; i++) if (rc[i].re > pv) { pv = rc[i].re; pk = i; }
	printf("== RRC cascade (raised cosine) ==\n  peak=%.4f at %u\n", pv, pk);
	for (int ch = 1; ch <= 3; ch++) {
		float l = rc[pk - ch * UMTS_RRC_NOS].re / pv;
		float r = rc[pk + ch * UMTS_RRC_NOS].re / pv;
		int ok = (fabsf(l) < 0.02f && fabsf(r) < 0.02f);
		printf("  ISI at +-%d chip: %+.4f / %+.4f  %s\n", ch, l, r, ok ? "OK" : "FAIL");
		if (!ok) fails++;
	}

	/* (2) end-to-end: chip-rate sync frame -> zero-stuff 2x -> TX RRC -> AWGN ->
	 * RX RRC -> best-phase decimate -> slot sync. */
	printf("\n== full front-end chain -> slot sync ==\n");
	int8_t pre[256], pim[256], cre[256], cim[256];
	umts_psc(pre, pim);
	for (double snr = 6; snr >= -6; snr -= 3) {
		int off = irand(UMTS_CHIPS_PER_SLOT);
		for (uint32_t i = 0; i < NCH; i++) { ref[i].re = irand(2)*2-1; ref[i].im = irand(2)*2-1; }
		for (uint32_t s = 0; s < 15U; s++) {
			umts_ssc(irand(16), cre, cim);
			uint32_t p = off + s * UMTS_CHIPS_PER_SLOT;
			for (uint32_t i = 0; i < 256U && p + i < NCH; i++) {
				ref[p+i].re += 0.5f*(pre[i]+cre[i]);
				ref[p+i].im += 0.5f*(pim[i]+cim[i]);
			}
		}
		for (uint32_t j = 0; j < NCH; j++) { up[2*j]=ref[j]; up[2*j+1].re=0; up[2*j+1].im=0; }
		uint32_t ntx = umts_rrc_run(up, 2*NCH, tx, 2*NCH);
		double sp=0; for (uint32_t i=0;i<ntx;i++) sp+=tx[i].re*tx[i].re+tx[i].im*tx[i].im; sp/=ntx;
		float nstd=(float)sqrt(sp/pow(10.0,snr/10.0)/2.0);
		for (uint32_t i=0;i<ntx;i++){ float g1,g2; gauss(&g1,&g2); tx[i].re+=nstd*g1; tx[i].im+=nstd*g2; }
		uint32_t nrx2 = umts_rrc_run(tx, ntx, rx, 2*NCH);
		float best_ratio = -1; uint32_t best_ss = 0; unsigned best_ph = 0;
		for (unsigned ph = 0; ph < 2; ph++) {
			uint32_t nd = umts_decimate2(rx, nrx2, ph, dec, NCH);
			uint32_t ss; float ratio;
			if (umts_psc_slot_sync(dec, nd, 15, &ss, &ratio) == 0 && ratio > best_ratio) {
				best_ratio = ratio; best_ss = ss; best_ph = ph;
			}
		}
		int locked = best_ratio > 2.5f;
		printf("  SNR %+3.0f dB: locked phase %u, slot_start=%u, peak/mean=%.2f  %s\n",
		       snr, best_ph, best_ss, best_ratio, locked ? "OK" : "FAIL");
		if (!locked) fails++;
	}

	printf("\n%s (%d failure%s)\n", fails ? "FAILED" : "ALL PASS", fails, fails == 1 ? "" : "s");
	return fails ? 1 : 0;
}
