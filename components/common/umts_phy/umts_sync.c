/* SPDX-License-Identifier: GPL-3.0-or-later */
/* WCDMA cell-search correlators. See umts_sync.h. Ported from the host
 * prototypes (psc_sync / ssc_detect / scrambling_id), which validated the
 * algorithm: P-SCH 0-chip slot sync to -9 dB, SSC id 100% to -6 dB, CPICH
 * scrambling-code id 50/50 to -9 dB over one slot. */

#include "umts/umts_sync.h"

#include <math.h>
#include <stddef.h>

/* |<ref, x>| over n chips, ref a {-1,+1} QPSK code (re==im per chip for the
 * sync codes, independent per chip for the scrambling codes): correlation uses
 * conj(ref).x = (rre*xre + rim*xim) + j(rre*xim - rim*xre). */
static float corr_abs(const int8_t *rre, const int8_t *rim, const umts_cf *x, uint32_t n)
{
	float ar = 0.0f, ai = 0.0f;
	for (uint32_t i = 0; i < n; i++) {
		float xr = x[i].re, xi = x[i].im;
		ar += (float)rre[i] * xr + (float)rim[i] * xi;
		ai += (float)rre[i] * xi - (float)rim[i] * xr;
	}
	return sqrtf(ar * ar + ai * ai);
}

/* Partial-coherent PSC magnitude over UMTS_SYNC_CHIPS (256) chips: correlate in
 * UMTS_PSC_SEG-chip segments and sum the segment magnitudes. A full 256-chip
 * coherent correlation (66.7 us) is nulled by a carrier offset of ~15 kHz, which
 * the S31's crystal error alone can exceed at 2.1 GHz; 16-chip segments (4.2 us)
 * push the first null past 200 kHz, trading a little SNR for CFO tolerance. */
#define UMTS_PSC_SEG 16U
static float psc_seg_mag(const int8_t *pre, const int8_t *pim, const umts_cf *x)
{
	float total = 0.0f;
	for (uint32_t seg = 0; seg < UMTS_SYNC_CHIPS / UMTS_PSC_SEG; seg++) {
		float ar = 0.0f, ai = 0.0f;
		for (uint32_t j = 0; j < UMTS_PSC_SEG; j++) {
			uint32_t t = seg * UMTS_PSC_SEG + j;
			float xr = x[t].re, xi = x[t].im;
			ar += (float)pre[t] * xr + (float)pim[t] * xi;
			ai += (float)pre[t] * xi - (float)pim[t] * xr;
		}
		total += sqrtf(ar * ar + ai * ai);
	}
	return total;
}

int umts_psc_slot_sync(const umts_cf *x, uint32_t nsamp, uint32_t nslots,
		       uint32_t *slot_start, float *peak_ratio)
{
	if (nsamp < (uint64_t)nslots * UMTS_CHIPS_PER_SLOT + UMTS_SYNC_CHIPS)
		return -1;

	int8_t pre[UMTS_SYNC_CHIPS], pim[UMTS_SYNC_CHIPS];
	umts_psc(pre, pim);

	/* Fold the PSC matched filter over nslots: acc[m] sums |corr| at every
	 * slot-aligned offset m. The slot boundary is the strongest offset. */
	float best = -1.0f, mean = 0.0f;
	uint32_t best_m = 0;
	for (uint32_t m = 0; m < UMTS_CHIPS_PER_SLOT; m++) {
		float acc = 0.0f;
		for (uint32_t s = 0; s < nslots; s++) {
			uint32_t j = m + s * UMTS_CHIPS_PER_SLOT;
			acc += psc_seg_mag(pre, pim, x + j);
		}
		mean += acc;
		if (acc > best) { best = acc; best_m = m; }
	}
	mean /= (float)UMTS_CHIPS_PER_SLOT;

	*slot_start = best_m;
	if (peak_ratio) *peak_ratio = (mean > 0.0f) ? best / mean : 0.0f;
	return 0;
}

void umts_psc_fold_reset(struct umts_psc_fold *f)
{
	umts_psc(f->pre, f->pim);
	f->count = 0;
	for (uint32_t i = 0; i < UMTS_CHIPS_PER_SLOT; i++) f->bins[i] = 0.0f;
}

void umts_psc_fold_push(struct umts_psc_fold *f, const umts_cf *x, uint32_t n)
{
	for (uint32_t i = 0; i < n; i++) {
		f->win[f->count % UMTS_SYNC_CHIPS] = x[i];
		f->count++;
		if (f->count < UMTS_SYNC_CHIPS) continue;
		/* Linearize the window covering [count-256, count-1] (oldest sample sits
		 * at ring index count%256) into chip order, then take the partial-coherent
		 * PSC magnitude. The two-run copy keeps the modulo out of the hot loop. */
		const uint64_t start = f->count - UMTS_SYNC_CHIPS;
		const uint32_t base = (uint32_t)(f->count % UMTS_SYNC_CHIPS);
		umts_cf lin[UMTS_SYNC_CHIPS];
		uint32_t t = 0;
		for (uint32_t idx = base; idx < UMTS_SYNC_CHIPS; idx++) lin[t++] = f->win[idx];
		for (uint32_t idx = 0; idx < base; idx++) lin[t++] = f->win[idx];
		f->bins[start % UMTS_CHIPS_PER_SLOT] += psc_seg_mag(f->pre, f->pim, lin);
	}
}

int umts_psc_fold_result(const struct umts_psc_fold *f, uint32_t *slot_start, float *peak_ratio)
{
	if (f->count < UMTS_SYNC_CHIPS) return -1;
	float best = -1.0f, mean = 0.0f;
	uint32_t best_m = 0;
	for (uint32_t m = 0; m < UMTS_CHIPS_PER_SLOT; m++) {
		mean += f->bins[m];
		if (f->bins[m] > best) { best = f->bins[m]; best_m = m; }
	}
	mean /= (float)UMTS_CHIPS_PER_SLOT;
	*slot_start = best_m;
	if (peak_ratio) *peak_ratio = (mean > 0.0f) ? best / mean : 0.0f;
	return 0;
}

int umts_ssc_detect(const umts_cf *x, uint32_t seq_len, int *seq)
{
	int8_t cre[UMTS_NUM_SSC][UMTS_SYNC_CHIPS], cim[UMTS_NUM_SSC][UMTS_SYNC_CHIPS];
	for (unsigned int k = 0; k < UMTS_NUM_SSC; k++)
		umts_ssc(k, cre[k], cim[k]);

	for (uint32_t s = 0; s < seq_len; s++) {
		const umts_cf *field = x + s * UMTS_CHIPS_PER_SLOT; /* sync field = first 256 chips */
		float best = -1.0f;
		int best_k = 0;
		for (unsigned int k = 0; k < UMTS_NUM_SSC; k++) {
			float c = corr_abs(cre[k], cim[k], field, UMTS_SYNC_CHIPS);
			if (c > best) { best = c; best_k = (int)k; }
		}
		seq[s] = best_k;
	}
	return 0;
}

int umts_cpich_seg_id(const umts_cf *x, unsigned int code_group, uint32_t corr_chips,
		      int8_t *scr_re, int8_t *scr_im, float *conf)
{
	if (code_group > 63U || corr_chips < UMTS_PSC_SEG) return -1;
	float best = -1.0f, sum = 0.0f; int bk = 0;
	for (unsigned int k = 0; k < 8U; k++) {
		uint32_t n = 16U * (8U * code_group + k); /* primary scrambling code */
		umts_dl_scramble(n, corr_chips, scr_re, scr_im);
		/* descramble (conj(code).x) and integrate in UMTS_PSC_SEG-chip coherent
		 * segments; sum the segment magnitudes (carrier-offset proof). */
		float total = 0.0f;
		for (uint32_t base = 0; base + UMTS_PSC_SEG <= corr_chips; base += UMTS_PSC_SEG) {
			float ar = 0.0f, ai = 0.0f;
			for (uint32_t j = 0; j < UMTS_PSC_SEG; j++) {
				uint32_t t = base + j;
				float xr = x[t].re, xi = x[t].im;
				ar += (float)scr_re[t] * xr + (float)scr_im[t] * xi;
				ai += (float)scr_re[t] * xi - (float)scr_im[t] * xr;
			}
			total += sqrtf(ar * ar + ai * ai);
		}
		sum += total;
		if (total > best) { best = total; bk = (int)k; }
	}
	if (conf) { float mean = sum / 8.0f; *conf = (mean > 0.0f) ? best / mean : 0.0f; }
	return bk;
}

int umts_cpich_id(const umts_cf *x, unsigned int code_group, uint32_t corr_chips)
{
	if (code_group > 63U || corr_chips == 0U || corr_chips > UMTS_CHIPS_PER_FRAME)
		return -1;

	static int8_t cre[UMTS_CHIPS_PER_FRAME], cim[UMTS_CHIPS_PER_FRAME];
	float best = -1.0f;
	int best_k = 0;
	for (unsigned int k = 0; k < 8U; k++) {
		uint32_t n = 16U * (8U * code_group + k); /* primary scrambling code */
		umts_dl_scramble(n, corr_chips, cre, cim);
		float c = corr_abs(cre, cim, x, corr_chips);
		if (c > best) { best = c; best_k = (int)k; }
	}
	return best_k;
}
