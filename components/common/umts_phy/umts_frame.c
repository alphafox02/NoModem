/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Frame-slot S-SCH accumulator. See umts_frame.h. */

#include "umts/umts_frame.h"
#include "umts/umts_codes.h"

#include <math.h>

/* The PSC (phase pilot) and the 16 SSC codes, built once (re == im per chip). */
static int8_t g_pre[UMTS_SYNC_CHIPS], g_pim[UMTS_SYNC_CHIPS];
static int8_t g_sre[UMTS_NUM_SSC][UMTS_SYNC_CHIPS];
static int8_t g_sim[UMTS_NUM_SSC][UMTS_SYNC_CHIPS];
static int g_codes_ready;

static void ensure_codes(void)
{
	if (g_codes_ready) return;
	umts_psc(g_pre, g_pim);
	for (unsigned int k = 0; k < UMTS_NUM_SSC; k++)
		umts_ssc(k, g_sre[k], g_sim[k]);
	g_codes_ready = 1;
}

/* Metric for all 16 SSCs over one 256-chip SCH field, using the P-SCH as a phase
 * pilot. The SCH carries PSC + SSC(i) in the same 256 chips, so a carrier offset
 * (and the channel) rotate both identically. We split the field into SSC_SEG-chip
 * segments; in each, the coherent PSC correlation gives the common phase, and we
 * derotate that segment's SSC correlation by it before summing across segments.
 * This recovers the full 256-chip coherent gain AND is immune to the carrier
 * offset that defeats a plain coherent SSC correlation - without segmentation we
 * could not even sync the P-SCH on this hardware. Fills @p out16[k] with the real
 * (phase-aligned) combined correlation; the true SSC stands out positive. */
#define SSC_SEG 16U
static void ssc_metrics(const umts_cf *field, float *out16)
{
	ensure_codes();
	const uint32_t nseg = UMTS_SYNC_CHIPS / SSC_SEG;
	float pr[UMTS_SYNC_CHIPS / SSC_SEG], pi[UMTS_SYNC_CHIPS / SSC_SEG], inv[UMTS_SYNC_CHIPS / SSC_SEG];
	for (uint32_t seg = 0; seg < nseg; seg++) {
		float ar = 0.0f, ai = 0.0f;
		for (uint32_t n = 0; n < SSC_SEG; n++) {
			uint32_t t = seg * SSC_SEG + n;
			float xr = field[t].re, xi = field[t].im;
			ar += (float)g_pre[t] * xr + (float)g_pim[t] * xi;
			ai += (float)g_pre[t] * xi - (float)g_pim[t] * xr;
		}
		pr[seg] = ar; pi[seg] = ai;
		float m = sqrtf(ar * ar + ai * ai);
		inv[seg] = (m > 0.0f) ? 1.0f / m : 0.0f;
	}
	for (unsigned int k = 0; k < UMTS_NUM_SSC; k++) {
		float Sr = 0.0f, Si = 0.0f;
		for (uint32_t seg = 0; seg < nseg; seg++) {
			float qr = 0.0f, qi = 0.0f;
			for (uint32_t n = 0; n < SSC_SEG; n++) {
				uint32_t t = seg * SSC_SEG + n;
				float xr = field[t].re, xi = field[t].im;
				qr += (float)g_sre[k][t] * xr + (float)g_sim[k][t] * xi;
				qi += (float)g_sre[k][t] * xi - (float)g_sim[k][t] * xr;
			}
			/* derotate q by the PSC phase of this segment: q * conj(p)/|p| */
			Sr += (qr * pr[seg] + qi * pi[seg]) * inv[seg];
			Si += (qi * pr[seg] - qr * pi[seg]) * inv[seg];
		}
		/* The SCH sends SSC in phase with PSC, so after the pilot derotation the
		 * true code lands on the positive real axis: Sr discriminates better than
		 * |S| (which folds in the quadrature noise Si). */
		(void)Si;
		out16[k] = Sr;
	}
}

void umts_ssc_acc_reset(struct umts_ssc_acc *a)
{
	for (unsigned int b = 0; b < UMTS_SLOTS_PER_FRAME; b++) {
		a->count[b] = 0;
		for (unsigned int k = 0; k < UMTS_NUM_SSC; k++) a->mag[b][k] = 0.0f;
	}
	a->ref = 0;
	a->have_ref = 0;
}

int umts_ssc_acc_add(struct umts_ssc_acc *a, const umts_cf *chips, uint32_t nchips,
		     int64_t base_chip, uint32_t slot_phase)
{
	ensure_codes();
	if (!a->have_ref) {
		a->ref = base_chip + (int64_t)slot_phase;
		a->have_ref = 1;
	}
	for (uint32_t s = 0;; s++) {
		uint32_t off = slot_phase + s * UMTS_CHIPS_PER_SLOT;
		if (off + UMTS_SYNC_CHIPS > nchips) break;
		umts_ssc_acc_add_slot(a, chips + off, base_chip + (int64_t)off);
	}
	return umts_ssc_acc_bins(a);
}

void umts_ssc_acc_add_slot(struct umts_ssc_acc *a, const umts_cf *field, int64_t boundary_chip)
{
	ensure_codes();
	if (!a->have_ref) { a->ref = boundary_chip; a->have_ref = 1; }
	/* nearest whole slot from the reference, mod a frame (sample-clock-offset
	 * tolerant); the resolved sequence is a cyclic rotation that match_group fixes. */
	int64_t d = llround((double)(boundary_chip - a->ref) / (double)UMTS_CHIPS_PER_SLOT);
	int bin = (int)(((d % UMTS_SLOTS_PER_FRAME) + UMTS_SLOTS_PER_FRAME) % UMTS_SLOTS_PER_FRAME);
	float m16[UMTS_NUM_SSC];
	ssc_metrics(field, m16);
	for (unsigned int k = 0; k < UMTS_NUM_SSC; k++) a->mag[bin][k] += m16[k];
	a->count[bin]++;
}

int umts_ssc_acc_bins(const struct umts_ssc_acc *a)
{
	int n = 0;
	for (unsigned int b = 0; b < UMTS_SLOTS_PER_FRAME; b++)
		if (a->count[b] > 0) n++;
	return n;
}

int umts_ssc_acc_resolve(const struct umts_ssc_acc *a, int *seq)
{
	int mincount = 0x7fffffff;
	for (unsigned int b = 0; b < UMTS_SLOTS_PER_FRAME; b++) {
		if (a->count[b] < mincount) mincount = a->count[b];
		float best = -1.0f;
		int bk = 0;
		for (unsigned int k = 0; k < UMTS_NUM_SSC; k++)
			if (a->mag[b][k] > best) { best = a->mag[b][k]; bk = (int)k; }
		seq[b] = bk;
	}
	return (mincount == 0x7fffffff) ? 0 : mincount;
}
