/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* umts_scan: receive only. Captures the downlink and runs WCDMA (UTRA FDD)
 * initial cell search against it (25.214 sec 5): resample 16 Msps -> 7.68,
 * RRC matched filter, then lock the P-SCH slot boundary and read the S-SCH /
 * scrambling code. First on-air milestone = a clean P-SCH lock on the live
 * cell. Console commands on the "umts" task (core 1). */
#include <stdlib.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_heap_caps.h"
#include "esp_idf_version.h"
#include "esp_system.h"

#include <esp_sdr/esp_sdr.h>

#include "lab_shell.h"
#include "sdr_os.h"

#include "umts/umts_codes.h"
#include "umts/umts_sync.h"
#include "umts/umts_resamp.h"
#include "umts/umts_rrc.h"
#include "umts/umts_frame.h"
#include "umts/umts_fe.h"
#include "umts/umts_bch.h"

#include <math.h>

#define UMTS_CORE 1
#define P sdr_console_printf

/* Our lab cell: Band 1, UARFCN DL 10800 = 2160.0 MHz (OpenBTS-UMTS on the B210).
 * Whole MHz so the S31's integer-MHz tuner lands on it, and inside the S31 VCO
 * range (2150-2850 MHz). */
#define DEFAULT_MHZ 2160U

static const char build_stamp[] = "umts_scan dev";

/* The S31 has no PSRAM enabled and only ~24 KB of internal RAM is left once the
 * esp_sdr 64 KB DMA receive ring is up, so (like the LTE PHY) we never hold the
 * whole chip-rate span. We read the 16 Msps span from the esp_sdr banks in small
 * blocks, run the streaming front end (umts_fe) a block at a time, and fold each
 * chip straight into the streaming PSC correlator (umts_psc_fold): a 256-chip
 * window plus 2560 slot-phase bins, ~13 KB, instead of a ~43 KB span buffer. */
#define SPAN     46080U   /* samples @16Msps = 2.88 ms, ~4.3 slots (esp_sdr span max) */
#define WBLK     512U     /* block read from the capture banks */
#define CHIP_CAP 256U     /* upper bound on chips one WBLK block yields (~0.24*WBLK) */

static uint32_t *g_wblk;             /* one block of raw span words */
static umts_cf  *g_blk;              /* that block as 16 Msps complex */
static umts_cf  *g_chip;             /* that block's chip-rate output */
static struct umts_psc_fold *g_fold; /* streaming folded PSC correlator (one span) */
static umts_cf   g_win[UMTS_SYNC_CHIPS], g_lin[UMTS_SYNC_CHIPS]; /* S-SCH slot window + linearized */
static struct umts_ssc_acc g_ssc;    /* 15-frame-slot S-SCH accumulator */
#define CPICH_GUARD 4U               /* +-chips of timing search around the frame boundary */
#define SLOT_BUF    (UMTS_CHIPS_PER_SLOT + 2U * CPICH_GUARD)
static umts_cf   g_slot[SLOT_BUF];   /* one frame-slot-0 slot */
static umts_cf  *g_fineslot;         /* heap: per-span fine-timing search window */
static int8_t    g_scr_re[UMTS_CHIPS_PER_SLOT], g_scr_im[UMTS_CHIPS_PER_SLOT]; /* scrambling scratch */

/* Cell identity carried from a successful `umts` search into the `mib` decode. */
static unsigned  g_scode;            /* primary scrambling code number n=16*code, 0 = not identified */
static uint64_t  g_mib_t0ref;        /* the t0 the S-SCH pass used as its abs-chip origin */
static unsigned  g_mib_frame_slot;   /* which frame-slot g_ssc.ref lands on */
/* BCH soft-bit memory for the MIB decode: one 270-bit radio frame per (frame mod 8),
 * accumulated (soft-summed) over repetitions, plus a per-slot sample count. The MIB
 * TTI repeats every 8 frames with identical content, so folding P-CCPCH slots by
 * (frame mod 8, slot) lets us assemble a full 20 ms TTI from 2.88 ms captures. */
#define UMTS_BCH_PERIOD 8U
/* The MIB soft-bit memory (8 x 270 floats = 8.6 KB) ALIASES g_slot: cell search
 * (which uses g_slot) finishes before the MIB decode starts, and the MIB demod
 * streams per-symbol through g_win, so g_slot is free to be this accumulator.
 * Internal RAM is almost full once the 64 KB DMA ring is up, so this saves a
 * separate allocation. g_slot is 20.5 KB >= the 8.6 KB needed. */
static float    (*g_bits)[UMTS_BCH_FRAME_BITS];              /* -> g_slot, [8][270] */
static uint16_t  g_cnt[UMTS_BCH_PERIOD][UMTS_SLOTS_PER_FRAME]; /* [8][15], tiny */

static void stream_fold(const struct esp_sdr_rx_span *span, int phase);
static uint32_t fold_local(float *ratio_out);

/* Measured cell-vs-S31 chip-clock rate, in chips per CPU cycle, set by cell_search
 * from the P-SCH boundary drift. 0 = not measured yet -> use the nominal crystal
 * ratio. The B210 and S31 run off independent clocks, so their chip rates differ by
 * a few ppm (and it moves with temperature); correcting for it keeps the absolute
 * chip index - hence the slot/frame-mod-8 binning the BCH assembly relies on - exact
 * over a long capture, and makes the per-span P-SCH boundaries cluster. */
static double g_cpc;
static inline double cyc2chip(int64_t dcyc)
{
	double r = (g_cpc > 0.0) ? g_cpc : (3.84 / (double)SDR_CYCLES_PER_US);
	return (double)dcyc * r;
}

static int alloc_bufs(void)
{
	g_wblk = malloc(WBLK * sizeof(uint32_t));
	g_blk  = malloc(WBLK * sizeof(umts_cf));
	g_chip = malloc(CHIP_CAP * sizeof(umts_cf));
	g_fineslot = malloc(SLOT_BUF * sizeof(umts_cf)); /* first: wants a contiguous block */
	g_fold = malloc(sizeof(*g_fold));
	g_bits = (float (*)[UMTS_BCH_FRAME_BITS])g_slot; /* alias, see declaration */
	return (g_wblk && g_blk && g_chip && g_fold && g_fineslot) ? 0 : -1;
}

#define MAX_SPANS 40

/* Capture one span at the current LO and stream it through the front end into the
 * folded PSC correlator a block at a time. Leaves the per-slot-phase metric in
 * g_fold->bins and returns the span's t0 (first-sample cycle count). -1 on capture
 * failure. The carrier offset is handled inside the correlator (partial-coherent),
 * not here, so this never needs the LO to be frequency-accurate. */
static int capture_span(uint64_t *t0_out)
{
	struct esp_sdr_rx_span span;
	int rc = esp_sdr_rx_capture_span_at(ESP_SDR_RATE_16MSPS, SPAN, 0, 5000, NULL, NULL, &span);
	if (rc != 0) { P("capture failed (%d)\n", rc); return -1; }

	struct umts_fe fe;
	umts_fe_reset(&fe, 0); /* phase 0 (half-chip); good enough for a strong lab cell */
	umts_psc_fold_reset(g_fold);
	for (uint32_t off = 0; off < span.count; off += WBLK) {
		uint32_t c = span.count - off;
		if (c > WBLK) c = WBLK;
		esp_sdr_rx_span_copy(&span, off, c, g_wblk);
		for (uint32_t i = 0; i < c; i++) {
			g_blk[i].re = (float)esp_sdr_rx_i(g_wblk[i]) * (1.0f / 512.0f);
			g_blk[i].im = (float)esp_sdr_rx_q(g_wblk[i]) * (1.0f / 512.0f);
		}
		uint32_t nd = 0;
		umts_fe_push(&fe, g_blk, c, g_chip, &nd, CHIP_CAP);
		umts_psc_fold_push(g_fold, g_chip, nd);
	}
	*t0_out = span.t0;
	return 0;
}

/* Per-span PSC boundary estimate in ABSOLUTE slot-phase: argmax of this span's
 * fold, shifted by the span's t0-derived chip offset so independent spans share
 * one coordinate. (0.24 chip/sample exactly, and sample clock, CPU cycle counter
 * and chip rate all derive from the one crystal, so the offset is near-drift-free
 * over a handful of spans.) The carrier offset nulls correlation MAGNITUDE but not
 * slot TIMING, so the boundary is what repeats; the magnitude peak/mean is weak and
 * is only reported for insight. */
static uint32_t span_boundary(uint64_t t0, uint64_t t0_ref, float *ratio_out)
{
	int64_t base = (int64_t)llround(cyc2chip((int64_t)(t0 - t0_ref)));
	uint32_t shift = (uint32_t)(((base % UMTS_CHIPS_PER_SLOT) + UMTS_CHIPS_PER_SLOT)
				    % UMTS_CHIPS_PER_SLOT);
	float best = -1.0f, mean = 0.0f; uint32_t bm = 0;
	for (uint32_t m = 0; m < UMTS_CHIPS_PER_SLOT; m++) {
		mean += g_fold->bins[m];
		if (g_fold->bins[m] > best) { best = g_fold->bins[m]; bm = m; }
	}
	mean /= (float)UMTS_CHIPS_PER_SLOT;
	*ratio_out = (mean > 0.0f) ? best / mean : 0.0f;
	return (bm + shift) % UMTS_CHIPS_PER_SLOT;
}

/* One cell-search at the current LO. Acquisition = the slot boundary recurring:
 * capture independent spans and estimate each one's P-SCH boundary. Because the
 * cell and S31 clocks differ by a few ppm the boundary drifts linearly in time, so
 * acquisition = the per-span boundaries lying on a straight line (its slope is the
 * clock offset, which we keep for exact absolute-chip timing). Noise cannot do that
 * (2560 equiprobable positions). S-SCH code group + scrambling code come next. */
static int cell_search(void)
{
	double dt[12], r[12];
	int np = 0;
	uint64_t t0_ref = 0; int have_ref = 0;

	g_cpc = 0.0; /* re-measure the clock rate each search (temperature moves it) */
	for (int s = 0; s < MAX_SPANS && np < 10; s++) {
		uint64_t t0;
		if (capture_span(&t0) != 0) continue;
		if (!have_ref) { t0_ref = t0; have_ref = 1; }
		float ratio;
		uint32_t b = span_boundary(t0, t0_ref, &ratio);  /* nominal rate (g_cpc still 0) */
		dt[np] = (double)(int64_t)(t0 - t0_ref);
		r[np] = (double)b; np++;
		P("  span %2d: P-SCH boundary %4u/2560  (corr peak/mean %.2f)\n", s, (unsigned)b, ratio);
	}
	if (np < 4) { P("too few spans (%d); check the radio.\n", np); return 0; }

	/* The per-span boundary drifts linearly with time because the cell and the S31
	 * run off independent clocks. Unwrap that drift, least-squares fit a line, and
	 * the residual about it (not raw clustering) is the lock test - a straight line
	 * is an even stronger "this is a real cell" signal than a tight cluster. */
	for (int i = 1; i < np; i++) {              /* unwrap r across the +-2560 seam */
		while (r[i] - r[i - 1] > 1280.0) r[i] -= 2560.0;
		while (r[i] - r[i - 1] < -1280.0) r[i] += 2560.0;
	}
	/* Least-squares line, made robust to the occasional bad P-SCH argmax (a CFO
	 * sidelobe) by dropping the single worst-fitting span and refitting until the
	 * rest lie within a few chips of a line, or too few remain. */
	int in[12]; for (int i = 0; i < np; i++) in[i] = 1;
	int nin = np;
	double slope = 0, r0 = 0, maxres = 0; int worst = -1;
	while (1) {
		double sx = 0, sy = 0; int n = 0;
		for (int i = 0; i < np; i++) if (in[i]) { sx += dt[i]; sy += r[i]; n++; }
		double mx = sx / n, my = sy / n, sxx = 0, sxy = 0;
		for (int i = 0; i < np; i++) if (in[i]) { double a = dt[i] - mx; sxx += a * a; sxy += a * (r[i] - my); }
		slope = (sxx > 0.0) ? sxy / sxx : 0.0;
		r0 = my - slope * mx;
		maxres = 0.0; worst = -1;
		for (int i = 0; i < np; i++) if (in[i]) {
			double res = r[i] - (r0 + slope * dt[i]); if (res < 0) res = -res;
			if (res > maxres) { maxres = res; worst = i; }
		}
		if (maxres <= 6.0 || nin <= 6) break;
		in[worst] = 0; nin--;                   /* reject the worst and refit */
	}
	double nominal = 3.84 / (double)SDR_CYCLES_PER_US;
	g_cpc = nominal - slope;                        /* corrected chip rate, see cyc2chip */
	uint32_t centroid = (uint32_t)(((long long)llround(r0) % UMTS_CHIPS_PER_SLOT
					+ UMTS_CHIPS_PER_SLOT) % UMTS_CHIPS_PER_SLOT);
	double ppm = slope / nominal * 1e6;

	if (maxres <= 6.0 && nin >= 6) {
		P(">>> P-SCH LOCKED on the live cell: slot boundary %u/2560, %d/%d spans on a line "
		  "(max resid %.1f chips, clock offset %.1f ppm) <<<\n",
		  (unsigned)centroid, nin, np, maxres, ppm);
		return 1;
	}
	P("no confident P-SCH lock: %d spans, max residual %.1f chips (want <=6), offset %.1f ppm.\n"
	  "  check tuning (freq/ppb), gain (clipping?), and that the cell is transmitting.\n",
	  np, maxres, ppm);
	g_cpc = 0.0;
	return 0;
}

/* S-SCH pass B: re-stream a span (boundary already found in pass A as this span's
 * local slot-phase @p ss, chip 0 at absolute index @p base), slice the 256-chip
 * SCH field out at every slot boundary, and fold it into g_ssc by absolute frame
 * slot. A rolling 256-chip window keeps memory flat - we never hold the span. */
static void ssc_extract(const struct esp_sdr_rx_span *span, uint32_t ss, int64_t base)
{
	struct umts_fe fe;
	umts_fe_reset(&fe, 0);
	uint64_t count = 0;
	for (uint32_t off = 0; off < span->count; off += WBLK) {
		uint32_t c = span->count - off;
		if (c > WBLK) c = WBLK;
		esp_sdr_rx_span_copy(span, off, c, g_wblk);
		for (uint32_t i = 0; i < c; i++) {
			g_blk[i].re = (float)esp_sdr_rx_i(g_wblk[i]) * (1.0f / 512.0f);
			g_blk[i].im = (float)esp_sdr_rx_q(g_wblk[i]) * (1.0f / 512.0f);
		}
		uint32_t nd = 0;
		umts_fe_push(&fe, g_blk, c, g_chip, &nd, CHIP_CAP);
		for (uint32_t j = 0; j < nd; j++) {
			g_win[count % UMTS_SYNC_CHIPS] = g_chip[j];
			count++;
			if (count < UMTS_SYNC_CHIPS) continue;
			uint64_t ls = count - UMTS_SYNC_CHIPS; /* local chip index of window start */
			if (ls < ss || (ls - ss) % UMTS_CHIPS_PER_SLOT != 0) continue;
			uint32_t b = (uint32_t)(count % UMTS_SYNC_CHIPS), t = 0;
			for (uint32_t idx = b; idx < UMTS_SYNC_CHIPS; idx++) g_lin[t++] = g_win[idx];
			for (uint32_t idx = 0; idx < b; idx++) g_lin[t++] = g_win[idx];
			umts_ssc_acc_add_slot(&g_ssc, g_lin, base + (int64_t)ls);
		}
	}
}

/* Stage 2: the S-SCH. With the slot boundary known, read the SSC in each slot of
 * a frame and resolve the cell's scrambling-code GROUP (0..63) + frame timing.
 * The 10 ms frame is longer than one span, so we accumulate slots across spans by
 * absolute frame-slot (each span re-locks its own boundary, so sample-clock drift
 * never accumulates). Uses the P-SCH as a phase pilot, so it rides the same carrier
 * offset the P-SCH already beat. */
/* Grab the frame-slot-0 slot (where the scrambling code restarts) into g_slot,
 * with CPICH_GUARD chips of guard each side for a timing search. The frame sync
 * came from the S-SCH pass (g_ssc.ref + @p frame_slot, same @p t0_ref), so the
 * frame-slot-0 boundary is computed, not hunted; we re-lock each span's P-SCH for
 * chip-accurate timing (the scrambling code's autocorrelation is a delta, so a
 * one-chip slip kills it). Returns 1 on success. */
static int cpich_capture(uint64_t t0_ref, unsigned frame_slot)
{
	for (int s = 0; s < MAX_SPANS; s++) {
		struct esp_sdr_rx_span span;
		if (esp_sdr_rx_capture_span_at(ESP_SDR_RATE_16MSPS, SPAN, 0, 5000, NULL, NULL, &span) != 0)
			continue;
		stream_fold(&span, 0);
		float ratio; uint32_t ss = fold_local(&ratio);
		if (ratio < 1.6f) continue;
		int64_t base = (int64_t)llround(cyc2chip((int64_t)(span.t0 - t0_ref)));
		uint32_t nd_est = (uint32_t)(((uint64_t)span.count * UMTS_RESAMP_L / UMTS_RESAMP_M) / 2U);
		const uint32_t need = UMTS_CHIPS_PER_SLOT + 2U * CPICH_GUARD;

		/* first frame-slot-0 boundary in this span that leaves room for the window
		 * (scan every slot the span covers, not just the first few) */
		int64_t target_start = -1;
		for (uint32_t m = 0; m < UMTS_SLOTS_PER_FRAME; m++) {
			int64_t L = (int64_t)ss + (int64_t)m * UMTS_CHIPS_PER_SLOT;
			if (L < (int64_t)CPICH_GUARD) continue;
			if (L - (int64_t)CPICH_GUARD + need > nd_est) break;
			int64_t X = base + L;
			int64_t d = llround((double)(X - g_ssc.ref) / (double)UMTS_CHIPS_PER_SLOT);
			int fs = (int)(((int)frame_slot + (int)(d % UMTS_SLOTS_PER_FRAME)
					+ 2 * UMTS_SLOTS_PER_FRAME) % UMTS_SLOTS_PER_FRAME);
			if (fs == 0) { target_start = L - (int64_t)CPICH_GUARD; break; }
		}
		if (target_start < 0) continue;

		struct umts_fe fe; umts_fe_reset(&fe, 0);
		uint64_t count = 0; uint32_t got = 0; int capturing = 0;
		for (uint32_t off = 0; off < span.count; off += WBLK) {
			uint32_t c = span.count - off; if (c > WBLK) c = WBLK;
			esp_sdr_rx_span_copy(&span, off, c, g_wblk);
			for (uint32_t i = 0; i < c; i++) {
				g_blk[i].re = (float)esp_sdr_rx_i(g_wblk[i]) * (1.0f / 512.0f);
				g_blk[i].im = (float)esp_sdr_rx_q(g_wblk[i]) * (1.0f / 512.0f);
			}
			uint32_t nd = 0; umts_fe_push(&fe, g_blk, c, g_chip, &nd, CHIP_CAP);
			for (uint32_t j = 0; j < nd; j++) {
				if (!capturing && (int64_t)count == target_start) capturing = 1;
				if (capturing) {
					g_slot[got++] = g_chip[j];
					if (got >= need) return 1;
				}
				count++;
			}
		}
	}
	return 0;
}

/* Coherently demodulate the P-CCPCH (which carries the BCH) from the frame-slot-0
 * slot already in g_slot, at timing offset @p off, scrambling code number @p n.
 * Per symbol (256 chips, skipping symbol 0 = the SCH) we despread two OVSF codes:
 * Cch,256,0 is the CPICH (an all-ones pilot) -> channel phase h; Cch,256,1 is the
 * P-CCPCH -> data symbol p. Derotating p by h removes the channel AND the carrier
 * offset. Reports the CPICH pilot strength/stability and the 9 recovered QPSK
 * symbols (18 soft bits) - the per-slot piece a full 20 ms BCH assembly stacks. */
static void demod_pccpch(unsigned n, uint32_t off)
{
	umts_dl_scramble(n, UMTS_CHIPS_PER_SLOT, g_scr_re, g_scr_im); /* frame-slot-0 = frame chip 0 */
#define PCCPCH_NSYM 9U   /* 10 symbols/slot at SF=256; symbol 0 is the SCH */
	umts_cf h[PCCPCH_NSYM], p[PCCPCH_NSYM];   /* per-symbol CPICH pilot and raw P-CCPCH */
	float cp_mag_sum = 0.0f;
	for (uint32_t s = 0; s < PCCPCH_NSYM; s++) {
		uint32_t k = s + 1U;                   /* skip the SCH symbol */
		const umts_cf *x = &g_slot[off + k * UMTS_SYNC_CHIPS];
		const int8_t *sr = &g_scr_re[k * UMTS_SYNC_CHIPS], *si = &g_scr_im[k * UMTS_SYNC_CHIPS];
		float cpr = 0.0f, cpi = 0.0f, pcr = 0.0f, pci = 0.0f;
		for (uint32_t i = 0; i < UMTS_SYNC_CHIPS; i++) {
			/* descramble: d = x * conj(scr) */
			float dr = x[i].re * sr[i] + x[i].im * si[i];
			float di = x[i].im * sr[i] - x[i].re * si[i];
			cpr += dr; cpi += di;                          /* Cch,256,0 (all +1) = CPICH */
			float w = (i < 128U) ? 1.0f : -1.0f;           /* Cch,256,1       = P-CCPCH */
			pcr += w * dr; pci += w * di;
		}
		h[s].re = cpr; h[s].im = cpi;
		p[s].re = pcr; p[s].im = pci;
		cp_mag_sum += sqrtf(cpr * cpr + cpi * cpi);
	}
	/* Estimate the carrier offset from the CPICH: the average phase step between
	 * consecutive pilot symbols. One symbol = 256 chips / 3.84 Mcps = 66.67 us. */
	float sr_ = 0.0f, si_ = 0.0f;
	for (uint32_t s = 1; s < PCCPCH_NSYM; s++) {
		sr_ += h[s].re * h[s - 1].re + h[s].im * h[s - 1].im;
		si_ += h[s].im * h[s - 1].re - h[s].re * h[s - 1].im;
	}
	float dphi = atan2f(si_, sr_);                 /* rad/symbol from CFO */
	float cfo_hz = dphi / (2.0f * (float)M_PI * (256.0f / 3.84e6f));
	/* Remove the CFO ramp from the pilot, then the mean resultant length is the
	 * true channel coherence (1.0 = clean, ~0 = noise). The P-CCPCH demod itself
	 * stays per-symbol (derotate p by its own h), so it needs no CFO estimate. */
	float ar = 0.0f, ai = 0.0f;
	char bits[2U * PCCPCH_NSYM + 1U]; int nb = 0;
	float pc_mag_sum = 0.0f;
	for (uint32_t s = 0; s < PCCPCH_NSYM; s++) {
		float rr = cosf(-dphi * (float)s), ri = sinf(-dphi * (float)s);
		ar += h[s].re * rr - h[s].im * ri;
		ai += h[s].re * ri + h[s].im * rr;
		float hm = sqrtf(h[s].re * h[s].re + h[s].im * h[s].im);
		float inv = (hm > 0.0f) ? 1.0f / hm : 0.0f;
		float pr = (p[s].re * h[s].re + p[s].im * h[s].im) * inv;
		float pi = (p[s].im * h[s].re - p[s].re * h[s].im) * inv;
		pc_mag_sum += sqrtf(pr * pr + pi * pi);
		bits[nb++] = (pr < 0.0f) ? '1' : '0';
		bits[nb++] = (pi < 0.0f) ? '1' : '0';
	}
	bits[nb] = '\0';
	float coh = (cp_mag_sum > 0.0f) ? sqrtf(ar * ar + ai * ai) / cp_mag_sum : 0.0f;
	P("  P-CCPCH demod (scrambling %u): CPICH |h|=%.1f, carrier offset %.0f Hz, coherence %.2f, data |p|=%.1f\n"
	  "    %u QPSK symbols -> %d soft bits: %s\n",
	  n / 16U, cp_mag_sum / (float)PCCPCH_NSYM, cfo_hz, coh, pc_mag_sum / (float)PCCPCH_NSYM,
	  PCCPCH_NSYM, nb, bits);
	if (coh > 0.9f)
		P("    P-CCPCH locked (clean pilot after CFO removal) - this is one slot of the BCH;\n"
		  "    the full MIB needs the 20 ms TTI assembled across repetitions.\n");
}

/* Identify the primary scrambling code within @p group, searching +-CPICH_GUARD
 * chips of residual timing. Prints the code and, on a confident pick, the full
 * cell identity. */
static void id_scrambling_code(unsigned group)
{
	float best_conf = -1.0f; int best_k = 0; uint32_t best_off = 0;
	for (uint32_t o = 0; o <= 2U * CPICH_GUARD; o++) {
		float conf;
		int k = umts_cpich_seg_id(&g_slot[o], group, UMTS_CHIPS_PER_SLOT, g_scr_re, g_scr_im, &conf);
		if (conf > best_conf) { best_conf = conf; best_k = k; best_off = o; }
	}
	unsigned code = group * 8U + (unsigned)best_k;
	P("  CPICH: primary scrambling code %u (group %u, code %d of 8, confidence %.2f)\n",
	  code, group, best_k, best_conf);
	g_scode = (best_conf >= 1.4f) ? 16U * code : 0U;   /* arm the `mib` decode */
	if (best_conf >= 1.4f) {
		P("  >>> CELL FULLY IDENTIFIED: primary scrambling code %u <<<\n"
		  "  (initial cell search complete: slot sync + frame sync + scrambling code)\n",
		  code);
		/* Last PHY step before the BCH: coherently demodulate the P-CCPCH that
		 * rides this slot, using the CPICH as a phase pilot. */
		demod_pccpch(16U * code, best_off);
	} else {
		P("  CPICH pick weak (%.2f) - re-run.\n", best_conf);
	}
}

#define SSC_MAX_SPANS  120   /* S-SCH wants many frames; ~4 slots/span, 15 bins */
#define SSC_MIN_PERBIN  5    /* fold this many slots into each frame-slot before deciding
                              * (comma-free match needs only 11/15 correct, and the strong
                              * lab cell resolves cleanly well below the old 16) */
static void sch_search(void)
{
	int seq[UMTS_SLOTS_PER_FRAME];
	umts_ssc_acc_reset(&g_ssc);
	P("  S-SCH: accumulating frame slots...\n");
	uint64_t t0_ref = 0; int have_ref = 0, used = 0;
	for (int s = 0; s < SSC_MAX_SPANS; s++) {
		struct esp_sdr_rx_span span;
		if (esp_sdr_rx_capture_span_at(ESP_SDR_RATE_16MSPS, SPAN, 0, 5000, NULL, NULL, &span) != 0)
			continue;
		if (!have_ref) { t0_ref = span.t0; have_ref = 1; }
		stream_fold(&span, 0);
		float ratio; uint32_t ss = fold_local(&ratio);
		P("  [span %d] ratio %.2f, used %d, bins %d\n", s, ratio, used, umts_ssc_acc_bins(&g_ssc));
		if (ratio < 1.6f) continue; /* fold slots from a reasonably-locked span */
		int64_t base = (int64_t)llround(cyc2chip((int64_t)(span.t0 - t0_ref)));
		ssc_extract(&span, ss, base);
		used++;
		/* The matcher, not a per-bin slot count, is the real stop test: once all 15
		 * frame-slots are seen, resolve + match and break as soon as the comma-free
		 * sequence locks (a strong hit count), or when every bin is amply sampled.
		 * Bin coverage is uneven, so waiting for the laggard bin to reach a fixed
		 * count would run on for many minutes with no benefit. */
		if (umts_ssc_acc_bins(&g_ssc) >= (int)UMTS_SLOTS_PER_FRAME) {
			int mc = umts_ssc_acc_resolve(&g_ssc, seq);
			unsigned g_, fs_; int h = umts_ssc_match_group(seq, &g_, &fs_);
			if (h >= 14 || (h >= 12 && mc >= 2) || mc >= SSC_MIN_PERBIN) break;
		}
	}
	int bins = umts_ssc_acc_bins(&g_ssc);
	if (bins < (int)UMTS_SLOTS_PER_FRAME) {
		P("  S-SCH: only %d/15 frame-slots after %d spans - re-run `umts` for more.\n", bins, used);
		return;
	}
	umts_ssc_acc_resolve(&g_ssc, seq);
	unsigned group, frame_slot;
	int hits = umts_ssc_match_group(seq, &group, &frame_slot);
	P("  S-SCH: 15/15 slots over %d spans, code group %u, frame sync slot %u (%d/15 table match)\n",
	  used, group, frame_slot, hits);
	/* The 64 groups x 15 rotations are comma-free, so even 11/15 slots uniquely
	 * pick the group; the CPICH stage below has its own confidence gate. */
	if (hits >= 11) {
		P("  >>> CELL CODE GROUP IDENTIFIED: group %u -> primary scrambling codes %u..%u (%d/15) <<<\n",
		  group, group * 8U, group * 8U + 7U, hits);
		g_mib_t0ref = t0_ref; g_mib_frame_slot = frame_slot; /* for the `mib` decode */
		if (cpich_capture(t0_ref, frame_slot)) id_scrambling_code(group);
		else P("  couldn't grab a frame-aligned slot for the CPICH - re-run.\n");
	} else {
		P("  S-SCH match weak (%d/15) - re-run or improve SNR.\n", hits);
	}
}

/* Stream a span already in the esp_sdr banks through the front end at decimation
 * phase @p phase into g_fold (the folded PSC correlator). The span persists in the
 * banks after capture, so it can be re-streamed (other phase, or the S-SCH pass). */
static void stream_fold(const struct esp_sdr_rx_span *span, int phase)
{
	struct umts_fe fe;
	umts_fe_reset(&fe, phase);
	umts_psc_fold_reset(g_fold);
	for (uint32_t off = 0; off < span->count; off += WBLK) {
		uint32_t c = span->count - off;
		if (c > WBLK) c = WBLK;
		esp_sdr_rx_span_copy(span, off, c, g_wblk);
		for (uint32_t i = 0; i < c; i++) {
			g_blk[i].re = (float)esp_sdr_rx_i(g_wblk[i]) * (1.0f / 512.0f);
			g_blk[i].im = (float)esp_sdr_rx_q(g_wblk[i]) * (1.0f / 512.0f);
		}
		uint32_t nd = 0;
		umts_fe_push(&fe, g_blk, c, g_chip, &nd, CHIP_CAP);
		umts_psc_fold_push(g_fold, g_chip, nd);
	}
}

/* Argmax slot-phase of the current g_fold, with its peak/mean. */
static uint32_t fold_local(float *ratio_out)
{
	float best = -1.0f, mean = 0.0f; uint32_t bm = 0;
	for (uint32_t m = 0; m < UMTS_CHIPS_PER_SLOT; m++) {
		mean += g_fold->bins[m];
		if (g_fold->bins[m] > best) { best = g_fold->bins[m]; bm = m; }
	}
	mean /= (float)UMTS_CHIPS_PER_SLOT;
	if (ratio_out) *ratio_out = (mean > 0.0f) ? best / mean : 0.0f;
	return bm;
}

/* ---- BCH / MIB decode ----------------------------------------------------
 * A BCH TTI is 20 ms = 30 slots, but a span is only ~4 slots and there is no
 * continuous read, so we cannot capture a whole TTI. The MIB repeats every 8
 * frames with identical bits, so we fold every demodulated P-CCPCH slot into a
 * soft-bit memory keyed by (frame mod 8, slot) and assemble a full TTI across
 * repetitions. Frame/slot of a slot boundary come from its absolute chip index
 * (same t0 origin + S-SCH frame sync the search already established). */

/* The P-SCH boundary from the fold has a few chips of residual (the carrier offset
 * broadens the partial-coherent peak), but descrambling needs chip-exact timing -
 * the scrambling autocorrelation is a delta. A span shares one clock, so we find one
 * correction for it: buffer the first slot (with +-CPICH_GUARD of guard) and pick the
 * chip offset that maximises CPICH energy (code 0, carrier-offset-proof 16-chip
 * segments). Returns chips to add to the slot phase (mirrors id_scrambling_code). */
static int find_span_correction(const struct esp_sdr_rx_span *span, uint32_t ss,
				int64_t base, int64_t R0)
{
	int64_t L0 = (ss >= CPICH_GUARD) ? (int64_t)ss : (int64_t)ss + UMTS_CHIPS_PER_SLOT;
	int64_t winstart = L0 - (int64_t)CPICH_GUARD;
	int64_t A = llround((double)(base + L0 - R0) / (double)UMTS_CHIPS_PER_SLOT);
	unsigned sif0 = (unsigned)(((A % 15) + 15) % 15);
	const uint32_t need = UMTS_CHIPS_PER_SLOT + 2U * CPICH_GUARD;

	struct umts_fe fe; umts_fe_reset(&fe, 0);
	uint64_t count = 0; uint32_t got = 0;
	for (uint32_t off = 0; off < span->count && got < need; off += WBLK) {
		uint32_t c = span->count - off; if (c > WBLK) c = WBLK;
		esp_sdr_rx_span_copy(span, off, c, g_wblk);
		for (uint32_t i = 0; i < c; i++) {
			g_blk[i].re = (float)esp_sdr_rx_i(g_wblk[i]) * (1.0f / 512.0f);
			g_blk[i].im = (float)esp_sdr_rx_q(g_wblk[i]) * (1.0f / 512.0f);
		}
		uint32_t nd = 0; umts_fe_push(&fe, g_blk, c, g_chip, &nd, CHIP_CAP);
		for (uint32_t j = 0; j < nd && got < need; j++) {
			if ((int64_t)count >= winstart) g_fineslot[got++] = g_chip[j];
			count++;
		}
	}
	if (got < need) return 0;
	umts_dl_scramble_at(g_scode, sif0 * UMTS_CHIPS_PER_SLOT, UMTS_CHIPS_PER_SLOT,
			    g_scr_re, g_scr_im);
	const uint32_t SEG = 16U;   /* carrier-offset-proof coherent segment (as umts_sync) */
	float best = -1.0f; int bestd = (int)CPICH_GUARD;
	for (uint32_t d = 0; d <= 2U * CPICH_GUARD; d++) {
		float total = 0.0f;
		for (uint32_t b = 0; b + SEG <= UMTS_CHIPS_PER_SLOT; b += SEG) {
			float ar = 0, ai = 0;
			for (uint32_t i = 0; i < SEG; i++) {
				const umts_cf *x = &g_fineslot[d + b + i];
				float sr = g_scr_re[b + i], si = g_scr_im[b + i];
				ar += x->re * sr + x->im * si;   /* descramble, CPICH code 0 */
				ai += x->im * sr - x->re * si;
			}
			total += sqrtf(ar * ar + ai * ai);
		}
		if (total > best) { best = total; bestd = (int)d; }
	}
	return bestd - (int)CPICH_GUARD;
}

/* Demodulate one P-CCPCH symbol (256 chips) to its 2 soft bits, using the CPICH as
 * phase pilot. Mirrors demod_pccpch, including the (1+j) CPICH-phase (+45 deg)
 * correction that keeps the QPSK I/Q axes apart. @p sre/@p sim: the scrambling for
 * this symbol's 256 chips. + -> bit 0. */
static void mib_demod_symbol(const umts_cf *x, const int8_t *sre, const int8_t *sim,
			     float *outI, float *outQ)
{
	float cpr = 0, cpi = 0, pcr = 0, pci = 0;
	for (uint32_t i = 0; i < UMTS_SYNC_CHIPS; i++) {
		float dr = x[i].re * sre[i] + x[i].im * sim[i];   /* x * conj(scr) */
		float di = x[i].im * sre[i] - x[i].re * sim[i];
		cpr += dr; cpi += di;                             /* CPICH  (code0) */
		float w = (i < 128U) ? 1.0f : -1.0f;              /* P-CCPCH (code1) */
		pcr += w * dr; pci += w * di;
	}
	float hm = sqrtf(cpr * cpr + cpi * cpi), inv = (hm > 0) ? 1.0f / hm : 0.0f;
	float pr = (pcr * cpr + pci * cpi) * inv;             /* derotate by conj(h) */
	float pi = (pci * cpr - pcr * cpi) * inv;
	*outI = (pr - pi) * 0.70710678f;                      /* * (1+j)/sqrt2 */
	*outQ = (pr + pi) * 0.70710678f;
}

/* Apply QPSK phase rotation @p rot (0..3) to a symbol's soft (I,Q) pair. The CPICH
 * derotation fixes the phase only up to the CPICH's own symbol value and OpenBTS's
 * bit-sign convention; those collapse to one of these four, so we try all four. */
static inline void soft_rot(unsigned rot, float i, float q, float *oi, float *oq)
{
	switch (rot & 3U) {
	default: *oi =  i; *oq =  q; break;   /* 0deg   */
	case 1:  *oi = -q; *oq =  i; break;   /* 90deg  */
	case 2:  *oi = -i; *oq = -q; break;   /* 180deg = global sign flip */
	case 3:  *oi =  q; *oq = -i; break;   /* 270deg */
	}
}

/* If the (c, c+1 mod 8) frame pair is fully covered, average each cell and try to
 * decode the BCH, sweeping the 4 QPSK rotations. Returns 1 and fills @p tb (246-bit
 * transport block) + @p rot on CRC pass. g_bits aliases g_slot, so the decode
 * scratch borrows g_blk (idle here). */
/* Dump all 8 folded frame positions' averaged (un-rotated) soft bits over the
 * console as signed int8 hex, 270 per frame, for offline decode-chain debugging:
 * the true 20 ms TTI alignment (which adjacent pair starts an even SFN) is unknown,
 * so the host sweeps every pairing. Only the demod is on-chip. Empty cells -> 0. */
static void mib_dump_all(void)
{
	P("MIBDUMP all 8\n");
	for (unsigned fr = 0; fr < UMTS_BCH_PERIOD; fr++) {
		P("MIBDUMP f%u ", fr);
		for (unsigned sl = 0; sl < UMTS_SLOTS_PER_FRAME; sl++) {
			float inv = g_cnt[fr][sl] ? 1.0f / (float)g_cnt[fr][sl] : 0.0f;
			for (unsigned k = 0; k < 18U; k++) {
				int v = (int)lroundf(g_bits[fr][sl * 18U + k] * inv);
				if (v > 127) v = 127;
				if (v < -127) v = -127;
				P("%02x", (unsigned)(v & 0xFF));
			}
		}
		P("\n");
	}
}

static unsigned g_mib_sfn;   /* sfn_Prime recovered by the last successful decode */
static int g_mib_rawdump;    /* emit per-span (un-folded) PSPAN lines for offline SFN/SI recovery */

/* Try to decode the (c, c+1 mod 8) frame pair as a BCH TTI. Needs each frame mostly
 * covered (>=13/15 slots); any missing slot is left as a soft-zero erasure, which
 * the rate-1/2 code absorbs. The CPICH derotation fixes the constellation only up to
 * a QPSK rotation AND a conjugation (the on-air sideband mirrors Q vs the transmit
 * convention), so sweep 4 rotations x {Q,-Q}. The MIB embeds sfn_Prime, which differs
 * across the folded repetitions, so decode SFN-aware: erase the sfn-dependent coded
 * bits, decode the constant payload, recover sfn_Prime from the CRC (stable across
 * erase widths). Returns 1, fills tb[246], *rot_out = conj*4+rot, and g_mib_sfn. */
static int mib_try_pair(unsigned c, uint8_t *tb, unsigned *rot_out)
{
	unsigned d = (c + 1U) & 7U, n0 = 0, n1 = 0;
	for (unsigned sl = 0; sl < UMTS_SLOTS_PER_FRAME; sl++) {
		if (g_cnt[c][sl]) n0++;
		if (g_cnt[d][sl]) n1++;
	}
	if (n0 < 13U || n1 < 13U) return 0;                 /* too little coverage */
	float *f0 = (float *)g_blk, *f1 = f0 + UMTS_BCH_FRAME_BITS; /* g_blk >= 2*270 floats */
	for (unsigned conj = 0; conj < 2U; conj++)
	for (unsigned rot = 0; rot < 4U; rot++) {
		for (unsigned sl = 0; sl < UMTS_SLOTS_PER_FRAME; sl++) {
			float a = g_cnt[c][sl] ? 1.0f / (float)g_cnt[c][sl] : 0.0f;
			float b = g_cnt[d][sl] ? 1.0f / (float)g_cnt[d][sl] : 0.0f;
			for (unsigned k = 0; k < 9U; k++) { /* 9 QPSK symbols, (I,Q) per symbol */
				unsigned o = sl * 18U + k * 2U;
				float ci = g_bits[c][o] * a, cq = g_bits[c][o + 1U] * a;
				float di = g_bits[d][o] * b, dq = g_bits[d][o + 1U] * b;
				if (conj) { cq = -cq; dq = -dq; }
				soft_rot(rot, ci, cq, &f0[o], &f0[o + 1U]);
				soft_rot(rot, di, dq, &f1[o], &f1[o + 1U]);
			}
		}
		unsigned sfn = 0;
		/* try both TTI frame orders (which physical frame is the even-SFN start) */
		if (umts_bch_decode_sfn_stable(f0, f1, tb, &sfn) ||
		    umts_bch_decode_sfn_stable(f1, f0, tb, &sfn)) {
			if (rot_out) *rot_out = conj * 4U + rot;
			g_mib_sfn = sfn;
			return 1;
		}
	}
	return 0;
}

static void mib_report(const uint8_t *tb)
{
	/* The transport block is the BCH message (MIB or a SIB), ASN.1 PER inside.
	 * Print it as hex for now - a CRC-valid 246-bit block read off the air. */
	P("  >>> BCH TRANSPORT BLOCK candidate (sfn_Prime guess=%u), 246 bits - validate via SI decoder: <<<\n    ",
	  g_mib_sfn);
	for (unsigned i = 0; i < UMTS_BCH_TB_BITS; i += 8) {
		unsigned v = 0;
		for (unsigned b = 0; b < 8 && i + b < UMTS_BCH_TB_BITS; b++)
			v = (v << 1) | tb[i + b];
		P("%02x", v & 0xFFU);
	}
	P("\n");
}

/* Per-frame-position soft-bit consistency: a position whose BCH content repeats at
 * period 8 (the MIB, a period-8 SIB) folds into large |avg soft| bits; a position
 * whose content changes averages toward 0. Says whether period-8 folding is right. */
static void mib_consistency(int used)
{
	unsigned filled = 0;
	for (unsigned cc = 0; cc < UMTS_BCH_PERIOD; cc++)
		for (unsigned sl = 0; sl < UMTS_SLOTS_PER_FRAME; sl++)
			if (g_cnt[cc][sl]) filled++;
	P("  MIB coverage after %d spans: %u/120 slot cells; |avg soft| per frame-pos:\n   ", used, filled);
	for (unsigned cc = 0; cc < UMTS_BCH_PERIOD; cc++) {
		double acc = 0.0; unsigned nb = 0;
		for (unsigned sl = 0; sl < UMTS_SLOTS_PER_FRAME; sl++) {
			if (!g_cnt[cc][sl]) continue;
			float inv = 1.0f / (float)g_cnt[cc][sl];
			for (unsigned k = 0; k < 18U; k++) {
				float v = g_bits[cc][sl * 18U + k] * inv;
				acc += (v < 0) ? -v : v; nb++;
			}
		}
		P(" f%u=%.1f(n%u)", cc, nb ? acc / nb : 0.0, (unsigned)(g_cnt[cc][0]));
	}
	P("\n");
}

#define MIB_MAX_SPANS 300
/* Fill the soft-bit memory by streaming spans, and decode as soon as any adjacent
 * frame pair is complete. Each span re-locks its own P-SCH so timing stays chip
 * accurate; the absolute chip index gives frame mod 8 and slot per demodulated slot. */
static int mib_collect(void)
{
	memset(g_bits, 0, UMTS_BCH_PERIOD * sizeof(*g_bits));
	memset(g_cnt, 0, UMTS_BCH_PERIOD * sizeof(*g_cnt));
	int64_t R0 = (int64_t)g_ssc.ref - (int64_t)g_mib_frame_slot * (int64_t)UMTS_CHIPS_PER_SLOT;
	int used = 0;

	/* Per-span dump header: a common frame origin (R0) so unwrapped frame numbers on
	 * the PSPAN lines are comparable across spans; scrambling code for the record. */
	if (g_mib_rawdump)
		P("PSPAN_ORIGIN scode=%u frame_slot=%u (soft=int8 TX order: sym1_I,sym1_Q..sym9_I,sym9_Q)\n",
		  g_scode / 16U, g_mib_frame_slot);

	for (int s = 0; s < MIB_MAX_SPANS; s++) {
		struct esp_sdr_rx_span span;
		if (esp_sdr_rx_capture_span_at(ESP_SDR_RATE_16MSPS, SPAN, 0, 5000, NULL, NULL, &span) != 0)
			continue;
		stream_fold(&span, 0);
		float ratio; uint32_t ss = fold_local(&ratio);
		if (ratio < 1.6f) continue;              /* a reasonably-locked span */
		int64_t base = (int64_t)llround(cyc2chip((int64_t)(span.t0 - g_mib_t0ref)));
		/* refine the slot phase to chip accuracy for this span (descrambling needs it) */
		int corr = find_span_correction(&span, ss, base, R0);
		ss = (uint32_t)(((int)ss + corr + (int)UMTS_CHIPS_PER_SLOT) % (int)UMTS_CHIPS_PER_SLOT);

		/* second pass: at each P-SCH slot boundary start a new slot; buffer one
		 * 256-chip symbol at a time in g_win and demod it (g_slot is the g_bits
		 * accumulator now, so we never buffer a whole slot). A slot's 18 soft bits
		 * go into a small temp and are merged only when all 9 data symbols arrived,
		 * so a slot cut short at the span edge is dropped, not half-counted. */
		struct umts_fe fe; umts_fe_reset(&fe, 0);
		uint64_t count = 0; int active = 0;
		unsigned cur_sif = 0, cur_fm8 = 0, symidx = 0, winn = 0;
		int64_t cur_fn = 0;
		float tmp[18];
		for (uint32_t off = 0; off < span.count; off += WBLK) {
			uint32_t c = span.count - off; if (c > WBLK) c = WBLK;
			esp_sdr_rx_span_copy(&span, off, c, g_wblk);
			for (uint32_t i = 0; i < c; i++) {
				g_blk[i].re = (float)esp_sdr_rx_i(g_wblk[i]) * (1.0f / 512.0f);
				g_blk[i].im = (float)esp_sdr_rx_q(g_wblk[i]) * (1.0f / 512.0f);
			}
			uint32_t nd = 0; umts_fe_push(&fe, g_blk, c, g_chip, &nd, CHIP_CAP);
			for (uint32_t j = 0; j < nd; j++) {
				if (count >= ss && (count - ss) % UMTS_CHIPS_PER_SLOT == 0) {
					int64_t X = base + (int64_t)count;
					int64_t A = llround((double)(X - R0) / (double)UMTS_CHIPS_PER_SLOT);
					int64_t fn = (A >= 0) ? A / 15 : -(((-A) + 14) / 15);
					cur_sif = (unsigned)(((A % 15) + 15) % 15);
					cur_fm8 = (unsigned)(((fn % 8) + 8) % 8);
					cur_fn = fn;
					umts_dl_scramble_at(g_scode, cur_sif * UMTS_CHIPS_PER_SLOT,
							    UMTS_CHIPS_PER_SLOT, g_scr_re, g_scr_im);
					active = 1; symidx = 0; winn = 0;
				}
				if (active) {
					g_win[winn++] = g_chip[j];
					if (winn == UMTS_SYNC_CHIPS) {
						if (symidx >= 1U && symidx < 10U)   /* skip the SCH symbol 0 */
							mib_demod_symbol(g_win,
								&g_scr_re[symidx * UMTS_SYNC_CHIPS],
								&g_scr_im[symidx * UMTS_SYNC_CHIPS],
								&tmp[(symidx - 1U) * 2U], &tmp[(symidx - 1U) * 2U + 1U]);
						winn = 0; symidx++;
						if (symidx == 10U) {                /* whole slot demodulated */
							for (unsigned k = 0; k < 18U; k++)
								g_bits[cur_fm8][cur_sif * 18U + k] += tmp[k];
							g_cnt[cur_fm8][cur_sif]++;
							/* per-span (un-folded) dump: unwrapped frame no., slot,
							 * and the 18 soft bits in TX order as signed int8 - keeps
							 * the per-repetition index the SI/SFN recovery needs. */
							if (g_mib_rawdump) {
								P("PSPAN %lld %u ", (long long)cur_fn, cur_sif);
								for (unsigned k = 0; k < 18U; k++) {
									int v = (int)lroundf(tmp[k]);
									if (v > 127) v = 127;
									if (v < -127) v = -127;
									P("%02x", (unsigned)(v & 0xFF));
								}
								P("\n");
							}
							active = 0;
						}
					}
				}
				count++;
			}
		}
		used++;

		/* heartbeat: per frame-position (mod 8) how many of its 15 slots are filled,
		 * so coverage growth (and whether an adjacent pair is nearing complete) is
		 * visible rather than a silent 300-span wait. */
		{
			char cov[9]; unsigned best_pair = 0;
			for (unsigned cc = 0; cc < UMTS_BCH_PERIOD; cc++) {
				unsigned f = 0;
				for (unsigned sl = 0; sl < UMTS_SLOTS_PER_FRAME; sl++) if (g_cnt[cc][sl]) f++;
				cov[cc] = (f >= 15U) ? 'F' : (char)('0' + (f * 9U) / 15U);
			}
			cov[8] = 0;
			for (unsigned cc = 0; cc < UMTS_BCH_PERIOD; cc++) {
				unsigned f0 = 0, f1 = 0, dd = (cc + 1U) & 7U;
				for (unsigned sl = 0; sl < UMTS_SLOTS_PER_FRAME; sl++) {
					if (g_cnt[cc][sl]) f0++;
					if (g_cnt[dd][sl]) f1++;
				}
				unsigned mn = f0 < f1 ? f0 : f1;
				if (mn > best_pair) best_pair = mn;
			}
			P("  [mib span %d] fm8 fill[%s] best-pair %u/15\n", used, cov, best_pair);
		}
		if (used % 20 == 0) mib_consistency(used);   /* periodic folding-model check */

		uint8_t tb[UMTS_BCH_TB_BITS]; unsigned rot;
		for (unsigned cc = 0; cc < UMTS_BCH_PERIOD; cc++)
			if (mib_try_pair(cc, tb, &rot)) {
				P("  MIB decode: frame pair (%u,%u mod 8), rotation %u*90deg, %d spans\n",
				  cc, (cc + 1) & 7U, rot, used);
				mib_report(tb);
				return 1;
			}
		/* Decode failed: once coverage is good enough (a fully-covered pair, or a
		 * near-covered one after a span budget), dump the best pair's averaged soft
		 * bits once for offline decode-chain analysis, zero-filling any gaps, and
		 * stop. A handful of erased 18-bit slots is well within the rate-1/2 code. */
		{
			unsigned best_c = 0, best_mn = 0;
			for (unsigned cc = 0; cc < UMTS_BCH_PERIOD; cc++) {
				unsigned dd = (cc + 1U) & 7U, f0 = 0, f1 = 0;
				for (unsigned sl = 0; sl < UMTS_SLOTS_PER_FRAME; sl++) {
					if (g_cnt[cc][sl]) f0++;
					if (g_cnt[dd][sl]) f1++;
				}
				unsigned mn = f0 < f1 ? f0 : f1;
				if (mn > best_mn) { best_mn = mn; best_c = cc; }
			}
			if (used >= 150 && best_mn >= 13U) {
				P("  best pair (%u,%u) min-cover %u/15 after %d spans - dumping all 8 frames.\n",
				  best_c, (best_c + 1U) & 7U, best_mn, used);
				mib_dump_all();
				P("  MIBDUMP END (%d spans)\n", used);
				return 0;
			}
		}
	}
	P("  MIB: no frame pair decoded after %d spans.\n", used);
	mib_consistency(used);
	P("  re-run `mib` for more coverage.\n");
	return 0;
}

static void cmd_mib(int raw, uint32_t mhz)
{
	int rc = esp_sdr_set_freq(mhz ? mhz : DEFAULT_MHZ);
	g_mib_rawdump = raw;
	P("tuned %u MHz (rc=%d); full search then BCH assembly%s...\n",
	  (unsigned)esp_sdr_get_freq(), rc, raw ? " (per-span raw dump)" : "");
	if (cell_search() && (sch_search(), g_scode)) {
		P("  assembling the BCH across MIB repetitions (scrambling code %u)...\n", g_scode / 16U);
		mib_collect();
	} else {
		P("  cell not identified - can't decode the BCH.\n");
	}
	g_mib_rawdump = 0;
}

static void fold_phase(const struct esp_sdr_rx_span *span, int phase)
{
	stream_fold(span, phase);
	float ratio; uint32_t bm = fold_local(&ratio);
	P("  phase %d: peak/mean=%.2f at slot-phase %4u/2560\n", phase, ratio, (unsigned)bm);
}

/* One-span diagnostic: signal power (confirms gain/presence) then the PSC fold at
 * both half-chip decimation phases (confirms timing phase and single-span peak). */
static void cmd_diag(void)
{
	struct esp_sdr_rx_span span;
	int rc = esp_sdr_rx_capture_span_at(ESP_SDR_RATE_16MSPS, SPAN, 0, 5000, NULL, NULL, &span);
	if (rc != 0) { P("capture failed (%d)\n", rc); return; }
	/* RMS of the raw IQ, and the fraction of samples near clipping (|.|>480). */
	double p = 0.0; uint32_t clip = 0;
	for (uint32_t off = 0; off < span.count; off += WBLK) {
		uint32_t c = span.count - off; if (c > WBLK) c = WBLK;
		esp_sdr_rx_span_copy(&span, off, c, g_wblk);
		for (uint32_t i = 0; i < c; i++) {
			int iq = esp_sdr_rx_i(g_wblk[i]), qq = esp_sdr_rx_q(g_wblk[i]);
			p += (double)iq * iq + (double)qq * qq;
			if (iq > 480 || iq < -480 || qq > 480 || qq < -480) clip++;
		}
	}
	P("diag: %u samples, RMS=%.1f (of 512 full-scale), clip=%.2f%%\n",
	  (unsigned)span.count, sqrt(p / (2.0 * span.count)), 100.0 * clip / span.count);
	fold_phase(&span, 0);
	fold_phase(&span, 1);
}

static void cmd_umts(char **w, int n)
{
	uint32_t mhz = (n == 2) ? (uint32_t)atoi(w[1]) : DEFAULT_MHZ;
	int rc = esp_sdr_set_freq(mhz);
	P("tuned %u MHz (rc=%d, residual %ld Hz); searching...\n",
	  (unsigned)esp_sdr_get_freq(), rc, (long)esp_sdr_get_lo_residual_hz());
	if (cell_search()) sch_search();
}

static bool run(char **w, int n)
{
	if (!strcmp(w[0], "umts") && n <= 2) cmd_umts(w, n);
	else if (!strcmp(w[0], "mib")) cmd_mib(0, n >= 2 ? (uint32_t)atoi(w[1]) : 0);
	else if (!strcmp(w[0], "mibraw")) cmd_mib(1, n >= 2 ? (uint32_t)atoi(w[1]) : 0);
	else if (!strcmp(w[0], "diag")) cmd_diag();
	else if (!strcmp(w[0], "freq") && n == 2) P("freq %u MHz: %d\n", (unsigned)atoi(w[1]), esp_sdr_set_freq((uint32_t)atoi(w[1])));
	else if (!strcmp(w[0], "gain") && n == 2) P("gain %s: %d\n", w[1], esp_sdr_rx_set_gain(atoi(w[1])));
	else if (!strcmp(w[0], "ppb") && n == 2) P("ppb %s: %d\n", w[1], esp_sdr_set_freq_corr_ppb(atoi(w[1])));
	else if (!strcmp(w[0], "heap"))
		P("heap int_free=%u dma_free=%u dma_largest=%u spiram_free=%u stack_unused=%u\n",
		  (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
		  (unsigned)heap_caps_get_free_size(MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL),
		  (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL),
		  (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM),
		  (unsigned)uxTaskGetStackHighWaterMark(NULL));
	else return false;
	return true;
}

static int no_sim(const char *hex, size_t len) { (void)hex; (void)len; return -1; }
static bool sim_none(void) { return false; }
static const char *sim_clear(void) { return "no SIM in this firmware"; }

static void umts_task(void *arg)
{
	(void)arg;
	P("umts_scan %s idf %s reset=%d (receive only)\n", build_stamp, IDF_VER, (int)esp_reset_reason());
	umts_resamp_init();
	umts_rrc_init();
	P("pre-init DMA: free=%u largest=%u (ring needs ~65472)\n",
	  (unsigned)heap_caps_get_free_size(MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL),
	  (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL));
	/* Bring the radio (WiFi PHY) up FIRST so its driver gets its static buffers,
	 * then take what's left for our streaming buffers. */
	int rc = esp_sdr_init();
	if (rc == 0) P("post-init internal heap: free=%u largest=%u\n",
		       (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
		       (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));
	if (rc == 0) rc = esp_sdr_rx_set_lpf(0);
	if (rc == 0) rc = esp_sdr_rx_set_gain(10); /* the cabled lab cell clips the ADC above ~15 */
	if (rc == 0) rc = alloc_bufs();
	if (rc != 0) P("umts_scan: start failed (%d)\n", rc);
	else P("umts_scan: ready. Commands: umts [MHz] (default %u), mib, mibraw, diag, freq <MHz>, gain <n>, ppb <n>, heap\n",
	       DEFAULT_MHZ);
	static const struct lab_shell shell = {build_stamp, no_sim, sim_none, sim_clear, run};
	lab_shell_run(&shell);
}

void app_main(void)
{
	sdr_os_init();
	esp_log_set_vprintf(sdr_console_vprintf);
	if (xTaskCreatePinnedToCore(umts_task, "umts", 8192, NULL, 5, NULL, UMTS_CORE) != pdPASS)
		P("umts_scan: no memory for the task\n");
}
