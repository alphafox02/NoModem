/* SPDX-License-Identifier: GPL-3.0-or-later */
/* WCDMA BCH receive chain. See umts_bch.h. Decode: 2nd de-interleave each radio
 * frame, undo the 1st interleave (even/odd merge) to the 540 coded bits, soft
 * Viterbi (rate 1/2, K=9, 25.212 4.2.3.1 G0=0561 G1=0753, zero-terminated), then
 * the 16-bit CRC (25.212 4.2.1, g = D^16+D^12+D^5+1). */

#include "umts/umts_bch.h"
#include <string.h>

/* 25.212 4.2.11 table 7: 2nd-interleaving inter-column permutation (30 columns). */
static const uint8_t INTER2[30] = {
	0, 20, 10, 5, 15, 25, 3, 13, 23, 8, 18, 28, 1, 11, 21,
	6, 16, 26, 4, 14, 24, 19, 9, 29, 12, 2, 7, 22, 27, 17
};

/* rate-1/2 K=9 generators, 9-bit window with the newest bit at bit 8. */
#define G0 0x171u /* 0561 octal */
#define G1 0x1EBu /* 0753 octal */

static int par9(uint32_t v) { v &= 0x1FFu; v ^= v >> 8; v ^= v >> 4; v ^= v >> 2; v ^= v >> 1; return (int)(v & 1u); }

/* ---- CRC-16 (remainder serialized LSB first after MSB-first input, poly 0x1021, init 0), 25.212 4.2.1 ---- */
static uint16_t crc16(const uint8_t *b, int n)
{
	uint16_t r = 0;
	for (int i = 0; i < n; i++) {
		int in = ((r >> 15) & 1) ^ (b[i] & 1);
		r = (uint16_t)(r << 1);
		if (in) r ^= 0x1021u;
	}
	return r;
}

void umts_bch_crc_append(const uint8_t *tb, uint8_t *out262)
{
	memcpy(out262, tb, UMTS_BCH_TB_BITS);
	uint16_t c = crc16(tb, (int)UMTS_BCH_TB_BITS);
	for (int j = 0; j < 16; j++) out262[UMTS_BCH_TB_BITS + j] = (uint8_t)((c >> j) & 1);
}

int umts_bch_crc_check(const uint8_t *b262)
{
	uint16_t c = crc16(b262, (int)UMTS_BCH_TB_BITS);
	for (int j = 0; j < 16; j++)
		if ((int)((c >> j) & 1) != b262[UMTS_BCH_TB_BITS + j]) return 0;
	return 1;
}

/* ---- convolutional encoder (host round-trip only) ---- */
static void conv_encode(const uint8_t *in, int ninfo, uint8_t *out)
{
	uint32_t state = 0; int o = 0;
	for (int i = 0; i < ninfo + 8; i++) {
		uint32_t u = (i < ninfo) ? (in[i] & 1u) : 0u;
		uint32_t w = (u << 8) | state;
		out[o++] = (uint8_t)par9(w & G0);
		out[o++] = (uint8_t)par9(w & G1);
		state = (w >> 1) & 0xFFu;
	}
}

void umts_bch_encode(const uint8_t *tb, uint8_t *f0, uint8_t *f1)
{
	uint8_t b[262];
	umts_bch_crc_append(tb, b);
	uint8_t coded[UMTS_BCH_TTI_BITS];
	conv_encode(b, 262, coded); /* 262 + 8 tail -> 270 in, 540 out */
	/* 1st interleave (2 columns, perm {0,1}): frame-in 0 = even coded, 1 = odd */
	uint8_t fin0[UMTS_BCH_FRAME_BITS], fin1[UMTS_BCH_FRAME_BITS];
	for (unsigned r = 0; r < UMTS_BCH_FRAME_BITS; r++) { fin0[r] = coded[2 * r]; fin1[r] = coded[2 * r + 1]; }
	/* 2nd interleave each frame (9x30, read columns in INTER2 order) */
	for (int pc = 0; pc < 30; pc++)
		for (int r = 0; r < 9; r++) {
			f0[pc * 9 + r] = fin0[r * 30 + INTER2[pc]];
			f1[pc * 9 + r] = fin1[r * 30 + INTER2[pc]];
		}
}

/* ---- decode ---- */
/* undo 2nd interleaving: x[r*30 + INTER2[pc]] = y[pc*9 + r] */
static void deint2(const float *y, float *x)
{
	for (int pc = 0; pc < 30; pc++)
		for (int r = 0; r < 9; r++)
			x[r * 30 + INTER2[pc]] = y[pc * 9 + r];
}

/* soft Viterbi, 256 states, 270 terminated steps. Soft convention: bit 0 -> +,
 * bit 1 -> -; branch metric is correlation with the expected +-1 symbols.
 *
 * Traceback stores one DECISION BIT per (step, next-state) rather than a full
 * predecessor byte: 270*256 bits = 8.6 KB, not 67 KB (which matters a lot on the
 * ESP32-S31, where a 67 KB static would crowd out the DMA ring). A next state ns
 * has exactly two predecessors s whose only difference is bit 0; ns fixes s>>1
 * (ns & 0x7F) and the input bit (ns >> 7), so the stored bit = s & 0 picks which
 * predecessor survived and recovers s = ((ns & 0x7F) << 1) | bit. */
static uint32_t s_dec[UMTS_BCH_FRAME_BITS][8]; /* 256 decision bits per step */
static float s_pm[256], s_npm[256];
static void viterbi(const float *coded, uint8_t *out)
{
	for (int s = 0; s < 256; s++) s_pm[s] = (s == 0) ? 0.0f : -1e30f;
	for (unsigned t = 0; t < UMTS_BCH_FRAME_BITS; t++) {
		float v0 = coded[2 * t], v1 = coded[2 * t + 1];
		for (int s = 0; s < 256; s++) s_npm[s] = -1e30f;
		for (int w = 0; w < 8; w++) s_dec[t][w] = 0;
		for (int s = 0; s < 256; s++) {
			if (s_pm[s] <= -1e29f) continue;
			for (uint32_t u = 0; u < 2; u++) {
				uint32_t w = (u << 8) | (uint32_t)s;
				int e0 = par9(w & G0), e1 = par9(w & G1);
				float bm = v0 * (1 - 2 * e0) + v1 * (1 - 2 * e1);
				int ns = (int)((w >> 1) & 0xFFu);
				float cand = s_pm[s] + bm;
				if (cand > s_npm[ns]) {
					s_npm[ns] = cand;
					s_dec[t][ns >> 5] = (s_dec[t][ns >> 5] & ~(1u << (ns & 31)))
							    | ((uint32_t)(s & 1) << (ns & 31));
				}
			}
		}
		memcpy(s_pm, s_npm, sizeof(s_pm));
	}
	int state = 0; /* zero-terminated */
	for (int t = (int)UMTS_BCH_FRAME_BITS - 1; t >= 0; t--) {
		out[t] = (uint8_t)((state >> 7) & 1); /* input bit = top bit of the state we are in */
		int bit = (int)((s_dec[t][state >> 5] >> (state & 31)) & 1u);
		state = ((state & 0x7F) << 1) | bit;  /* recover predecessor */
	}
}

int umts_bch_decode(const float *f0, const float *f1, uint8_t *tb)
{
	float x0[UMTS_BCH_FRAME_BITS], x1[UMTS_BCH_FRAME_BITS], coded[UMTS_BCH_TTI_BITS];
	deint2(f0, x0);
	deint2(f1, x1);
	for (unsigned r = 0; r < UMTS_BCH_FRAME_BITS; r++) { coded[2 * r] = x0[r]; coded[2 * r + 1] = x1[r]; }
	uint8_t dec[UMTS_BCH_FRAME_BITS];
	viterbi(coded, dec);
	if (!umts_bch_crc_check(dec)) return 0;
	memcpy(tb, dec, UMTS_BCH_TB_BITS);
	return 1;
}

int umts_bch_decode_either(const float *fa, const float *fb, uint8_t *tb, int *swapped)
{
	if (umts_bch_decode(fa, fb, tb)) { if (swapped) *swapped = 0; return 1; }
	if (umts_bch_decode(fb, fa, tb)) { if (swapped) *swapped = 1; return 1; }
	return 0;
}

/* SFN-aware decode. OpenBTS (and 3GPP) put sfn_Prime - the SFN/2 of the TTI - in the
 * first ~12 bits of every BCH block, so when the receiver folds the MIB across its
 * 8-frame repetitions the coded bits that depend on sfn_Prime differ between
 * repetitions and corrupt the fold; only the payload-dependent coded bits (the vast
 * majority) survive. We erase the first @p E de-interleaved positions of each radio
 * frame (the coded pairs that can depend on sfn_Prime), Viterbi-decode the rest, then
 * recover sfn_Prime as the unique 12-bit value that makes the CRC consistent. Writes
 * tb[246] and *sfn. @return 1 on a unique CRC solution. See umts_bch_decode_sfn_stable
 * for the robust wrapper. */
int umts_bch_decode_sfn(const float *f0, const float *f1, uint8_t *tb, unsigned *sfn, int E)
{
	float x0[UMTS_BCH_FRAME_BITS], x1[UMTS_BCH_FRAME_BITS], coded[UMTS_BCH_TTI_BITS];
	deint2(f0, x0);
	deint2(f1, x1);
	for (int i = 0; i < E && i < (int)UMTS_BCH_FRAME_BITS; i++) { x0[i] = 0.0f; x1[i] = 0.0f; }
	for (unsigned r = 0; r < UMTS_BCH_FRAME_BITS; r++) { coded[2 * r] = x0[r]; coded[2 * r + 1] = x1[r]; }
	uint8_t dec[UMTS_BCH_FRAME_BITS];
	viterbi(coded, dec);
	/* sfn_Prime is the FIRST 11 bits of the TB (0..2047; SFN = 2*sfn_Prime); bit 11
	 * onward is the payload CHOICE, so search 11 bits only, never bit 11. */
	int found = -1, nmatch = 0;
	for (int s = 0; s < 2048; s++) {
		uint8_t t[UMTS_BCH_TB_BITS];
		for (int i = 0; i < 11; i++) t[i] = (uint8_t)((s >> (10 - i)) & 1);
		for (int i = 11; i < (int)UMTS_BCH_TB_BITS; i++) t[i] = dec[i];
		uint16_t c = crc16(t, (int)UMTS_BCH_TB_BITS);
		int ok = 1;
		for (int i = 0; i < 16; i++)
			if ((int)((c >> i) & 1) != dec[UMTS_BCH_TB_BITS + i]) { ok = 0; break; }
		if (ok) { found = s; if (++nmatch > 1) break; }
	}
	if (nmatch != 1) return 0;
	for (int i = 0; i < 11; i++) tb[i] = (uint8_t)((found >> (10 - i)) & 1);
	for (int i = 11; i < (int)UMTS_BCH_TB_BITS; i++) tb[i] = dec[i];
	if (sfn) *sfn = (unsigned)found;
	return 1;
}

/* Robust SFN-aware decode: a genuine decode yields the SAME (sfn_Prime, transport
 * block) for every erase width; a 16-bit-CRC false positive does not. Require
 * agreement across E in {14,16,18,20}. @return 1 only if all four agree. */
int umts_bch_decode_sfn_stable(const float *f0, const float *f1, uint8_t *tb, unsigned *sfn)
{
	static const int Es[4] = {14, 16, 18, 20};
	uint8_t ref[UMTS_BCH_TB_BITS]; unsigned refsfn = 0;
	for (int e = 0; e < 4; e++) {
		uint8_t t2[UMTS_BCH_TB_BITS]; unsigned s2 = 0;
		if (!umts_bch_decode_sfn(f0, f1, t2, &s2, Es[e])) return 0;
		if (e == 0) { memcpy(ref, t2, UMTS_BCH_TB_BITS); refsfn = s2; }
		else if (s2 != refsfn || memcmp(ref, t2, UMTS_BCH_TB_BITS)) return 0;
	}
	memcpy(tb, ref, UMTS_BCH_TB_BITS);
	if (sfn) *sfn = refsfn;
	return 1;
}
