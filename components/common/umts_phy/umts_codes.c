/* SPDX-License-Identifier: GPL-3.0-or-later */
/* WCDMA synchronisation and scrambling codes, 3GPP TS 25.213. See umts_codes.h.
 * Validated against the host prototypes in scripts/lab (psc/ssc/scrambling). */

#include "umts/umts_codes.h"

/* 25.213 sec 5.2.3: the 16-chip generator sequence, common to PSC and SSC. */
static const int8_t A16[16] = {1, 1, 1, 1, 1, 1, -1, -1, 1, -1, 1, -1, 1, -1, -1, 1};

void umts_psc(int8_t *re, int8_t *im)
{
	/* Cpsc = (1+j) * <a,a,a,-a,-a,a,-a,-a,a,a,a,-a,a,-a,a,a> (25.213 5.2.3.1). */
	static const int8_t blk[16] = {1, 1, 1, -1, -1, 1, -1, -1, 1, 1, 1, -1, 1, -1, 1, 1};
	for (unsigned int b = 0; b < 16U; b++)
		for (unsigned int i = 0; i < 16U; i++) {
			int8_t v = (int8_t)(blk[b] * A16[i]);
			re[b * 16U + i] = v;   /* (1+j)*v -> real = v */
			im[b * 16U + i] = v;   /*            imag = v */
		}
}

void umts_ssc(unsigned int k, int8_t *re, int8_t *im)
{
	/* b = <x1..x8, -x9..-x16>; z = <b,b,b,-b,b,b,-b,-b,b,-b,b,-b,-b,-b,-b,-b>;
	 * SSC_k = (1+j) * (h_m . z), m = 16*(k-1), h_m the m-th Hadamard row (25.213 5.2.3.2). */
	static const int8_t zsign[16] = {1, 1, 1, -1, 1, 1, -1, -1, 1, -1, 1, -1, -1, -1, -1, -1};
	int8_t b[16];
	for (unsigned int i = 0; i < 8U; i++) {
		b[i] = A16[i];
		b[i + 8U] = (int8_t)(-A16[i + 8U]);
	}
	unsigned int m = 16U * k; /* k is 0-based here (code index 0..15) */
	for (unsigned int i = 0; i < UMTS_SYNC_CHIPS; i++) {
		int8_t zi = (int8_t)(zsign[i >> 4] * b[i & 15U]);
		/* Hadamard (Sylvester) element h_m(i) = (-1)^popcount(m & i) */
		unsigned int p = m & i, bits = 0;
		while (p) { bits ^= 1U; p &= p - 1U; }
		int8_t h = bits ? -1 : 1;
		int8_t v = (int8_t)(h * zi);
		re[i] = v;
		im[i] = v;
	}
}

/* 18-bit Fibonacci LFSRs over GF(2), period 2^18-1 (25.213 5.2.2).
 * State bit j holds sequence element [i+j]; the current output is bit 0. */
#define LFSR_SHIFT 131072U /* 2^17, the I/Q decorrelation offset */

static inline uint32_t x_step(uint32_t s) /* x: X^18 + X^7 + 1 */
{
	uint32_t nb = ((s >> 7) ^ s) & 1U;
	return (s >> 1) | (nb << 17);
}
static inline uint32_t y_step(uint32_t s) /* y: X^18 + X^10 + X^7 + X^5 + 1 */
{
	uint32_t nb = ((s >> 10) ^ (s >> 7) ^ (s >> 5) ^ s) & 1U;
	return (s >> 1) | (nb << 17);
}
static uint32_t x_advance(uint32_t s, uint32_t k)
{
	while (k--) s = x_step(s);
	return s;
}
static uint32_t y_advance(uint32_t s, uint32_t k)
{
	while (k--) s = y_step(s);
	return s;
}

void umts_dl_scramble(uint32_t n, uint32_t len, int8_t *re, int8_t *im)
{
	/* Four LFSR copies: x at phase n and n+SHIFT, y at phase 0 and SHIFT.
	 * zr(i) = x(i+n) ^ y(i);  zi(i) = x(i+n+SHIFT) ^ y(i+SHIFT). */
	const uint32_t x_init = 1U;            /* x(0)=1, x(1..17)=0 */
	const uint32_t y_init = 0x3FFFFU;      /* y(0..17)=1 */
	uint32_t xa = x_advance(x_init, n);
	uint32_t xb = x_advance(x_init, n + LFSR_SHIFT);
	uint32_t ya = y_init;
	uint32_t yb = y_advance(y_init, LFSR_SHIFT);
	for (uint32_t i = 0; i < len; i++) {
		uint32_t zr = (xa ^ ya) & 1U;
		uint32_t zi = (xb ^ yb) & 1U;
		re[i] = zr ? -1 : 1;
		im[i] = zi ? -1 : 1;
		xa = x_step(xa);
		xb = x_step(xb);
		ya = y_step(ya);
		yb = y_step(yb);
	}
}

void umts_dl_scramble_at(uint32_t n, uint32_t start, uint32_t len, int8_t *re, int8_t *im)
{
	/* Same code as umts_dl_scramble but starting @p start chips into the frame:
	 * zr(start+i) = x(start+i+n) ^ y(start+i). The LFSRs are memory-free, so we
	 * just advance each to its phase - no 38400-chip frame buffer on the chip. */
	const uint32_t x_init = 1U;
	const uint32_t y_init = 0x3FFFFU;
	uint32_t xa = x_advance(x_init, n + start);
	uint32_t xb = x_advance(x_init, n + start + LFSR_SHIFT);
	uint32_t ya = y_advance(y_init, start);
	uint32_t yb = y_advance(y_init, start + LFSR_SHIFT);
	for (uint32_t i = 0; i < len; i++) {
		uint32_t zr = (xa ^ ya) & 1U;
		uint32_t zi = (xb ^ yb) & 1U;
		re[i] = zr ? -1 : 1;
		im[i] = zi ? -1 : 1;
		xa = x_step(xa);
		xb = x_step(xb);
		ya = y_step(ya);
		yb = y_step(yb);
	}
}
