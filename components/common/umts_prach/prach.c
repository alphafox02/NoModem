/* SPDX-License-Identifier: AGPL-3.0-or-later */
#include "umts/prach.h"
#include "umts/rach_message.h"
#include <errno.h>
#include <math.h>

/* TS 25.213 section 4.3.3. The preamble uses the real long-code
 * component, a length-16 Hadamard signature and successive pi/2 shifts. */
int prach_chips(unsigned psc, unsigned word, unsigned sig, struct prach_chip *dst)
{
	if (!dst || psc >= 512 || word >= 16 || sig >= 16) return -EINVAL;
	uint32_t x = (1u<<24) | (psc<<4) | word, y = (1u<<25)-1;
	for (unsigned k = 0; k < PRACH_CHIPS; k++) {
		unsigned u = k & sig;
		u ^= u >> 2;
		int a = ((x ^ y ^ u ^ (u>>1)) & 1) ? -1 : 1;
		dst[k].i = ((k ^ (k>>1)) & 1) ? -a : a;
		dst[k].q = (k & 2) ? -a : a;
		x = (x>>1) | (((x ^ (x>>3)) & 1) << 24);
		y = (y>>1) | (((y ^ (y>>1) ^ (y>>2) ^ (y>>3)) & 1) << 24);
	}
	return 0;
}

/* 16 MS/s / 3.84 Mchip/s = 25/6. Root raised cosine, beta .22,
 * support +/-6 chips. Sample 25 is the nominal first chip center. */
static int16_t pulse(int j)
{
	if (j == 0) return 17369;
	if (j < -150 || j > 150) return 0;
	const double b = .22, pi = 3.141592653589793;
	const double t = j / 25., a = 4*b*t;
	double p = (sin(pi*(1-b)*t) + a*cos(pi*(1+b)*t)) / (pi*t*(1-a*a));
	return (int16_t)lround(16384*p);
}
static uint32_t quant(int v, unsigned amp)
{
	int a = v*(int)amp;
	a = (a + (a >= 0 ? 8192 : -8192)) / 16384;
	return (uint32_t)(a < -512 ? -512 : a > 511 ? 511 : a) & 1023u;
}
static void fill_taps(int16_t taps[25][13])
{
	for (int p = 0; p < 25; p++)
		for (int j = 0; j < 13; j++) taps[p][j] = pulse(p+(6-j)*25);
}

int prach_render(const struct prach_chip *chips, unsigned amp, uint32_t *dst, size_t room)
{
	if (!chips || !dst || amp > 200 || !amp) return -EINVAL;
	if (room < PRACH_WORDS) return -ENOSPC;
	int16_t taps[25][13];
	fill_taps(taps);
	for (int n = 0; n < PRACH_WORDS; n++) {
		int base = n*6/25-12;
		const int16_t *h = taps[n*6%25];
		int i = 0, q = 0;
		for (int j = 0; j < 13; j++) {
			if ((unsigned)(base+j) >= PRACH_CHIPS) continue;
			i += h[j]*chips[base+j].i;
			q += h[j]*chips[base+j].q;
		}
		dst[n] = quant(i,amp) | (quant(q,amp)<<10);
	}
	return PRACH_WORDS;
}

int prach_access(unsigned frame, unsigned slot, unsigned sub, unsigned offset)
{
	if (frame >= 4096 || slot >= 15 || sub >= 12 || (offset != 3 && offset != 5)) return -EINVAL;
	/* Five access opportunities per subchannel every 8 frames.
	 * Each access slot spans two radio slots. */
	unsigned aich = ((frame%8)*15 + slot + offset) % 120;
	return aich%24 == 2*sub;
}

/* A slice has no local group delay. Every output sample uses its absolute
 * polyphase position and the chips on both sides of any slice boundary. */
int rach_render_slice(const uint8_t *phase, unsigned amp, size_t first,
                      uint32_t *dst, size_t count)
{
	if (!phase || !dst || !amp || amp > 200) return -EINVAL;
	if (first > RACH_WAVE_WORDS || count > RACH_WAVE_WORDS - first) return -ERANGE;
	if (!count) return 0;
	int16_t taps[25][13];
	fill_taps(taps);
	for (size_t n = 0; n < count; n++) {
		int pos = (int)(first + n) * 6;
		int base = pos / 25 - 12;
		const int16_t *h = taps[pos % 25];
		int i = 0, q = 0;
		for (int j = 0; j < 13; j++) {
			unsigned k = (unsigned)(base + j);
			if (k >= RACH_FRAME_CHIPS) continue;
			unsigned a = phase[k / 4] >> (2 * (k % 4));
			int v = (a & 2) ? -h[j] : h[j];
			if (a & 1) q += v;
			else i += v;
		}
		dst[n] = quant(i, amp) | (quant(q, amp) << 10);
	}
	return (int)count;
}

#include "umts/dpcch.h"

int dpcch_chips(unsigned scrambling,const uint8_t control[15],struct prach_chip *dst,size_t room)
{
    static const uint8_t pilots[15]={62,38,45,36,53,62,60,52,46,63,45,55,52,39,39};
    if (scrambling>=1u<<24 || !control || !dst) return -EINVAL;
    if (room<DPCCH_CHIPS) return -ENOSPC;
    for (unsigned s=0;s<15;s++) if (control[s]>15) return -EINVAL;
    uint32_t x=(1u<<24)|scrambling,y=(1u<<25)-1;
    unsigned other=0;
    for (unsigned k=0;k<DPCCH_CHIPS;k++) {
        unsigned slot=k/2560;
        unsigned bits=(pilots[slot]<<4)|control[slot];
        int symbol=(bits&(1u<<(9-(k/256)%10))) ? -1 : 1;
        if (!(k&1)) other=__builtin_parity((x&0x040090)^(y&0x020050));
        int real=((x^y)&1) ? -1 : 1;
        int imag=(other^(k&1)) ? -real : real;
        /* Control only, Cch,256,0 has unit chips on the Q branch. */
        dst[k].i=-symbol*imag;
        dst[k].q=symbol*real;
        x=(x>>1)|(((x^(x>>3))&1)<<24);
        y=(y>>1)|(((y^(y>>1)^(y>>2)^(y>>3))&1)<<24);
    }
    return 0;
}

int dpcch_render(const struct prach_chip *chips,unsigned amp,unsigned first,uint32_t *dst,size_t count)
{
    if (!chips || !dst || !amp || amp>200) return -EINVAL;
    if (first>DPCCH_WORDS || count>DPCCH_WORDS-first) return -ERANGE;
    int16_t taps[25][13];
    fill_taps(taps);
    for (unsigned n=0;n<count;n++) {
        unsigned position=(first+n)*6;
        const int16_t *h=taps[position%25];
        unsigned k=(position/25+DPCCH_CHIPS-6)%DPCCH_CHIPS;
        int i=0,q=0;
        for (unsigned j=0;j<13;j++) {
            i+=chips[k].i*h[j];
            q+=chips[k].q*h[j];
            if (++k==DPCCH_CHIPS) k=0;
        }
        dst[n]=quant(i,amp)|(quant(q,amp)<<10);
    }
    return (int)count;
}
