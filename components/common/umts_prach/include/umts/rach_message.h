// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
#include <stdint.h>
#include <stddef.h>
#ifdef __cplusplus
extern "C" {
#endif

/* Lab SIB5 profile, TFCI 0. One 256-bit transport block per 10 ms.
 * Input is packed MSB first, output packs four phase indices per byte,
 * earliest in the low two bits. 0,1,2,3 stand for +I,+Q,-I,-Q. */
enum { RACH_TB_BYTES=32, RACH_DATA_BITS=600, RACH_FRAME_CHIPS=38400,
       RACH_PHASE_BYTES=RACH_FRAME_CHIPS/4,
       RACH_WAVE_DELAY=25, RACH_WAVE_WORDS=160000+2*RACH_WAVE_DELAY };
int rach_message(unsigned psc, unsigned word, unsigned sig, const uint8_t *tb,
                 size_t bytes, uint8_t *phase, size_t room);
/* Render count 16 MS/s samples starting at absolute sample first, including
 * the outer filter edges. phase must contain RACH_PHASE_BYTES. Amplitude
 * scales a unit chip on either axis. Output is signed I10 | Q10 << 10.
 * No RF operations. Returns the word count or a negative errno. */
int rach_render_slice(const uint8_t *phase, unsigned amp, size_t first,
                      uint32_t *dst, size_t count);
/* Experimental lab erasure model. Each slice retains its absolute
 * position in the full waveform. Gaps are silent, never concatenated. */
enum { RACH_SLICES=8, RACH_SLICE_MAX=15200 };
struct rach_slice { uint32_t first, count; };
int rach_slice_plan(unsigned index, struct rach_slice *slice);
#ifdef __cplusplus
}
#endif
