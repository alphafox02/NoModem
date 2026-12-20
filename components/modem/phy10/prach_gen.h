/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The 10 MHz PRACH preamble generator (prach_gen.c). Plain C: it also builds on a PC for the checks against
 * srsRAN. */
#ifndef PRACH_GEN_H
#define PRACH_GEN_H

#include <stdint.h>

/* The preamble's DAC words and its period at 11.52 MS/s. The S3 plays at 40 MS/s (resample 125/36); the
 * ESP32-S31 at 16 MS/s (25/18), which keeps the 903.125 us format-0 duration in 14450 words and fits the
 * reserved 31744-word playback window. The 11.52 MS/s grid is the same either way. PRACH_GEN_TAPS is the one-sided
 * resampler filter (10*up + 1 taps). */
#if CONFIG_IDF_TARGET_ESP32S31
#define PRACH_GEN_WORDS 14450U
#define PRACH_GEN_TAPS 251
#else /* ESP32-S3 and the PC checks against srsRAN both keep 40 MS/s */
#define PRACH_GEN_WORDS 36125U
#define PRACH_GEN_TAPS 1251
#endif
#define PRACH_GEN_GRID 9216U

/* The work area (on the chip, the contiguous TX staging window). */
struct prach_work {
	float tw[2 * 839];		/* exp(-j 2 pi i / 839) */
	float zc[2 * 839];		/* the DFT of the shifted root sequence */
	float fft[2 * 1024];
	float taps[PRACH_GEN_TAPS];	/* the resampler's filter, one side */
	float s[2 * PRACH_GEN_GRID];	/* one period at 11.52 MS/s */
	uint32_t block[1024];
};

/* The format 0 preamble `rapid` of logical root `root`, zero correlation zone `zcz` (unrestricted set), at RB 7
 * of 50, as DAC words: emit gets them in order, up to 1024 at a time. Stops at emit's first nonzero return and
 * returns it. */
int prach_gen(struct prach_work *w, unsigned root, unsigned zcz, unsigned rapid,
	      int (*emit)(const uint32_t *words, unsigned count, void *arg), void *arg);

#endif
