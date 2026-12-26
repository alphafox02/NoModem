/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Front-end rate conversion for the WCDMA UE: the esp_sdr capture runs at
 * 16 Msps and the chip rate is 3.84 Mcps. A pulse-shaped WCDMA signal (RRC
 * roll-off 0.22) occupies ~4.7 MHz, so the receiver works at 2 samples/chip =
 * 7.68 Msps, not 1. 16 -> 7.68 is exactly 12/25, so this is an exact rational
 * L/M = 12/25 polyphase FIR resampler (no fractional drift): 25 input samples
 * -> 12 output half-chips. An RRC matched filter then shapes the band and the
 * cell-search correlators decimate to 1 sample/chip at the best phase. */

#ifndef UMTS_UMTS_RESAMP_H_
#define UMTS_UMTS_RESAMP_H_

#include <stdint.h>
#include "umts/umts_sync.h" /* umts_cf */

#ifdef __cplusplus
extern "C" {
#endif

#define UMTS_RESAMP_L 12U          /* 16 Msps * 12/25 = 7.68 Msps (2 samples/chip) */
#define UMTS_RESAMP_M 25U
#define UMTS_RESAMP_TAPS_PER_PHASE 10U
#define UMTS_RESAMP_PROTO_LEN (UMTS_RESAMP_L * UMTS_RESAMP_TAPS_PER_PHASE) /* 120 */

/** Build the polyphase prototype (windowed-sinc, cutoff 1.92 MHz). Call once. */
void umts_resamp_init(void);

/** Resample @p nin complex samples at 16 Msps in @p in to chip-rate in @p out.
 *  Writes up to @p out_cap chips; returns the number produced. The first
 *  (TAPS_PER_PHASE-1) input samples prime the filter history. */
uint32_t umts_resamp_run(const umts_cf *in, uint32_t nin, umts_cf *out, uint32_t out_cap);

/** The polyphase prototype (UMTS_RESAMP_PROTO_LEN taps), for the streaming
 *  front end. Valid after umts_resamp_init(). */
const float *umts_resamp_proto(void);

#ifdef __cplusplus
}
#endif

#endif /* UMTS_UMTS_RESAMP_H_ */
