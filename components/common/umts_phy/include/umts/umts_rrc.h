/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Root-raised-cosine matched filter for the WCDMA UE (3GPP 25.101: chip pulse
 * shaping is RRC with roll-off alpha = 0.22). Runs at 7.68 Msps (2 samples/chip,
 * Nos=2) to match umts_resamp's output; a decimate-by-2 then hands the best
 * half-chip phase to the chip-rate cell-search correlators. */

#ifndef UMTS_UMTS_RRC_H_
#define UMTS_UMTS_RRC_H_

#include <stdint.h>
#include "umts/umts_sync.h" /* umts_cf */

#ifdef __cplusplus
extern "C" {
#endif

#define UMTS_RRC_ALPHA 0.22
#define UMTS_RRC_NOS 2U            /* samples per chip at 7.68 Msps */
#define UMTS_RRC_SPAN_CHIPS 10U    /* filter half-span, each side */
#define UMTS_RRC_NTAPS (2U * UMTS_RRC_NOS * UMTS_RRC_SPAN_CHIPS + 1U) /* 41 */

/** Build the unit-energy RRC taps. Call once (after umts_resamp_init is fine). */
void umts_rrc_init(void);

/** Matched-filter @p nin samples (7.68 Msps) in @p in to @p out (same rate),
 *  valid convolution. Returns nout = nin - NTAPS + 1 (0 if nin too small). */
uint32_t umts_rrc_run(const umts_cf *in, uint32_t nin, umts_cf *out, uint32_t out_cap);

/** The RRC taps (UMTS_RRC_NTAPS), for the streaming front end. Valid after
 *  umts_rrc_init(). */
const float *umts_rrc_taps(void);

/** Decimate by 2 taking @p phase (0 or 1): out[i] = in[2*i + phase]. Returns the
 *  number of chip-rate samples written. The cell-search front-end runs slot sync
 *  on both phases and keeps the one with the higher peak/mean. */
uint32_t umts_decimate2(const umts_cf *in, uint32_t nin, unsigned int phase,
			umts_cf *out, uint32_t out_cap);

#ifdef __cplusplus
}
#endif

#endif /* UMTS_UMTS_RRC_H_ */
