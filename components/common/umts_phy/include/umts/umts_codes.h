/* SPDX-License-Identifier: GPL-3.0-or-later */
/* WCDMA (UTRA FDD) synchronisation and scrambling codes, 3GPP TS 25.213.
 *
 * Portable C, no IDF dependency: the same object builds for the ESP32-S31 and
 * for the host test (components/umts_phy/test). Chips are returned as separate
 * signed real/imaginary arrays (values in {-1,+1}); a QPSK chip is (re + j*im).
 */

#ifndef UMTS_UMTS_CODES_H_
#define UMTS_UMTS_CODES_H_

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Chips in one primary/secondary synchronisation code (25.213 sec 5.2.3). */
#define UMTS_SYNC_CHIPS 256U

/** Chip rate and frame geometry (25.213 / 25.211). */
#define UMTS_CHIP_RATE_HZ 3840000U
#define UMTS_CHIPS_PER_SLOT 2560U
#define UMTS_SLOTS_PER_FRAME 15U
#define UMTS_CHIPS_PER_FRAME (UMTS_CHIPS_PER_SLOT * UMTS_SLOTS_PER_FRAME) /* 38400 */

/** Number of distinct Secondary Synchronisation Codes (25.213 sec 5.2.3.2). */
#define UMTS_NUM_SSC 16U

/** Primary Synchronisation Code (common to every cell). Fills 256 chips.
 *  @p re,@p im: caller buffers of UMTS_SYNC_CHIPS each, written with {-1,+1}. */
void umts_psc(int8_t *re, int8_t *im);

/** Secondary Synchronisation Code @p k (0..15). Fills 256 chips as above. */
void umts_ssc(unsigned int k, int8_t *re, int8_t *im);

/** Downlink complex scrambling code @p n (25.213 sec 5.2.2), @p len chips from
 *  the frame start, written to @p re/@p im as {-1,+1}. Gold code from two 18-bit
 *  LFSRs; generated with O(1) memory (the I/Q decorrelation shift is produced by
 *  a second LFSR copy run 131072 chips ahead), so it is usable on-chip. Primary
 *  scrambling codes are n = 16 * k for k in 0..511. */
void umts_dl_scramble(uint32_t n, uint32_t len, int8_t *re, int8_t *im);

/** As umts_dl_scramble but for @p len chips starting @p start chips into the
 *  frame (0..38399), e.g. start = slot * UMTS_CHIPS_PER_SLOT for one slot's code.
 *  Advances the LFSRs to the phase - still O(1) memory, no frame buffer. */
void umts_dl_scramble_at(uint32_t n, uint32_t start, uint32_t len, int8_t *re, int8_t *im);

#ifdef __cplusplus
}
#endif

#endif /* UMTS_UMTS_CODES_H_ */
