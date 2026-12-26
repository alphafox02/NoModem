/* SPDX-License-Identifier: GPL-3.0-or-later */
/* WCDMA BCH (Broadcast Channel) receive chain, 3GPP TS 25.212 / 25.211.
 *
 * The BCH is carried on the P-CCPCH: fixed SF=256 code Cch,256,1, the cell's
 * primary scrambling code, 18 bits per slot (the first 256-chip symbol of each
 * slot is the SCH and is not P-CCPCH), so 15*18 = 270 bits per 10 ms radio frame.
 * One BCH transport block spans a 20 ms TTI = 2 radio frames = 540 coded bits:
 *   246-bit transport block + 16-bit CRC = 262, + 8 tail -> rate-1/2 conv = 540.
 *
 * This header is the decode side: hand it the 2 radio frames of soft bits (in
 * transmit order, as despread off the P-CCPCH) and it de-interleaves, Viterbi-
 * decodes and checks the CRC, yielding the 246-bit transport block. An encoder is
 * included for the host round-trip test. Portable C, single-precision soft bits. */

#ifndef UMTS_UMTS_BCH_H_
#define UMTS_UMTS_BCH_H_

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define UMTS_BCH_TB_BITS   246U   /* transport block (the System Information payload) */
#define UMTS_BCH_CRC_BITS   16U
#define UMTS_BCH_FRAME_BITS 270U  /* P-CCPCH bits per 10 ms radio frame */
#define UMTS_BCH_TTI_BITS  540U   /* coded bits per 20 ms TTI (2 radio frames) */

/** Decode one BCH TTI. @p f0,@p f1 are the two radio frames of soft bits in
 *  transmit order (270 each; sign = bit, 0 -> positive, magnitude = confidence),
 *  @p f0 the earlier (even-SFN) frame. Writes the 246-bit transport block to
 *  @p tb (one bit per byte). @return 1 if the CRC checks, else 0. */
int umts_bch_decode(const float *f0, const float *f1, uint8_t *tb);

/** Convenience: try both TTI alignments (f0,f1) and (f1,f0), since which physical
 *  frame is the even-SFN start of the TTI is not known a priori. Sets @p tb and
 *  @return 1 (and @p *swapped to which order worked) on a CRC pass, else 0. */
int umts_bch_decode_either(const float *fa, const float *fb, uint8_t *tb, int *swapped);

/** SFN-aware decode for a folded MIB. The BCH embeds sfn_Prime (SFN/2) in the first
 *  ~12 bits of every block, so folding the MIB across its 8-frame repetitions
 *  corrupts the coded bits that depend on sfn_Prime. Erase the first @p E
 *  de-interleaved positions per frame, decode the (constant) payload, and recover
 *  sfn_Prime as the unique 12-bit value that satisfies the CRC. @return 1 on success,
 *  writing @p tb[246] and @p *sfn. */
int umts_bch_decode_sfn(const float *f0, const float *f1, uint8_t *tb, unsigned *sfn, int E);

/** Robust wrapper: accept only if umts_bch_decode_sfn agrees across erase widths
 *  E in {14,16,18,20} (a 16-bit-CRC false positive will not). @return 1 if stable. */
int umts_bch_decode_sfn_stable(const float *f0, const float *f1, uint8_t *tb, unsigned *sfn);

/* ---- encoder + helpers, for the host round-trip test ---- */

/** Append the 16-bit CRC (25.212 g_CRC16 = D^16+D^12+D^5+1) to @p tb[246],
 *  producing @p out[262]. */
void umts_bch_crc_append(const uint8_t *tb, uint8_t *out262);
/** @return 1 if the 16 CRC bits over @p b[246] match @p b[246..261]. */
int  umts_bch_crc_check(const uint8_t *b262);
/** Full transmit chain: 246-bit TB -> two 270-bit radio frames of {0,1} bits. */
void umts_bch_encode(const uint8_t *tb, uint8_t *f0, uint8_t *f1);

#ifdef __cplusplus
}
#endif

#endif /* UMTS_UMTS_BCH_H_ */
