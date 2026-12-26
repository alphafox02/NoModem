/* SPDX-License-Identifier: AGPL-3.0-or-later */
#ifndef UMTS_SI_H
#define UMTS_SI_H
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* TS 25.331 UPER, BCH. All input and output bit vectors are one bit per
 * byte, MSB first, as returned by umts_bch_decode. Results borrow input. */
enum { UMTS_SI_BITS = 246, UMTS_SI_PARTS = 16, UMTS_SI_REFS = 32 };
enum umts_si_kind { UMTS_SI_COMPLETE, UMTS_SI_FIRST, UMTS_SI_NEXT, UMTS_SI_LAST };
struct umts_si_part {
	const uint8_t *bits;
	uint16_t nbits;
	uint8_t type; /* SIB-Type ordinal, MIB = 0 */
	uint8_t kind, count, index; /* total count known on first segment */
};
struct umts_si_message {
	uint16_t sfn; /* even frame number, 0..4094 */
	uint8_t choice, count;
	struct umts_si_part part[UMTS_SI_PARTS];
};
struct umts_si_ref {
	uint16_t period, position, tag; /* units of frames, tag 0 if absent */
	uint8_t type, segments, offsets;
	uint8_t offset[15]; /* explicit offsets in frames, if present */
};
struct umts_si_mib {
	char mcc[4], mnc[4];
	uint8_t tag, count;
	struct umts_si_ref ref[UMTS_SI_REFS];
};
struct umts_si_identity {
	uint16_t lac, ura[8];
	uint32_t cell;
	uint8_t ura_count, sib4;
};
/* Return 0 on success, negative errno otherwise. Caller checks BCH CRC.
 * SIB1 and SIB3 extract identity prefixes only. Ignore outputs on error. */
int umts_si_decode(const uint8_t *bits, size_t nbits, struct umts_si_message *out);
int umts_si_read_mib(const struct umts_si_part *part, struct umts_si_mib *out);
int umts_si_read_identity(const struct umts_si_part *part, struct umts_si_identity *out);

/* One stream per SIB type and cell. Reset on clock loss or MIB change.
 * Zero-initialize with a caller-owned buffer (capacity in one-bit bytes).
 * Return 0 when pending, 1 for a complete SIB, negative errno on failure. */
struct umts_si_assembly {
	uint8_t *bits;
	size_t capacity, used;
	uint8_t type, count, next;
};
int umts_si_append(struct umts_si_assembly *state, const struct umts_si_part *part,
		   struct umts_si_part *complete);
#ifdef __cplusplus
}
#endif
#endif
