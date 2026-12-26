// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
#include <stddef.h>
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

enum { UMTS_CCCH_TB_BYTES = 32 };

/* Lab RACH profile, transparent RLC. Supply decimal ASCII digits with an
 * explicit length. Returns the bit count including MAC but excluding padding,
 * or a negative errno. On success the entire transport block is initialized. */
int umts_ccch_registration(const char *digits, size_t length, uint8_t *tb, size_t room);

/* Initial lab SRB1, first UM sequence only. Returns bits excluding padding. */
int umts_setup_complete(uint16_t crnti, unsigned transaction, uint8_t *tb, size_t room);

/* Fixed lab PS Initial Direct Transfer. Two SRB3 AM blocks with SN 0 and 1. */
int umts_lab_packet_request(uint16_t crnti, unsigned segment, uint8_t *tb, size_t room);

#ifdef __cplusplus
}
#endif
