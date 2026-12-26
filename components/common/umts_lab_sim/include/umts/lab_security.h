// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
#include <stddef.h>
#include <stdint.h>

struct umts_lab_security {
    uint8_t tb[32]; /* Only this field is transmitted. */
    uint8_t ik[16];
    uint32_t fresh;
};

/* First SRB2 exchange only, for an authenticated private lab subscription.
 * Input must be a CRC-checked block in the same capture as the SRB3 ACK.
 * On failure no reply or new context is returned. Use disjoint buffers. */
int umts_lab_security_complete(const uint8_t kc[8], uint16_t crnti,
                               const uint8_t *dl, size_t n, struct umts_lab_security *out);
void umts_lab_security_clear(struct umts_lab_security *s);

/* First protected exchange on SRB3 after Security Mode Complete. Only
 * accepts a lab packet Attach Accept with a newly allocated P-TMSI. */
int umts_lab_attach_complete(const struct umts_lab_security *state, uint16_t crnti,
                            const uint8_t *dl, size_t n, uint8_t tb[32]);

/* Only after Attach Complete received a clean SRB3 ACK (LSN 4).
 * Request dynamic IPv4, and verify the first protected SRB2 follow-up.
 * The latter checks the envelope and MAC-I, not the DCH parameters. */
int umts_lab_pdp_request(const struct umts_lab_security *state, uint16_t crnti,
                         uint8_t tb[32]);
int umts_lab_verify_rab(const struct umts_lab_security *state, const uint8_t *p, size_t n);

struct umts_lab_dch {
    unsigned transaction, ul_scrambling, psc, offset_chips, dl_code;
};
/* Verify and read the lab's SF32 UL / SF64 DL PS transport profile. */
int umts_lab_read_dch(const struct umts_lab_security *state,const uint8_t *p,size_t n,
                      struct umts_lab_dch *out);

/* First SRB2 AM PDU in the lab's newly allocated CELL_DCH RLC entity. */
int umts_lab_bearer_complete(const struct umts_lab_security *state,unsigned transaction,uint8_t tb[48]);

/* The first two SRB3 AM PDUs in the lab DCH carry one 33-byte protected
 * Direct Transfer. Only publish an address after a valid RRC MAC-I. */
int umts_lab_pdp_accept(const struct umts_lab_security *state,const uint8_t first[34],
                        const uint8_t last[34],uint8_t ipv4[4]);

/* Opt-in, after the lab DCH data exchange. The response is generated
 * only for an integrity-verified SRB2 RRCConnectionRelease. */
int umts_lab_release_request(const struct umts_lab_security *state,uint8_t tb[48]);
int umts_lab_release_response(const struct umts_lab_security *state,
                              const uint8_t dl[35],uint8_t tb[48]);
