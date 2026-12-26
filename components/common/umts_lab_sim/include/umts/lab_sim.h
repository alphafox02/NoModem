// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* The lab subscription selects one algorithm. No automatic fallback.
 * Keep these buffers private, disjoint and in RAM. */
enum umts_lab_algorithm {
    UMTS_LAB_NONE = 0,
    UMTS_LAB_GSM_MILENAGE,
    UMTS_LAB_COMP128V1,
};

struct umts_lab_sim {
    enum umts_lab_algorithm algorithm;
    uint8_t key[16];
    uint8_t opc[16]; /* Only for GSM-Milenage. */
};

struct umts_lab_reply {
    uint8_t nas[8]; /* Only this part goes into the uplink Direct Transfer. */
    uint8_t kc[8];  /* Local session state, never transmit. */
};

/* OpenBTS-UMTS PS domain only. Returns zero or negative errno.
 * Caller clears both structures when finished. Errors erase the reply. */
int umts_lab_sim_answer(const struct umts_lab_sim *sim, const uint8_t *request,
                        size_t length, struct umts_lab_reply *reply);
void umts_lab_sim_clear(struct umts_lab_sim *sim);
void umts_lab_reply_clear(struct umts_lab_reply *reply);

/* First SRB3 downlink data PDU in the lab, following the two initial
 * uplink segments. Caller verifies the CRC and their cumulative ACK.
 * Only the transport block belongs on air. Use disjoint buffers. */
struct umts_lab_transfer {
    uint8_t tb[32];
    uint8_t kc[8];
};

int umts_lab_sim_transfer(const struct umts_lab_sim *sim, uint16_t crnti,
                          const uint8_t *dl, size_t n, struct umts_lab_transfer *out);
void umts_lab_transfer_clear(struct umts_lab_transfer *out);

#ifdef __cplusplus
}
#endif
