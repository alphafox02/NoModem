// SPDX-License-Identifier: AGPL-3.0-or-later
#include "umts/lab_sim.h"
#include <errno.h>
#include "milenage/milenage.h"
#include "uicc/utils.h"

/* libosmocore 1.7.0, src/gsm/comp128.c. */
void comp128v1(const uint8_t *, const uint8_t *, uint8_t *, uint8_t *);

/* Also used by the vendored Onomondo implementation. */
void ss_memzero(void *ptr, size_t len)
{
    volatile uint8_t *p = ptr;
    while (len--) *p++ = 0;
}

void umts_lab_sim_clear(struct umts_lab_sim *sim)
{
    if (sim) ss_memzero(sim, sizeof(*sim));
}

void umts_lab_reply_clear(struct umts_lab_reply *reply)
{
    if (reply) ss_memzero(reply, sizeof(*reply));
}

static int blank(const uint8_t field[16])
{
    unsigned mask = 0;
    for (unsigned i = 0; i < 16; i++) mask |= field[i];
    return mask == 0;
}

int umts_lab_sim_answer(const struct umts_lab_sim *sim, const uint8_t *request,
                        size_t length, struct umts_lab_reply *reply)
{
    umts_lab_reply_clear(reply);
    if (!reply || !sim || !request) return -EINVAL;
    if (blank(sim->key)) return -EACCES;

    /* TS 24.008 9.4.9, only the exact profile emitted by this lab's
     * GPRSL3Messages.cpp. No IMEISV, reference zero, CKSN zero.
     * Reject longer messages (including AUTN) before using the SIM. */
    if (length != 22 || request[0] != 0x08 || request[1] != 0x12 ||
        request[2] || request[3] || request[4] != 0x21 ||
        request[21] != 0x80) return -ENOTSUP;

    switch (sim->algorithm) {
    case UMTS_LAB_GSM_MILENAGE:
        if (blank(sim->opc)) return -EACCES;
        if (gsm_milenage(sim->opc, sim->key, request + 5, reply->nas + 4, reply->kc)) {
            umts_lab_reply_clear(reply);
            return -EIO;
        }
        break;
    case UMTS_LAB_COMP128V1:
        comp128v1(sim->key, request + 5, reply->nas + 4, reply->kc);
        break;
    default:
        return -ENOTSUP;
    }

    /* TS 24.008 9.4.10, Authentication and Ciphering Response. */
    reply->nas[0] = 0x08;
    reply->nas[1] = 0x13;
    reply->nas[2] = 0;
    reply->nas[3] = 0x22;
    return 0;
}

void umts_lab_transfer_clear(struct umts_lab_transfer *out)
{
    if (out) ss_memzero(out, sizeof(*out));
}

int umts_lab_sim_transfer(const struct umts_lab_sim *sim, uint16_t crnti,
                          const uint8_t *dl, size_t n, struct umts_lab_transfer *out)
{
    umts_lab_transfer_clear(out);
    if (!sim || !crnti || !dl || !out) return -EINVAL;
    /* FACH addressed to the current C-RNTI, C/T=2. Only accept the
     * first AM data PDU, with or without a poll, and one padded SDU. */
    if (n != 45 || dl[0] != (0xd0 | (crnti >> 12)) ||
        dl[1] != (uint8_t)(crnti >> 4) || dl[2] != (uint8_t)((crnti << 4) | 2) ||
        dl[3] != 0x80 || (dl[4] != 1 && dl[4] != 5) ||
        dl[5] != ((25 << 1) | 1) || dl[6] != 0xfe) return -ENOTSUP;

    /* 23-bit UPER prefix: unprotected DL-DCCH DownlinkDirectTransfer,
     * R3, no extension, any transaction (bits 8-9), PS, NAS size 22.
     * The final unused UPER bit must be zero. */
    const uint8_t *p = dl + 7;
    if (p[0] != 0x14 || (p[1] & 0x3f) != 0x20 ||
        (p[2] & 0xfe) != 0x2a || (p[24] & 1)) return -ENOTSUP;
    uint8_t request[22];
    for (unsigned j=0; j<sizeof(request); ++j)
        request[j] = (uint8_t)((p[2+j] << 7) | (p[3+j] >> 1));
    struct umts_lab_reply answer;
    int rc = umts_lab_sim_answer(sim, request, sizeof(request), &answer);
    ss_memzero(request, sizeof(request));
    if (rc) return rc;

    uint8_t *tb = out->tb;
    tb[0] = 0x50 | (crnti >> 12);
    tb[1] = (uint8_t)(crnti >> 4);
    tb[2] = (uint8_t)((crnti << 4) | 2);
    tb[3] = 0x80;
    tb[4] = (2 << 3) | 5; /* AM SN=2, poll, length indicators */
    tb[5] = (11 << 1) | 1;
    tb[6] = 0xfc; /* piggybacked STATUS follows the 11-byte SDU */
    /* 21-bit UPER prefix: UplinkDirectTransfer, PS, NAS size 8. */
    uint8_t *u = tb + 7;
    u[0] = 0x6c;
    u[1] = 0x80;
    u[2] = 0x38;
    for (unsigned j=0; j<sizeof(answer.nas); ++j) {
        u[2+j] |= answer.nas[j] >> 5;
        u[3+j] = (uint8_t)(answer.nas[j] << 3);
    }
    tb[18] = 0x02; /* STATUS, ACK SUFI, LSN=1 acknowledges DL SN=0 */
    tb[20] = 0x10;
    memcpy(out->kc, answer.kc, sizeof(out->kc));
    umts_lab_reply_clear(&answer);
    return 0;
}
