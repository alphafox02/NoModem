// SPDX-License-Identifier: AGPL-3.0-or-later
#include "umts/lab_sim.h"
#include <osmocom/crypt/auth.h>
#include "fixture.h"
#include <assert.h>
#include <errno.h>
#include <stdio.h>
#include <string.h>

/* Synthetic inputs only. No profile files, environment settings or CLI data. */
static void check_case(unsigned n)
{
    struct umts_lab_sim sim = {.algorithm = n<256 ? UMTS_LAB_GSM_MILENAGE : UMTS_LAB_COMP128V1};
    struct umts_lab_reply reply;
    struct osmo_sub_auth_data aud = {
        .type = OSMO_AUTH_TYPE_UMTS, .algo = OSMO_AUTH_ALG_MILENAGE,
    };
    struct osmo_auth_vector vector = {0};
    uint8_t request[40] = {0x08, 0x12, 0, 0, 0x21, [21] = 0x80,
                           [22] = 0x28, [23] = 16};
    fixture(n, sim.key, sim.opc, request+5);
    memcpy(aud.u.umts.k, sim.key, 16);
    memcpy(aud.u.umts.opc, sim.opc, 16);
    if (n>=256) {
        aud.type=OSMO_AUTH_TYPE_GSM;
        aud.algo=OSMO_AUTH_ALG_COMP128v1;
        memcpy(aud.u.gsm.ki, sim.key, 16);
        memset(sim.opc, 0, sizeof(sim.opc));
    }
    assert(osmo_auth_gen_vec(&vector, &aud, request+5) == 0);
    assert(vector.auth_types & OSMO_AUTH_TYPE_GSM);
    assert(umts_lab_sim_answer(&sim, request, 22, &reply) == 0);
    assert(!memcmp(reply.nas, (uint8_t[]){0x08,0x13,0,0x22}, 4));
    assert(!memcmp(reply.nas+4, vector.sres, 4));
    assert(!memcmp(reply.kc, vector.kc, 8));
    umts_lab_reply_clear(&reply);
    assert(!memcmp(&reply, &(struct umts_lab_reply){0}, sizeof(reply)));
    umts_lab_sim_clear(&sim);
    assert(!memcmp(&sim, &(struct umts_lab_sim){0}, sizeof(sim)));
}

static void rejected(const struct umts_lab_sim *sim, const uint8_t *request,
                     size_t len, int error)
{
    struct umts_lab_reply reply;
    memset(&reply, 0xa5, sizeof(reply));
    assert(umts_lab_sim_answer(sim, request, len, &reply) == error);
    assert(!memcmp(&reply, &(struct umts_lab_reply){0}, sizeof(reply)));
}

int main(void)
{
    for (unsigned n=0; n<512; ++n) check_case(n);
    struct umts_lab_sim sim = {.key={1}, .opc={2}};
    uint8_t request[40] = {0x08,0x12,0,0,0x21,[21]=0x80,[22]=0x28,[23]=16};
    for (size_t i=0; i<=sizeof(request); ++i)
        if (i!=22) rejected(&sim,request,i,-ENOTSUP);
    for (unsigned i=0; i<22; ++i) {
        if (i>=5 && i<21) continue;
        request[i]^=1;
        rejected(&sim,request,22,-ENOTSUP);
        request[i]^=1;
    }
    rejected(NULL,request,22,-EINVAL);
    rejected(&sim,NULL,22,-EINVAL);
    assert(umts_lab_sim_answer(&sim,request,22,NULL)==-EINVAL);
    rejected(&sim,request,22,-ENOTSUP);
    sim.algorithm=UMTS_LAB_GSM_MILENAGE;
    sim.opc[0]=0;
    rejected(&sim,request,22,-EACCES);
    sim.key[0]=0; sim.opc[0]=1;
    rejected(&sim,request,22,-EACCES);
    sim.algorithm=UMTS_LAB_COMP128V1;
    rejected(&sim,request,22,-EACCES);
    umts_lab_sim_clear(&sim);
    puts("PASS 256 GSM-Milenage and 256 COMP128v1 responses and session keys vs libosmogsm, request validation and erasure");
    return 0;
}
