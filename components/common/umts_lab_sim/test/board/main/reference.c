// SPDX-License-Identifier: AGPL-3.0-or-later
#include <osmocom/crypt/auth.h>
#include <stdio.h>
#include <string.h>
#include "../../fixture.h"

/* Host build step, run only on deterministic, non-subscriber input. */
int main(int argc, char **argv)
{
    if (argc != 2) return 1;
    FILE *out = fopen(argv[1],"w");
    if (!out) return 1;
    fputs("static const uint8_t expected[512][12] = {\n",out);
    for (unsigned n=0; n<512; ++n) {
        struct osmo_sub_auth_data aud = {
            .type = OSMO_AUTH_TYPE_UMTS, .algo = OSMO_AUTH_ALG_MILENAGE,
        };
        struct osmo_auth_vector v = {0};
        uint8_t challenge[16];
        fixture(n,aud.u.umts.k,aud.u.umts.opc,challenge);
        if (n>=256) {
            uint8_t k[16];
            memcpy(k,aud.u.umts.k,16);
            aud.type=OSMO_AUTH_TYPE_GSM;
            aud.algo=OSMO_AUTH_ALG_COMP128v1;
            memcpy(aud.u.gsm.ki,k,16);
        }
        if (osmo_auth_gen_vec(&v,&aud,challenge) || !(v.auth_types & OSMO_AUTH_TYPE_GSM))
            return 1;
        fputs("{",out);
        for (unsigned i=0; i<4; ++i) fprintf(out,"%u,",v.sres[i]);
        for (unsigned i=0; i<8; ++i) fprintf(out,"%u,",v.kc[i]);
        fputs("},\n",out);
    }
    fputs("};\n",out);
    return ferror(out) || fclose(out);
}
