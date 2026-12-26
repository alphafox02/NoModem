// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
#include <stdint.h>

/* Deterministic test bytes. These are never used for network access. */
static inline void fixture(unsigned n, uint8_t key[16], uint8_t opc[16], uint8_t rand_bytes[16])
{
    for (unsigned i = 0; i < 16; ++i) {
        key[i] = (uint8_t)(n + i * 19);
        opc[i] = (uint8_t)(n * 17 + i * 3);
        rand_bytes[i] = (uint8_t)(i * 11 + n * 31);
    }
}

/* First AM downlink SDU for a fixed test C-RNTI. The host test checks
 * these packed bytes against OpenBTS's generated Release 3 encoder. */
static inline void fixture_dl(unsigned n, const uint8_t req[22], uint8_t dl[45])
{
    for (unsigned i=0; i<45; ++i) dl[i]=0;
    dl[0]=0xd3; dl[1]=0x45; dl[2]=0x62;
    dl[3]=0x80; dl[4]=1 | (n&4); dl[5]=0x33; dl[6]=0xfe;
    dl[7]=0x14; dl[8]=0x20 | ((n&3)<<6); dl[9]=0x2a;
    for (unsigned i=0; i<22; ++i) {
        dl[9+i] |= req[i]>>7;
        dl[10+i] = (uint8_t)(req[i]<<1);
    }
}
