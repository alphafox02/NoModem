/* SPDX-License-Identifier: AGPL-3.0-or-later */
#include "umts/dpcch.h"
#include <errno.h>

/* Interleaver for the configured 380-bit TB plus CRC16. Generated with
 * OpenBTS-UMTS TurboInterleaver(396), verified against the peer encoder. */
static const uint16_t permutation[396]={
    381,181,281,81,1,41,101,141,241,361,201,161,261,341,61,21,
    321,121,301,221,382,194,295,83,10,42,113,155,243,362,213,174,
    275,350,73,34,323,130,302,234,384,186,296,89,5,44,117,156,
    249,364,217,166,276,345,77,26,329,125,304,226,388,188,292,88,
    12,48,112,152,248,368,212,168,272,352,72,28,328,132,308,228,
    197,289,85,6,56,104,149,245,376,204,177,269,346,64,37,325,
    126,316,237,393,190,282,95,3,53,114,142,255,373,214,170,262,
    343,74,30,335,123,313,230,387,187,291,87,11,47,111,151,247,
    367,211,167,271,351,71,27,327,131,307,227,394,183,293,82,15,
    54,110,153,242,374,210,163,273,355,70,23,322,135,314,223,389,
    184,285,86,17,49,116,145,246,369,216,164,265,357,76,24,326,
    137,309,224,198,298,98,18,58,118,158,258,378,218,178,278,358,
    78,38,338,138,318,238,185,284,96,9,57,106,144,256,377,206,
    165,264,349,66,25,336,129,317,225,395,193,283,90,14,55,102,
    143,250,375,202,173,263,354,62,33,330,134,315,233,391,191,287,
    91,7,51,107,147,251,371,207,171,267,347,67,31,331,127,311,
    231,383,182,290,94,13,43,115,150,254,363,215,162,270,353,75,
    22,334,133,303,222,386,189,297,84,16,46,105,157,244,366,205,
    169,277,356,65,29,324,136,306,229,392,192,288,92,8,52,108,
    148,252,372,208,172,268,348,68,32,332,128,312,232,385,196,286,
    97,4,45,109,146,257,365,209,176,266,344,69,36,337,124,305,
    236,390,195,294,93,2,50,103,154,253,370,203,175,274,342,63,
    35,333,122,310,235,380,180,280,80,0,40,100,140,240,360,200,
    160,260,340,60,20,320,120,300,220,199,299,99,19,59,119,159,
    259,379,219,179,279,359,79,39,339,139,319,239,
};
static unsigned parity_bit(unsigned *state,unsigned input)
{
    unsigned v=*state;
    unsigned feedback=(input^(v>>1)^(v>>2))&1;
    *state=((v<<1)|feedback)&7;
    return (v^(v>>2)^feedback)&1;
}

int dpdch_chips(unsigned scrambling,const uint8_t tb[48],struct prach_chip *chips,size_t room)
{
    static const unsigned cols[30]={0,20,10,5,15,25,3,13,23,8,18,28,1,11,21,
                                    6,16,26,4,14,24,19,9,29,12,2,7,22,27,17};
    if (!tb || (tb[47]&15)) return -EINVAL;
    uint8_t ctrl[15],bits[396],coded[1200];
    for (unsigned j=0;j<15;j++) {
        unsigned pair=(0x2aaad555u>>(2*j))&3;
        ctrl[j]=((pair&1)<<3)|((pair&2)<<1)|(j%2 ? 0 : 3);
    }
    int rc=dpcch_chips(scrambling,ctrl,chips,room);
    if (rc) return rc;
    unsigned crc=0;
    for (unsigned j=0;j<380;j++) {
        bits[j]=(tb[j/8]>>(7-j%8))&1;
        crc=((crc<<1)&65535)^((bits[j]^(crc>>15)) ? 0x1021 : 0);
    }
    for (unsigned j=0;j<16;j++) bits[380+j]=(crc>>j)&1;
    unsigned state[2]={0},used=0;
    for (unsigned j=0;j<396;j++) {
        coded[used++]=bits[j];
        coded[used++]=parity_bit(&state[0],bits[j]);
        coded[used++]=parity_bit(&state[1],bits[permutation[j]]);
    }
    for (unsigned encoder=0;encoder<2;encoder++) for (unsigned j=0;j<3;j++) {
        unsigned v=state[encoder];
        coded[used++]=((v>>2)^(v>>1))&1;
        coded[used++]=((v>>2)^v)&1;
        state[encoder]=(v<<1)&7;
    }
    /* Single 10 ms TTI, no rate matching. Cch,32,8 uses chip bit 1.
     * Recover the unit scrambling phasor from the existing control chips
     * and add one equal-gain data symbol to the I branch. */
    static const uint8_t pilots[15]={62,38,45,36,53,62,60,52,46,63,45,55,52,39,39};
    for (unsigned bit=0;bit<1200;bit++) {
        unsigned data=coded[(bit%40)*30+cols[bit/40]];
        unsigned slot=bit/80;
        unsigned control=((pilots[slot]<<4)|ctrl[slot])>>(9-(bit/8)%10);
        int sign=(data^control)&1 ? -1 : 1;
        for (unsigned j=0;j<32;j++) {
            struct prach_chip *c=&chips[bit*32+j];
            int a=c->i,b=c->q,spread=j&2 ? -sign : sign;
            c->i=a+spread*b;
            c->q=b-spread*a;
        }
    }
    return 0;
}
