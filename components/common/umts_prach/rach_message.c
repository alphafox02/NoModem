// SPDX-License-Identifier: AGPL-3.0-or-later
#include "umts/rach_message.h"
#include <errno.h>

/* The lab config requests 260 bits and OpenBTS quantizes it to 256.
 * Single TTI, CRC-16, terminated K=9, repeat 560 to 600 and interleave. */
static void data_channel(const uint8_t *tb,uint8_t data[RACH_DATA_BITS])
{
    static const uint8_t columns[30]={
        0,20,10,5,15,25,3,13,23,8,18,28,1,11,21,
        6,16,26,4,14,24,19,9,29,12,2,7,22,27,17};
    unsigned crc=0,w=0,n=0;
    uint8_t matched[600];
    for (unsigned k=0;k<280;k++) {
        unsigned bit=0;
        if (k<256) {
            bit=(tb[k/8]>>(7-k%8))&1;
            crc=((crc<<1)&65535)^((bit^(crc>>15)) ? 0x1021 : 0);
        } else if (k<272) bit=(crc>>(k-256))&1;
        w=(w>>1)|(bit<<8);
        for (unsigned p=0;p<2;p++) {
            uint8_t b=__builtin_parity(w&(p ? 0753u : 0561u));
            /* e_ini=1, e_minus=80, e_plus=1120: repeat every 14th
             * coded bit, beginning with bit zero. */
            if ((2*k+p)%14==0) matched[n++]=b;
            matched[n++]=b;
        }
    }
    for (unsigned col=0;col<30;col++) for (unsigned row=0;row<20;row++)
        data[col*20+row]=matched[row*30+columns[col]];
}

static unsigned reverse(unsigned index,unsigned bits)
{
    unsigned out=0;
    while (bits--) { out=2*out+(index&1); index>>=1; }
    return out;
}

int rach_message(unsigned psc,unsigned word,unsigned sig,const uint8_t *tb,
                 size_t bytes,uint8_t *phase,size_t room)
{
    if (!tb || !phase || bytes!=RACH_TB_BYTES || psc>=512 || word>=16 || sig>=16) return -EINVAL;
    if (room<RACH_PHASE_BYTES) return -ENOSPC;
    /* Eight control pilots per slot followed by two zero TFCI bits.
     * Pilot values follow OpenBTS-UMTS gRACHMessagePilots, MSB first. */
    static const uint8_t pilot[15]={0xfe,0xae,0xbb,0xaa,0xeb,0xfe,0xfa,0xea,
                                    0xbe,0xff,0xbb,0xef,0xea,0xaf,0xaf};
    uint8_t data[RACH_DATA_BITS];
    data_channel(tb,data);
    const unsigned cmask=reverse(sig*16+15,8),dmask=reverse(sig*4,6);
    unsigned x=(1u<<24)|(psc<<4)|word,y=(1u<<25)-1,c2=0;
    uint8_t pack=0;
    /* Continue the long code immediately after the 4096-chip preamble. */
    for (unsigned n=0;n<4096+RACH_FRAME_CHIPS;n++) {
        if (n>=4096) {
            unsigned k=n-4096;
            if (!(k&1)) c2=__builtin_parity((x&0x040090)^(y&0x020050));
            unsigned dibit=data[k/64]^__builtin_parity(k&dmask);
            unsigned cbit=((pilot[k/2560]<<2)>>(9-(k/256)%10))&1;
            cbit^=__builtin_parity(k&cmask);
            int d=1-2*(int)dibit,c=1-2*(int)cbit;
            int i=1-2*(int)((x^y)&1);
            int q=i*(1-2*(int)(c2^(k&1)));
            int re=d*i-c*q, im=d*q+c*i;
            unsigned a=re ? (re<0 ? 2 : 0) : (im<0 ? 3 : 1);
            pack=(pack>>2)|(a<<6);
            if ((k&3)==3) phase[k/4]=pack;
        }
        x=(x>>1)|(((x^(x>>3))&1)<<24);
        y=(y>>1)|(((y^(y>>1)^(y>>2)^(y>>3))&1)<<24);
    }
    return 0;
}

/* A pair of slots spans 64000/3 samples. Round absolute boundaries to
 * avoid accumulating phase error. Starting later slices 150 us into the
 * pair shares the missing chips across the two adjacent pilot searches.
 * The first slice includes the leading edge and the last drains the tail. */
int rach_slice_plan(unsigned index, struct rach_slice *slice)
{
    if (!slice || index>=RACH_SLICES) return -EINVAL;
    slice->first=index ? (64000u*index+1)/3+2400u : 0;
    slice->count=index==0 ? RACH_SLICE_MAX :
        index==RACH_SLICES-1 ? RACH_WAVE_WORDS-slice->first : 12800u;
    return 0;
}
