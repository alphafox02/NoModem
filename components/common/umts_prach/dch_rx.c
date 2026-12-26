// SPDX-License-Identifier: AGPL-3.0-or-later
#include "umts/dch_rx.h"
#include <errno.h>
#include <string.h>

/* 276 data bits plus 16 CRC bits. OpenBTS TurboInterleaver(292). */
static const uint16_t permutation[292]={
    144,224,64,0,32,80,112,192,288,160,128,208,272,48,16,256,
    96,240,176,154,230,75,2,41,90,123,197,173,134,213,276,54,
    27,265,106,253,181,145,238,71,8,46,81,119,193,168,142,209,
    279,62,23,270,97,248,177,148,226,74,9,45,84,122,203,166,
    130,219,277,50,26,269,100,246,187,147,227,76,12,35,83,124,
    195,172,131,211,284,51,28,259,99,252,179,153,234,66,4,37,
    89,114,198,171,138,214,285,58,18,261,105,251,182,151,232,65,
    14,40,87,113,199,289,174,136,215,273,56,17,264,103,254,183,
    146,235,70,10,36,82,118,205,165,139,221,281,59,22,260,98,
    245,189,159,239,79,15,47,95,127,207,175,143,223,287,63,31,
    271,111,255,191,149,233,68,13,38,85,116,202,162,137,218,283,
    57,20,262,101,242,186,158,225,72,7,33,94,120,206,167,129,
    222,280,49,24,257,110,247,190,155,237,69,6,34,91,117,196,
    169,141,212,282,61,21,258,107,249,180,156,236,67,3,44,92,
    115,204,291,163,140,220,275,60,19,268,108,243,188,150,229,77,
    11,42,86,125,201,290,164,133,217,274,53,29,266,102,244,185,
    152,231,78,1,39,88,126,200,161,135,216,286,55,30,263,104,
    241,184,157,228,73,5,43,93,121,194,170,132,210,278,52,25,
    267,109,250,178,
};
enum { K=292, STEPS=295, IMPOSSIBLE=-10000000 };

static int clip(int x,int limit)
{
    return x>limit ? limit : x< -limit ? -limit : x;
}

/* Max-log-MAP on one terminated constituent code. Only the forward
 * metrics need storage across steps. Pass extrinsic information in
 * natural order, even for the interleaved constituent. */
static void constituent(struct dch_decoder *w,unsigned second)
{
    int beta[8];
    for (unsigned s=0;s<8;s++) beta[s]=w->forward[0][s]=s ? IMPOSSIBLE : 0;
    for (unsigned pass=0;pass<2;pass++) {
        for (unsigned step=0;step<STEPS;step++) {
            unsigned k=pass ? STEPS-1-step : step;
            int sys,par;
            unsigned ix=k;
            if (k<K) {
                if (second) ix=permutation[k];
                sys=w->coded[3*ix]+(second ? w->extrinsic[ix] : w->apriori[ix]);
                par=w->coded[3*k+1+second];
            } else {
                unsigned tail=3*K+6*second+2*(k-K);
                sys=w->coded[tail];
                par=w->coded[tail+1];
            }
            int next[8],best[2]={IMPOSSIBLE,IMPOSSIBLE};
            for (unsigned j=0;j<8;j++) next[j]=IMPOSSIBLE;
            for (unsigned s=0;s<8;s++) for (unsigned u=0;u<2;u++) {
                unsigned feedback=(u^(s>>1)^(s>>2))&1;
                unsigned to=((s<<1)|feedback)&7;
                unsigned p=(s^(s>>2)^feedback)&1;
                int branch=(u ? -sys : sys)+(p ? -par : par);
                if (!pass) {
                    int score=w->forward[k][s]+branch;
                    if (score>next[to]) next[to]=score;
                } else {
                    int score=beta[to]+branch;
                    if (score>next[s]) next[s]=score;
                    score+=w->forward[k][s];
                    if (score>best[u]) best[u]=score;
                }
            }
            if (!pass) memcpy(w->forward[k+1],next,sizeof next);
            else {
                memcpy(beta,next,sizeof next);
                if (k<K) {
                    int value=clip(((best[0]-best[1])/2-sys)*3/4,4096);
                    if (second) w->apriori[ix]=value;
                    else w->extrinsic[ix]=value;
                }
            }
        }
    }
}

int dch_decode(struct dch_decoder *w,const int32_t llr[900],uint8_t tb[35])
{
    if (!tb || !w || !llr) return -EINVAL;
    memset(tb,0,35);
    int64_t peak=0;
    for (unsigned j=0;j<900;j++) {
        int64_t v=llr[j];
        if (v<0) v=-v;
        if (v>peak) peak=v;
    }
    if (!peak) return 0;
    /* Twelve repetitions, starting at bit zero, spaced 74 bits apart. */
    unsigned read=0;
    for (unsigned j=0;j<888;j++) {
        int64_t v=llr[read++];
        if (j%74==0) v+=llr[read++];
        w->coded[j]=(int16_t)(v*256/peak);
    }
    memset(w->apriori,0,sizeof w->apriori);
    for (unsigned iter=0;iter<6;iter++) {
        constituent(w,0);
        constituent(w,1);
        unsigned crc=0,check=0;
        memset(tb,0,35);
        for (unsigned j=0;j<K;j++) {
            unsigned bit=w->coded[3*j]+w->apriori[j]+w->extrinsic[j]<0;
            if (j<276) {
                tb[j/8]|=bit<<(7-j%8);
                crc=((crc<<1)&65535)^((bit^(crc>>15)) ? 0x1021 : 0);
            } else check|=bit<<(j-276);
        }
        if (crc==check) return 1;
    }
    memset(tb,0,35);
    return 0;
}
