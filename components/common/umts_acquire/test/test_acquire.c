// SPDX-License-Identifier: AGPL-3.0-or-later
/* Synthetic pilot + P-CCPCH, with BCH symbols from an independent encoder.
 * The first frame, 4080, wraps while accumulating the system information. */
#include "umts/acquire.h"
#include "umts/umts_codes.h"
#include <assert.h>
#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum { FRAME=38400, SLOT=2560, ORIGIN=4080, SPANS=128 };
static int8_t re[FRAME], im[FRAME], iq[ACQ_SAMPLES*2], bits[SPANS+1][270];

static uint64_t ticks(unsigned chips)
{
    return 7000000000ULL+llround(chips*320.0/3.84);
}

static void span(unsigned start)
{
    for (int i=0;i<ACQ_SAMPLES;i++) {
        unsigned chip=start+(6*i+12)/25, j=chip%FRAME;
        int h=(j%SLOT)/256, r=10, q=10;
        if (h) {
            int k=j/SLOT*18+2*(h-1);
            int sign=(j%256<128) ? 4 : -4;
            r+=sign*bits[chip/FRAME][k];
            q+=sign*bits[chip/FRAME][k+1];
        }
        iq[2*i]=r*re[j]-q*im[j];
        iq[2*i+1]=r*im[j]+q*re[j];
    }
}

int main(void)
{
    void *mem=malloc(acq_bytes()+4);
    assert(mem && !acq_init(mem,acq_bytes()-1,320));
    assert(!acq_init((char *)mem+4,acq_bytes(),320));
    struct acq_target t;
    struct acq_lock l;
    umts_dl_scramble(469*16,FRAME,re,im);
    for (int bad=0;bad<2;bad++) {
        assert(fread(bits,1,sizeof bits,stdin)==sizeof bits);
        struct acq *a=acq_init(mem,acq_bytes(),320);
        assert(a && acq_predict(a,ticks(0),&t)==-ENODATA);
        uint64_t last=0;
        for (int i=0;i<SPANS;i++) {
            const int slot[]={0,4,8,11};
            unsigned start=i*FRAME+slot[i/32]*SLOT;
            last=ticks(start);
            span(start);
            assert(!acq_push(a,iq,ACQ_SAMPLES,last,&l));
            if (i==0) assert(acq_verify(a)==-ENODATA);
            if (i%8==7 && i!=SPANS-1) (void)acq_verify(a);
        }
        int result=acq_verify(a);
        if (bad) {
            assert(result && acq_predict(a,last,&t)==-ENODATA);
            continue;
        }
        assert(!result && !acq_predict(a,last+3200000,&t));
        assert(t.origin==ORIGIN && t.slot%24==21);
        unsigned absolute=(t.slot+61440-ORIGIN*15)%61440;
        assert(llabs((long long)t.tick-(long long)ticks(absolute*SLOT+36))<64);
        assert(acq_predict(a,last+640000001,&t)==-ENODATA && !t.tick);
        assert(acq_push(a,iq,ACQ_SAMPLES,last,&l)==-EINVAL);
        assert(acq_predict(a,last,&t)==-ENODATA);
        assert(!acq_verify(a));
        memset(iq,0,sizeof iq);
        assert(acq_push(a,iq,ACQ_SAMPLES,last+3200000,&l)==-ENODATA);
        assert(acq_verify(a)==-ENODATA && acq_predict(a,last,&t)==-ENODATA);
    }
    free(mem);
    puts("PASS on-board acquisition, SFN rollover, target timing, bad CRC, stale and lost lock");
}
