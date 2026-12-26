// SPDX-License-Identifier: AGPL-3.0-or-later
#include "umts/dch_rx.h"
#include "Configuration.h"
#include "BitVector.h"
#include "TurboCoder.h"
#include "UMTSL1Const.h"
#include "RateMatch.h"
#include <cstdio>
#include <cassert>
#include <cstring>
ConfigurationTable gConfig(":memory:");
using namespace UMTS;
int main()
{
    dch_decoder work;
    int32_t soft[900]={};
    uint8_t tb[35];
    assert(dch_decode(&work,soft,tb)==0);
    TurboInterleaver perm(292);
    ViterbiTurbo turbo;
    Parity parity(TrCHConsts::mgcrc16,16,292);
    unsigned seed=0xaebcb5;
    for (unsigned trial=0;trial<64;trial++) {
        BitVector x(292),crc(16),coded(888),matched(900);
        for (unsigned j=0;j<276;j++) {
            seed=1664525*seed+1013904223;
            x[j]=seed>>31;
        }
        BitVector p=x.segment(0,276);
        parity.writeParityWord(p,crc);
        crc.reverse();
        crc.invert();
        crc.copyToSegment(x,276,16);
        if (trial==63) x[280]^=1;
        x.encode(turbo,coded,perm);
        rateMatchFunc<char>(coded,matched,1);
        for (unsigned j=0;j<900;j++) {
            soft[j]=matched.bit(j) ? -256 : 256;
            if (trial%2 && j%9==5) soft[j]=0;
        }
        if (trial==63) {
            assert(dch_decode(&work,soft,tb)==0);
            continue;
        }
        assert(dch_decode(&work,soft,tb)==1);
        for (unsigned j=0;j<276;j++) assert(((tb[j/8]>>(7-j%8))&1)==x.bit(j));
    }
    puts("SF64 DCH: 63 exact transport blocks, including erasures, wrong CRC and silence rejected");
}
