// SPDX-License-Identifier: AGPL-3.0-or-later
extern "C" {
#include "umts/aich.h"
}
#include "UMTSCodes.h"
#include "UMTSRadioModemSequences.h"
#include "Configuration.h"
#include <cmath>
#include <cstdio>
#include <cassert>
#include <random>
ConfigurationTable gConfig(":memory:");
using namespace UMTS;

static int run(bool filtered)
{
    static uint32_t w[AICH_WORDS];
    aich_code code;
    aich_result r;
    DownlinkScramblingCode dl(469*16);
    const auto *ovs=gOVSFTree.code(8,2);
    const auto *bch=gOVSFTree.code(8,1);
    std::mt19937 random(13);
    std::normal_distribution<float> noise(0,filtered ? 38 : 11);
    int ntest=0;
    assert(aich_decode(w,15360,w+15360,3000,469,0,&code,&r)<0);
    assert(!aich_decode(w,15360,w+15360,3072,469,0,&code,&r) && r.indication==0);
    // Stress timing with independent BCH signs on I and Q, including
    // the combinations that oppose the common pilot on both branches.
    for (int bi : {-1,1}) for (int bq : {-1,1})
    for (int slot : {0,1,2,4,5,8,11,14}) for (int sig=0;sig<16;sig++)
    for (int pol : {-1,0,1}) {
        if (!filtered && (bi!=1 || bq!=-1)) continue;
        const int offset=(int)(random()%273)-136;
        for (int n=0;n<AICH_WORDS;n++) {
            int k=(int)std::round((n-AICH_LEAD-offset)*3.84/16);
            float i=noise(random),q=noise(random);
            if (k>=0 && k<4096) {
                unsigned t=(slot*2560+k)%38400;
                unsigned bit=2*(k/256);
                int ai=(gAICHSignatures[sig].bit(bit) ? -2:2)*pol;
                int aq=(gAICHSignatures[sig].bit(bit+1) ? -2:2)*pol;
                int u=5+ai*ovs[k%256]+2*bi*bch[k%256];
                int v=5+aq*ovs[k%256]+2*bq*bch[k%256];
                float x=u*dl.ICode()[t]-v*dl.QCode()[t];
                float y=u*dl.QCode()[t]+v*dl.ICode()[t];
                double a=0.7+0.00063*k;
                i+=6*(x*cos(a)-y*sin(a));
                q+=6*(x*sin(a)+y*cos(a));
            }
            w[n]=((lround(i)&1023u)<<10)|(lround(q)&1023u);
        }
        if (filtered) {
            // Blur chip edges with a seven-sample moving average.
            uint32_t out[AICH_WORDS]={};
            for (int a=3;a<AICH_WORDS-3;a++) {
                int si=0,sq=0;
                for (int b=-3;b<=3;b++) {
                    uint32_t v=w[a+b];
                    si+=(int32_t)(v<<12)>>22;
                    sq+=(int32_t)(v<<22)>>22;
                }
                out[a]=(((si/7)&1023u)<<10)|((sq/7)&1023u);
            }
            for (int a=0;a<AICH_WORDS;a++) w[a]=out[a];
        }
        assert(!aich_decode(w,15360,w+15360,3072,469,slot,&code,&r));
        if (r.indication!=pol || (pol && r.signature!=sig)) {
            printf("Failed slot %d sig %d pol %d got %d %d off %d/%d pilot %.2f amp %.2f coh %.2f\n",
                   slot,sig,pol,r.signature,r.indication,offset,r.offset_samples,r.pilot,r.amplitude,r.coherence);
            return 1;
        }
        assert(aich_prepare(&code,469,slot)==0);
        int delta=filtered ? 11 : 12;
        assert(!aich_early(w,AICH_EARLY_WORDS,&code,offset+(sig%2?-delta:delta),&r));
        assert(r.indication==pol && (!pol || r.signature==sig));
        assert(!aich_early(w,AICH_EARLY_WORDS,&code,offset+(sig%2?-27:27),&r));
        assert(r.indication==pol && (!pol || r.signature==sig));
        ntest++;
    }
    printf("AICH passed %d cases using OpenBTS signatures, OVSF and scrambling codes\n",ntest);
    return 0;
}

int main()
{
    return run(false) || run(true);
}
