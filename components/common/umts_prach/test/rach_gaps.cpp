// SPDX-License-Identifier: AGPL-3.0-or-later
// Offline lab model. A refill erases samples. It never shifts the next burst.
// Search +/-20 chips at integer resolution. No AGC, multipath or radio transients.
#include "umts/rach_message.h"
#include "umts/ccch.h"
#include <cstring>
extern "C" void check_ccch_request(const char *, size_t, const uint8_t *);
#include "UMTSCodes.h"
#include "UMTSRadioModemSequences.h"
#include "UMTSL1Const.h"
#include "Configuration.h"
#include "RateMatch.h"
#include <algorithm>
#include <cassert>
#include <cmath>
#include <complex>
#include <cstdio>
#include <random>
#include <vector>
using namespace UMTS;
ConfigurationTable gConfig(":memory:");
using C=std::complex<float>;
constexpr int nslot=2560, sig=13, amp=100;


struct Receiver {
    UplinkScramblingCode ul{469*16};
    const int8_t *cc=gOVSFTree.code(8,16*sig+15), *dc=gOVSFTree.code(6,4*sig);
    ViterbiR2O9 coder;
    std::vector<C> chips=std::vector<C>(RACH_FRAME_CHIPS+40);
    C pilot[15][1024];
    float pulse[301];
    Receiver() {
        for(int slot=0;slot<15;slot++) for(int j=0;j<1024;j++) {
            int k=nslot*slot+j+256;
            int sign=gRACHMessagePilots[slot].bit(1+j/256)?-1:1;
            pilot[slot][j]=C(ul.ICode()[4096+k],-ul.QCode()[4096+k])*C(0,-sign*cc[j%256]);
        }
        // Unit magnitude at the center of an isolated matched chip.
        for(int j=0;j<=300;j++) {
            double t=(j-150)/25., b=.22, z=4*b*t;
            double h=t==0 ? 1+b*(4/M_PI-1) :
                (sin(M_PI*t*(1-b))+z*cos(M_PI*t*(1+b)))/(M_PI*t*(1-z*z));
            pulse[j]=h*6/(25*amp);
        }
    }
    // Populate the transport block and return the CRC result.
    bool decode(const std::vector<C>& wave,uint8_t *recovered,float &weakest) {
        for(int k=0;k<RACH_FRAME_CHIPS;k++) {
            C sum{};
            for(int n=(25*k+5)/6;n<=(25*k+300)/6;n++)
                sum+=pulse[6*n-25*k]*wave[n];
            chips[k+20]=sum;
        }
        SoftVector frame(600),deint(600),dec(560);
        float tfci[30]={};
        for(int s=0;s<15;s++) {
            // OpenBTS estimates channel gain from 1024 chips at offset 256.
            const C *x=&chips[s*nslot+20];
            C gain{};
            int lag=0;
            for(int delay=-20;delay<20;delay++) {
                C corr{};
                for(int k=0;k<1024;k++) corr+=x[delay+k+256]*pilot[s][k];
                if(std::norm(corr)>std::norm(gain)) { gain=corr; lag=delay; }
            }
            weakest=std::min(weakest,std::abs(gain)/1024);
            if(gain==C{}) return false;
            // Mirror OpenBTS's 2*pilot_length scaling.
            gain/=2048;
            float d[40]={},t[2]={};
            for(int k=0;k<nslot;k++) {
                int j=4096+s*nslot+k;
                C y=x[k+lag]*C(ul.ICode()[j],-ul.QCode()[j])/gain;
                d[k/64]+=y.real()*dc[k%64];
                if(k>=2048) t[k/256-8]+=y.imag()*cc[k%256];
            }
            for(int j=0;j<40;j++) frame[s*40+j]=.5f-.5f*d[j]/64;
            for(int j=0;j<2;j++) tfci[2*s+j]=.5f-.5f*t[j]/256;
        }
        if(findTfci(tfci,2)!=0) return false;
        frame.deInterleavingNP(30,TrCHConsts::inter2Perm,deint);
        int eini[8]={};
        rateMatchComputeUlEini(560,600,TTI10ms,eini);
        rateMatchFunc<float>(deint,dec,eini[0]);
        BitVector decoded(280),crcBits(16);
        dec.decode(coder,decoded);
        for(int k=0;k<256;k+=8) recovered[k/8]=decoded.peekField(k,8);
        BitVector block=decoded.segment(0,256);
        Parity crc(TrCHConsts::mgcrc16,16,272);
        crc.writeParityWord(block,crcBits);
        crcBits.reverse();
        crcBits.invert();
        for(int k=0;k<16;k++) if(decoded.bit(k+256)!=crcBits.bit(k)) return false;
        return true;
    }
};

int main(int argc, char **argv) {
    bool ccch=argc==2 && !std::strcmp(argv[1],"--ccch");
    if(argc!=1 && !ccch) return 2;
    static_assert(int(RACH_TB_BYTES)==int(UMTS_CCCH_TB_BYTES),"transport size");
    unsigned checked=0;
    Receiver rx;
    std::mt19937 prng(469);
    uint8_t tb[32],phase[RACH_PHASE_BYTES];
    std::vector<uint32_t> raw(RACH_WAVE_WORDS);
    std::vector<C> wave(raw.size());
    auto unpack=[](unsigned x) {return (int)((x&1023u)^512u)-512;};
    struct Test {int words,late; int ok[2]={}; float weakest[2]={10,10};};
    Test tests[]={{0,0},{12800,0},{12800,2400},{12000,2400},{10560,2400}};
    constexpr int trials=64;
    std::normal_distribution<float> noise(0,amp/std::sqrt(2.f));
    std::uniform_int_distribution<int> jitter(-8,8);
    std::vector<C> quiet(raw.size());
    rach_slice plan[RACH_SLICES];
    assert(rach_slice_plan(0,nullptr)<0);
    assert(rach_slice_plan(RACH_SLICES,plan)<0);
    for(unsigned b=0;b<RACH_SLICES;b++) {
        assert(!rach_slice_plan(b,&plan[b]));
        assert(plan[b].count>0 && plan[b].count<=RACH_SLICE_MAX);
        assert(plan[b].first+plan[b].count<=raw.size());
        if(b) {
            unsigned gap=plan[b].first-plan[b-1].first-plan[b-1].count;
            assert(gap==8533 || gap==8534);
        }
    }
    assert(plan[0].first==0 && plan[7].first+plan[7].count==raw.size());
    for(int i=0;i<trials;i++) {
        for(auto &v:tb) v=prng();
        // Synthetic decimal inputs only. Keep the impairment RNG sequence
        // identical to the arbitrary-payload control run.
        char digits[15];
        if(ccch) {
            for(unsigned j=0;j<sizeof digits;j++) digits[j]=j<2?'0':'0'+tb[j]%10;
            assert(umts_ccch_registration(digits,sizeof digits,tb,sizeof tb)==80);
        }
        assert(rach_message(469,0,sig,tb,sizeof tb,phase,sizeof phase)==0);
        assert(rach_render_slice(phase,amp,0,raw.data(),raw.size())==(int)raw.size());
        if(!i) {
            std::vector<uint32_t> slice(RACH_SLICE_MAX);
            for(auto p:plan) {
                assert(rach_render_slice(phase,amp,p.first,slice.data(),p.count)==(int)p.count);
                assert(std::equal(slice.begin(),slice.begin()+p.count,raw.begin()+p.first));
            }
        }
        // Identical impairments across gap lengths. 0 dB sample SNR referenced
        // to active RMS, 150 Hz CFO, arbitrary phase and +/-0.5 us per restart.
        C step=std::polar(1.f,2.f*float(M_PI)*150/16000000);
        for(auto &sample:quiet) sample=C(noise(prng),noise(prng));
        C phase_shift[8];
        int delta[8];
        for(int b=0;b<8;b++) {
            delta[b]=jitter(prng);
            phase_shift[b]=std::polar(1.f,(float)(prng()%6283)*.001f);
        }
        for(auto &t:tests) for(int mode=0;mode<2;mode++) {
            if(mode) wave=quiet;
            else std::fill(wave.begin(),wave.end(),C{});
            for(int b=0;b<(t.words?8:1);b++) {
                int first=b?(64000*b+1)/3+t.late:0;
                int count=(!t.words || b==7)?RACH_WAVE_WORDS-first:t.words+(b?0:t.late);
                if(t.words==12800 && t.late==2400) {
                    first=plan[b].first;
                    count=plan[b].count;
                }
                C rot=phase_shift[b];
                for(int n=first;n<first+count;n++) {
                    int dest=mode?n+delta[b]:n;
                    C sample(unpack(raw[n]),unpack(raw[n]>>10));
                    if(dest>=0 && dest<(int)wave.size()) wave[dest]+=mode?rot*sample:sample;
                    rot*=step;
                }
            }
            uint8_t recovered[RACH_TB_BYTES];
            if(rx.decode(wave,recovered,t.weakest[mode]) &&
               !std::memcmp(recovered,tb,sizeof tb)) {
                ++t.ok[mode];
                if(ccch && &t==&tests[2] && mode==1) {
                    check_ccch_request(digits,sizeof digits,recovered);
                    ++checked;
                }
            }
        }
    }
    if(ccch) printf("RRC Connection Request after channel, CRC and UPER %u/%d\n",checked,trials);
    assert(tests[0].ok[0]==trials && tests[2].ok[0]==trials);
    assert(tests[2].ok[1]>=trials*9/10 && tests[2].ok[1]>tests[1].ok[1]);
    for(auto &t:tests) printf("words=%5d late=%4d min_pilot=%.3f clean=%2d/%d impaired=%2d/%d\n",
        t.words,t.late,t.weakest[0],t.ok[0],trials,t.ok[1],trials);
}
