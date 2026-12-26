// SPDX-License-Identifier: AGPL-3.0-or-later
#include "umts/rach_message.h"
#include "UMTSCodes.h"
#include "UMTSRadioModemSequences.h"
#include "UMTSL1Const.h"
#include "Configuration.h"
#include "RateMatch.h"
#include <cassert>
#include <algorithm>
#include <cerrno>
#include <cmath>
#include <vector>
#include <cstdio>
#include <random>
using namespace UMTS;
ConfigurationTable gConfig(":memory:");
// The host can afford a full frame. Exercise every S31 window boundary,
// then convolve in the opposite direction using floating-point pulses.
static void check_wave(const uint8_t *phase, const UplinkScramblingCode &ul,
                       const int8_t *dc, const BitVector &bits, SoftVector &frame)
{
    constexpr unsigned amp=100;
    constexpr size_t window=31744;
    std::vector<uint32_t> wave(RACH_WAVE_WORDS), chunk(window+2,0xdeadbeef);
    assert(rach_render_slice(phase,amp,0,wave.data(),wave.size())==RACH_WAVE_WORDS);
    assert(rach_render_slice(phase,amp,SIZE_MAX,chunk.data(),1)==-ERANGE);
    assert(rach_render_slice(phase,amp,1,chunk.data(),SIZE_MAX)==-ERANGE);
    assert(rach_render_slice(phase,amp,wave.size(),chunk.data(),0)==0);
    assert(rach_render_slice(phase,amp,wave.size(),chunk.data(),1)==-ERANGE);
    assert(rach_render_slice(phase,0,0,chunk.data(),1)==-EINVAL);
    for (size_t start=0;start<wave.size();start+=window) {
        size_t n=std::min(window,wave.size()-start);
        chunk[n+1]=0xdeadbeef;
        assert(rach_render_slice(phase,amp,start,chunk.data()+1,n)==(int)n);
        assert(chunk.front()==0xdeadbeef && chunk[n+1]==0xdeadbeef);
        assert(std::equal(chunk.begin()+1,chunk.begin()+1+n,wave.begin()+start));
    }

    // Independent chip-by-chip synthesis and matched filtering of the DAC words.
    std::vector<double> ri(wave.size()),rq(wave.size());
    double soft[600]={};
    const int8_t ai[]={1,0,-1,0}, aq[]={0,1,0,-1};
    auto unpack=[](unsigned x) { return (int)((x & 1023u)^512u)-512; };
    for (int k=0;k<RACH_FRAME_CHIPS;k++) {
        unsigned a=(phase[k/4]>>(2*(k%4)))&3;
        double i=0,q=0;
        for (int n=(25*k+5)/6;n<=(25*k+300)/6;n++) {
            double t=(6*n-25*k-150)/25.0, b=.22, z=4*b*t;
            double h=t==0 ? 1+b*(4/M_PI-1) :
                (sin(M_PI*t*(1-b))+z*cos(M_PI*t*(1+b)))/(M_PI*t*(1-z*z));
            ri[n]+=amp*h*ai[a];
            rq[n]+=amp*h*aq[a];
            i+=h*unpack(wave[n]);
            q+=h*unpack(wave[n]>>10);
        }
        soft[k/64]+=(i*ul.ICode()[4096+k]+q*ul.QCode()[4096+k])*dc[k%64];
    }
    for (size_t n=0;n<wave.size();n++) {
        assert((wave[n]>>20)==0);
        assert(fabs(ri[n]-unpack(wave[n]))<.55);
        assert(fabs(rq[n]-unpack(wave[n]>>10))<.55);
    }
    for (int j=0;j<600;j++) {
        assert(soft[j]!=0 && (soft[j]<0)==bits.bit(j));
        frame[j]=soft[j]<0 ? 1.0f : 0.0f;
    }
    printf("RACH waveform PASS %zu samples, 6 slices, 600 recovered bits\n",wave.size());
}

int main()
{
    uint8_t tb[32]={},phase[RACH_PHASE_BYTES];
    assert(rach_message(469,0,13,tb,31,phase,sizeof phase)<0);
    assert(rach_message(469,0,13,tb,32,phase,sizeof phase-1)<0);
    assert(rach_message(469,0,16,tb,32,phase,sizeof phase)<0);
    ViterbiR2O9 coder;
    std::mt19937 prng(469);
    unsigned frames=0;
    for (unsigned idx : {7504u,0u,8191u}) {
        UplinkScramblingCode ul(idx);
        for (unsigned sig=0;sig<16;sig++) {
            for (auto &v:tb) v=prng();
            assert(rach_message(idx/16,idx%16,sig,tb,32,phase,sizeof phase)==0);
            BitVector input(280),coded(560),matched(600),bits(600);
            input.fill(0);
            for (int n=0;n<256;n++) input[n]=(tb[n/8]>>(7-n%8))&1;
            BitVector block=input.segment(0,256),check=input.segment(256,16);
            Parity crc(TrCHConsts::mgcrc16,16,272);
            crc.writeParityWord(block,check);
            check.reverse();
            check.invert();
            input.encode(coder,coded);
            int eini[8]={};
            rateMatchComputeUlEini(560,600,TTI10ms,eini);
            assert(eini[0]==1);
            rateMatchFunc<char>(coded,matched,eini[0]);
            matched.interleavingNP(30,TrCHConsts::inter2Perm,bits);
            const auto *cc=gOVSFTree.code(8,16*sig+15);
            const auto *dc=gOVSFTree.code(6,4*sig);
            const int ii[4]={2,0,-2,0},qq[4]={0,2,0,-2};
            for (unsigned k=0;k<RACH_FRAME_CHIPS;k++) {
                int a=(phase[k/4]>>(2*(k%4)))&3;
                int i=ul.ICode()[4096+k],q=ul.QCode()[4096+k];
                int d=(ii[a]*i+qq[a]*q)*dc[k%64];
                int c=(qq[a]*i-ii[a]*q)*cc[k%256];
                unsigned bit=(k/256)%10;
                int control=bit<8 ? gRACHMessagePilots[k/2560].bit(bit) :
                    ((TrCHConsts::sTfciCodes[0]>>(2*(k/2560)+bit-8))&1);
                if (d!=(bits.bit(k/64)?-2:2) || c!=(control?-2:2)) {
                    printf("idx=%u sig=%u chip=%u data=%d expectedBit=%d ctrl=%d expectedBit=%d\n",
                        idx,sig,k,d,(int)bits.bit(k/64),c,control);
                    return 1;
                }
            }
            if (idx==7504 && sig==13) {
                SoftVector frame(600),deint(600),dec(560);
                check_wave(phase,ul,dc,bits,frame);
                frame.deInterleavingNP(30,TrCHConsts::inter2Perm,deint);
                rateMatchFunc<float>(deint,dec,eini[0]);
                BitVector decoded(280);
                dec.decode(coder,decoded);
                for (int j=0;j<272;j++) assert(decoded.bit(j)==input.bit(j));
            }
            ++frames;
        }
    }
    printf("OpenBTS reference PASS %u frames, %u complex chips, lab Viterbi payload + CRC\n",
           frames,frames*RACH_FRAME_CHIPS);
}
