// SPDX-License-Identifier: AGPL-3.0-or-later
#include "umts/prach.h"
#include "umts/dpcch.h"
#include <vector>
#include "UMTSCodes.h"
#include "TurboCoder.h"
#include "UMTSL1Const.h"
#include "UMTSRadioModemSequences.h"
#include <cstdio>
#include <cassert>
#include <cmath>
#include <cerrno>
#include "Configuration.h"
ConfigurationTable gConfig(":memory:");
using namespace UMTS;
int main()
{
	std::vector<prach_chip> control_chips(DPCCH_CHIPS);
	uint8_t control[15];
	for (unsigned slot=0;slot<15;slot++) control[slot]=(slot+3)%16;
	for (unsigned code : {0u,2460208u,0xffffffu}) {
		UplinkScramblingCode ul(code);
		assert(!dpcch_chips(code,control,control_chips.data(),DPCCH_CHIPS));
		for (unsigned k=0;k<DPCCH_CHIPS;k++) {
			unsigned slot=k/2560,bit=(k/256)%10;
			bool invert=bit<6 ? gPilotPatterns[3][slot].bit(bit) :
				((control[slot]>>(9-bit))&1);
			int symbol=invert ? -1 : 1;
			assert(control_chips[k].i==-symbol*ul.QCode()[k]);
			assert(control_chips[k].q==symbol*ul.ICode()[k]);
		}
	}
	std::vector<uint32_t> frame(DPCCH_WORDS),split(DPCCH_WORDS);
	assert(dpcch_render(control_chips.data(),12,0,frame.data(),frame.size())==DPCCH_WORDS);
	for (unsigned pos=0;pos<DPCCH_WORDS;) {
		unsigned count=std::min(31744u,DPCCH_WORDS-pos);
		assert(dpcch_render(control_chips.data(),12,pos,split.data()+pos,count)==(int)count);
		pos+=count;
	}
	assert(frame==split);
	puts("DPCCH OpenBTS chip comparison passed 115200/115200, six slices identical to full frame");
	TrCHConsts::initTfciCodes();
	UplinkScramblingCode ul(2460208);
	uint8_t tb[48];
	uint32_t seed=0x6e20b;
	for (unsigned trial=0;trial<32;trial++) {
		for (auto &octet : tb) {
			seed=1664525u*seed+1013904223u;
			octet=seed>>24;
		}
		tb[47]&=240;
		assert(!dpdch_chips(2460208,tb,control_chips.data(),DPCCH_CHIPS));
		BitVector input(396),check(16),encoded(1200),onair(1200);
		for (unsigned j=0;j<380;j++) input[j]=(tb[j/8]>>(7-j%8))&1;
		BitVector payload=input.segment(0,380);
		Parity parity(TrCHConsts::mgcrc16,16,396);
		parity.writeParityWord(payload,check);check.reverse();check.invert();
		check.copyToSegment(input,380,16);
		TurboInterleaver perm(396);ViterbiTurbo turbo;
		input.encode(turbo,encoded,perm);
		encoded.interleavingNP(30,TrCHConsts::inter2Perm,onair);
		for (unsigned k=0;k<38400;k++) {
			unsigned slot=k/2560,bit=(k/256)%10;
			bool cb=bit<6 ? gPilotPatterns[3][slot].bit(bit) :
			    bit<8 ? ((TrCHConsts::sTfciCodes[1]>>(slot*2+bit-6))&1) : !(slot%2);
			int control=cb ? -1 : 1;
			int data=(onair.bit(k/32) ? -1 : 1)*gOVSFTree.code(5,8)[k%32];
			assert(control_chips[k].i==data*ul.ICode()[k]-control*ul.QCode()[k]);
			assert(control_chips[k].q==data*ul.QCode()[k]+control*ul.ICode()[k]);
		}
		// OpenBTS receives frame 4 starting on a long slot. Model the exact
		// active samples at 16 Msps and zero energy during each refill.
		for (unsigned short_words : {DCH_SHORT_WORDS,DCH_WIRED_SHORT_WORDS}) {
			SoftVector observed(1200), ordered(1200);
			BitVector recovered(396);
			float tfci[30];
			for (unsigned slot=0;slot<15;slot++) {
				unsigned length=slot%2 ? short_words : DCH_LONG_WORDS;
				for (unsigned bit=0;bit<80;bit++) {
					unsigned present=0;
					for (unsigned j=0;j<32;j++)
						present+=((32*bit+j)*25+3)/6<length;
					observed[slot*80+bit]=.5f+(onair.bit(slot*80+bit) ? .499f : -.499f)*present/32;
				}
				for (unsigned bit=0;bit<2;bit++) {
					unsigned present=0;
					for (unsigned j=0;j<256;j++)
						present+=(((6+bit)*256+j)*25+3)/6<length;
					bool one=(TrCHConsts::sTfciCodes[1]>>(2*slot+bit))&1;
					tfci[2*slot+bit]=.5f+(one ? .499f : -.499f)*present/256;
				}
			}
			assert(findTfci(tfci,2)==1);
			observed.deInterleavingNP(30,TrCHConsts::inter2Perm,ordered);
			ordered.decode(turbo,recovered,perm);
			for (unsigned bit=0;bit<396;bit++) assert(recovered.bit(bit)==input.bit(bit));
		}
	}
	puts("DPDCH and DPCCH match OpenBTS on 1228800 composite chips; alternating-window decoder recovered 32/32 TFCIs, payloads and CRCs for each of the USB and wired layouts");
	prach_chip chips[PRACH_CHIPS];
	uint32_t d[PRACH_WORDS];
	assert(prach_chips(512,0,0,chips)==-EINVAL);
	assert(prach_chips(0,16,0,chips)==-EINVAL);
	assert(prach_chips(0,0,16,chips)==-EINVAL);
	assert(prach_render(chips,80,d,PRACH_WORDS-1)==-ENOSPC);
	for (unsigned code : {0u,7504u,8191u}) {
		UplinkScramblingCode ul(code);
		for (int sig=0; sig<16; sig++) {
			assert(!prach_chips(code/16,code%16,sig,chips));
			for (int k=0;k<4096;k++) {
				const int v=ul.ICode()[k]*(gRACHSignatures[sig].bit(k%16)?-1:1);
				double a=M_PI/4+M_PI/2*(k%4);
				assert(chips[k].i==(cos(a)>0?v:-v) && chips[k].q==(sin(a)>0?v:-v));
			}
		}
	}
	puts("OpenBTS chip comparison passed 196608/196608");
	for (int sub=0;sub<12;sub++) for (int offset : {3,5}) for (int n=0;n<120;n++) {
		int t=(n+offset)%120, slot=t%15;
		int ix=gRACHSubchannels[sub][t/15];
		assert(prach_access(n/15,n%15,sub,offset)==(ix>=0 && ix*2%15==slot));
	}
	puts("Access slots passed 2880/2880");
	assert(!prach_chips(469,0,13,chips));
	assert(prach_render(chips,80,d,PRACH_WORDS)==PRACH_WORDS);
	uint32_t h=0;
	for (auto v:d) h=h*131+v;
	assert(h==0x165ef720);
	// Independent sample check using the continuous-time RRC equation
	// at the 16 MHz clock. Verify the 1024-chip detector span as well.
	double sum=0,energy=0;
	for (int n=0;n<PRACH_WORDS;n++) {
		double t=(n-25)*6.0/25, i=0,q=0;
		for (int k=std::max(0,(int)ceil(t-6)); k<=std::min(4095,(int)floor(t+6)); k++) {
			double d=t-k, b=.22, a=4*b*d;
			double pulse=d==0 ? 1+b*(4/M_PI-1) :
				(sin(M_PI*d*(1-b))+a*cos(M_PI*d*(1+b)))/(M_PI*d*(1-a*a));
			i+=chips[k].i*pulse;
			q+=chips[k].q*pulse;
		}
		int di=(int32_t)(d[n]<<22)>>22, dq=(int32_t)(d[n]<<12)>>22;
		assert(fabs(di-80*i)<.53 && fabs(dq-80*q)<.53);
		if (t>=256 && t<1280) {
			sum+=i*di+q*dq;
			energy+=i*i+q*q;
		}
	}
	assert(fabs(sum/energy-80)<.05);
	printf("lab words=%u hash=%08x\n",PRACH_WORDS,h);
}
