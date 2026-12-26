// SPDX-License-Identifier: AGPL-3.0-or-later
/* Synthetic 16 MS/s captures with a common pilot and an idle SF64 DCH.
 * Use the scanner's independent scrambling generator. Leave the actual
 * gaps between the 1 ms pages and step the timing between frames. */
#include "umts/fach.h"
#include "umts/umts_codes.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

enum { FRAMES=5, PAGES=60, NOMINAL=120000 };
static int8_t re[38400],im[38400];
static struct fach_work work;
static struct fach_page pages[PAGES];
static uint32_t samples[PAGES][FACH_WORDS];
static struct fach_dch_frame out[FRAMES];

static void check(int delta, int gap)
{
    memset(samples,0,sizeof samples);
    for (int f=0;f<FRAMES;f++) {
        if (gap && f==2) continue;
        int at=NOMINAL+160000*f+136+(f>=2 ? delta : 0);
        for (int k=0;k<38400;k++) {
            int index=at+(25*k+3)/6;
            /* Code 2 is positive for 16 chips then negative for 16.
             * A positive real symbol produces the all-zero format. */
            int amp=8+((k&16) ? -4 : 4);
            /* Hold each chip for the coarse two-sample search. */
            for (int j=index-1;j<=index+2;j++) {
                assert(j>=0 && j/16000<PAGES);
                if (j%16000>=FACH_WORDS) continue;
                samples[j/16000][j%16000]=((uint32_t)(uint8_t)(re[k]*amp)<<12)
                                        | ((uint32_t)(uint8_t)(im[k]*amp)<<2);
            }
        }
    }
    int n=fach_dch_demod(pages,PAGES,NOMINAL,&work,2,out,FRAMES);
    assert(n==FRAMES);
    for (int f=0;f<n;f++) {
        if (gap && f==2) {
            assert(!out[f].pilot_permille && !out[f].tfci0 && !out[f].tfci1);
            continue;
        }
        int pos=NOMINAL+160000*f+136+(f>=2 ? delta : 0);
        assert((int)out[f].first>=pos-1 && (int)out[f].first<=pos+2);
        assert(out[f].pilot_permille>700);
        assert(out[f].tfci0>=110 && out[f].tfci1<70);
    }
}

int main(void)
{
    umts_dl_scramble(16*469,38400,re,im);
    for (int i=0;i<PAGES;i++) {
        pages[i].first=16000*i;
        pages[i].words=samples[i];
    }
    check(0,0);
    check(192,0);
    check(-191,0);
    check(192,1);
    puts("PASS DCH timing, forward and backward sample steps and one missing frame");
}
