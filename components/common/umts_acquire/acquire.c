// SPDX-License-Identifier: AGPL-3.0-or-later
/* Portable receive and clock recovery for the isolated S31 Band VII lab.
 * The capture origin is the same filtered sample timestamp as emit_iq(). */
#include "umts/acquire.h"
#include "umts/umts_codes.h"
#include "umts/umts_bch.h"
#include "umts/umts_si.h"
#include <errno.h>
#include <math.h>
#include <stdbool.h>
#include <string.h>
#include <stdlib.h>

enum { FRAME=38400, SLOT=2560, CHIPS=11058, HISTORY=12, SLOTS=4*ACQ_LIMIT };
struct observation { uint16_t fn; unsigned char slot; int8_t soft[18]; };
struct sample { int16_t r,i; };
struct acq {
    int8_t re[FRAME+CHIPS], im[FRAME+CHIPS];
    struct sample x[CHIPS];
    struct observation row[SLOTS];
    uint16_t basis[2][270];
    int8_t sign[2048];
    int32_t scores[4096][4];
    float si[2][270];
    struct acq_lock history[HISTORY];
    uint64_t last, base, at;
    unsigned mhz, rows, count, streak, origin, scored, headers;
    bool verified;
};

_Static_assert(ACQ_ALIGN%_Alignof(struct acq)==0,"acquisition workspace alignment");
_Static_assert((CHIPS*25+5)/6+1<ACQ_SAMPLES,"filter extends past capture");

size_t acq_bytes(void) { return sizeof(struct acq); }

struct acq *acq_init(void *mem, size_t bytes, unsigned mhz)
{
    if (!mem || bytes<sizeof(struct acq) || (uintptr_t)mem%ACQ_ALIGN
        || !mhz || mhz>1000) return NULL;
    struct acq *a=mem;
    memset(a,0,sizeof *a);
    a->mhz=mhz;
    umts_dl_scramble(469*16,FRAME,a->re,a->im);
    memcpy(a->re+FRAME,a->re,CHIPS);
    memcpy(a->im+FRAME,a->im,CHIPS);
    /* Store the eleven SFN basis vectors instead of a 4096 x 270 table.
     * BCH CRC, coding and interleaving are linear over the input bits. */
    for (int j=0;j<11;j++) {
        uint8_t tb[246]={0}, out[2][270];
        tb[10-j]=1;
        umts_bch_encode(tb,out[0],out[1]);
        for (int h=0;h<2;h++) for (int k=0;k<270;k++)
            a->basis[h][k]|=out[h][k]<<j;
    }
    for (unsigned j=0;j<2048;j++) a->sign[j]=1-2*__builtin_parity(j);
    return a;
}

/* At 25/6 samples/chip, phase 0 and phase 1 differ by half a chip.
 * A short symmetric filter keeps the centre timestamp unchanged. */
static void sample(struct acq *a, const int8_t *iq, int q, int n, int dc0, int dc1)
{
    for (int k=0;k<n;k++) {
        int j=((2*k+q)*25+6)/12;
        const int8_t *x=iq+2*j;
        int r=x[0]*2+x[2]+(j ? x[-2] : x[0]);
        int i=x[1]*2+x[3]+(j ? x[-1] : x[1]);
        a->x[k]=(struct sample){r-dc0,i-dc1};
    }
}

/* Correlate in short coherent stretches to tolerate the initial LO error. */
static float power(const struct acq *a, int offset, int blocks)
{
    const int8_t *r=a->re+FRAME-offset, *i=a->im+FRAME-offset;
    float sum=0;
    for (int b=0;b<blocks;b++) {
        int u=0,v=0;
        for (int k=256*b;k<256*(b+1);k++) {
            int xr=a->x[k].r, xi=a->x[k].i;
            u+=xr*r[k]+xi*i[k];
            v+=xi*r[k]-xr*i[k];
        }
        sum+=(float)u*u+(float)v*v;
    }
    return sum;
}

static int pilot(struct acq *a, const int8_t *iq, uint64_t tick, struct acq_lock *l)
{
    int dc0=0,dc1=0;
    for (int j=0;j<ACQ_SAMPLES;j++) { dc0+=iq[2*j]; dc1+=iq[2*j+1]; }
    dc0=dc0*4/ACQ_SAMPLES;
    dc1=dc1*4/ACQ_SAMPLES;
    int centre=FRAME/2, width=FRAME/2;
    if (a->count) {
        int64_t gap=(int64_t)(tick-a->last);
        int64_t period=10000*a->mhz;
        int64_t delta=(int64_t)a->at-(int64_t)tick;
        centre=(int)llround((delta%period)*3.84/a->mhz);
        width=8+(int)(gap/period)/4;
    }
    int best=0,phase=0;
    float high=-1;
    for (int q=0;q<2;q++) {
        sample(a,iq,q,512,dc0,dc1);
        for (int k=centre-width;k<centre+width;k++) {
            int off=(k+2*FRAME)%FRAME;
            float p=power(a,off,2);
            if (p>high) { high=p; best=off; phase=q; }
        }
    }
    /* Refine the coarse lag over the full capture before decoding any bits. */
    int initial=best;
    high=-1;
    for (int q=0;q<2;q++) {
        sample(a,iq,q,CHIPS,dc0,dc1);
        for (int j=-2;j<=2;j++) {
            int off=(initial+j+FRAME)%FRAME;
            float p=power(a,off,CHIPS/256);
            if (p>high) { high=p; best=off; phase=q; }
        }
    }
    sample(a,iq,phase,CHIPS,dc0,dc1);
    float e=0,real=0,imag=0,prev_r=0,prev_i=0,peak=0;
    for (int b=0;b<CHIPS/256;b++) {
        int u=0,v=0;
        for (int k=b*256;k<(b+1)*256;k++) {
            int j=FRAME-best+k;
            int r=a->x[k].r,i=a->x[k].i;
            e+=r*r+i*i;
            a->x[k]=(struct sample){r*a->re[j]+i*a->im[j],i*a->re[j]-r*a->im[j]};
            u+=a->x[k].r; v+=a->x[k].i;
        }
        real+=prev_r*u+prev_i*v;
        imag+=prev_r*v-prev_i*u;
        if (b%2) peak+=(u+prev_r)*(u+prev_r)+(v+prev_i)*(v+prev_i);
        prev_r=u; prev_i=v;
    }
    if (!(e>0) || high<20*e) return -ENODATA;
    l->peak=peak/(2*e);
    l->hz=atan2f(imag,real)*2387.324146f;
    return 2*best+phase;
}

/* The P-CCPCH uses opposite signs on the two halves of each symbol.
 * Estimate the phase from the CPICH on that same symbol. */
static void demod(struct acq *a, int j, int frame, unsigned slot)
{
    struct observation *s=&a->row[a->rows++];
    s->fn=(unsigned)frame&4095;
    s->slot=slot;
    float soft[18],norm=0;
    for (int h=0;h<9;h++) {
        int r=0,i=0,u=0,v=0;
        for (int k=0;k<256;k++) {
            struct sample x=a->x[j+(h+1)*256+k];
            r+=x.r; i+=x.i;
            u+=k<128 ? x.r : -x.r;
            v+=k<128 ? x.i : -x.i;
        }
        float x=(float)u*r+(float)v*i, y=(float)v*r-(float)u*i;
        float scale=1/(sqrtf((float)r*r+(float)i*i)+1e-5f);
        soft[h*2]=(x-y)*scale;
        soft[h*2+1]=(x+y)*scale;
        norm+=fabsf(soft[h*2])+fabsf(soft[h*2+1]);
    }
    for (int k=0;k<18;k++) {
        float x=norm>0 ? soft[k]*720/norm : 0;
        s->soft[k]=(int8_t)lrintf(fminf(127,fmaxf(-127,x)));
    }
}

int acq_push(struct acq *a, const int8_t *iq, size_t samples, uint64_t tick,
             struct acq_lock *l)
{
    if (!a) return -EINVAL;
    a->verified=false;
    if (!iq || samples!=ACQ_SAMPLES || !l || !tick || tick>INT64_MAX-10000000 ||
        a->count>=ACQ_LIMIT || (a->count && (tick<=a->last ||
        tick-a->last>5000000ULL*a->mhz))) return -EINVAL;
    int half=pilot(a,iq,tick,l);
    if (half<0) { a->streak=0; return half; }
    a->last=tick;
    a->at=tick+llround(half*a->mhz/7.68);
    if (!a->count) a->base=a->at;
    int64_t dt=(int64_t)a->at-(int64_t)a->base;
    if (dt<0) return -ERANGE;
    l->frame=(dt+5000*a->mhz)/(10000*a->mhz);
    l->error_chips=(float)((dt-(int64_t)l->frame*10000*a->mhz)*3.84/a->mhz);
    a->history[a->count%HISTORY]=*l;
    a->count++;
    a->streak++;
    int off=half/2;
    for (int j=off%SLOT;j+SLOT<=CHIPS;j+=SLOT) {
        int slot=(j-off+FRAME)%FRAME/SLOT;
        demod(a,j,(int)l->frame-(j<off),slot);
    }
    return 0;
}

/* Only the first eleven encoder inputs are independent of the SI body.
 * Accumulate all frame hypotheses and both IQ orderings. A sign flip of
 * either axis costs no extra workspace. Only the native orientation may win. */
static int clock_fit(struct acq *a)
{
    static const unsigned col[]={0,12,25,6,18,3,15,26,9,22,2};
    for (;a->scored<a->rows;a->scored++) {
        const struct observation *p=&a->row[a->scored];
        for (unsigned j=0;j<11;j++) {
            unsigned k=col[j]*9;
            if (k/18!=p->slot) continue;
            int i=p->soft[k%18], q=p->soft[(k%18)^1];
            if (i) a->headers++;
            for (unsigned s=0;s<4096;s++) {
                unsigned t=(s+p->fn)&4095;
                int sign=a->sign[a->basis[t&1][k] & (t>>1)];
                a->scores[s][k&1]+=sign*i;
                a->scores[s][2+(k&1)]+=sign*q;
            }
        }
    }
    if (a->headers<12) return -ENODATA;
    int best=0, other=0;
    for (unsigned s=0;s<4096;s++) {
        int32_t *v=a->scores[s];
        int main=v[0]+v[1];
        if (main>best) { other=best>other ? best : other; best=main; a->origin=s; }
        else if (main>other) other=main;
        int alt=abs(v[0]-v[1]);
        if (-main>other) other=-main;
        if (alt>other) other=alt;
        alt=abs(v[2])+abs(v[3]);
        if (alt>other) other=alt;
    }
    return best>other ? 0 : -ENODATA;
}

static int read_si(struct acq *a, unsigned period, unsigned pos, unsigned type,
                   uint8_t tb[246], struct umts_si_message *b)
{
    int seen=0;
    memset(a->si,0,sizeof a->si);
    for (unsigned i=0;i<a->rows;i++) {
        const struct observation *p=&a->row[i];
        unsigned s=(a->origin+p->fn)&4095, h=s&1;
        if ((s&~1U)%period!=pos) continue;
        seen|=1<<h;
        for (unsigned j=0;j<18;j++) {
            unsigned k=p->slot*18+j;
            int sign=a->sign[a->basis[h][k]&((s^pos)>>1)];
            a->si[h][k]+=sign*p->soft[j];
        }
    }
    if (seen!=3 || !umts_bch_decode(a->si[0],a->si[1],tb) ||
        umts_si_decode(tb,246,b) || b->sfn!=pos || b->count!=1 || b->part[0].type!=type)
        return -ENODATA;
    return 0;
}

int acq_verify(struct acq *a)
{
    if (!a) return -EINVAL;
    a->verified=false;
    if (a->count<32 || a->streak<HISTORY || clock_fit(a)) return -ENODATA;
    struct umts_si_message b;
    struct umts_si_mib mib;
    uint8_t tb[246],bits[466];
    if (read_si(a,8,0,0,tb,&b) || umts_si_read_mib(b.part,&mib)) return -ENODATA;
    if (strcmp(mib.mcc,"001") || strcmp(mib.mnc,"01")) return -EPROTO;
    const struct umts_si_ref *r=NULL;
    for (unsigned j=0;j<mib.count;j++) if (mib.ref[j].type==5) {
        if (r) return -EPROTO;
        r=&mib.ref[j];
    }
    if (!r || r->period!=16 || r->position!=10 || r->segments!=3) return -EPROTO;
    struct umts_si_assembly state={.bits=bits,.capacity=sizeof bits};
    struct umts_si_part complete;
    unsigned pos=r->position;
    for (unsigned j=0;j<3;j++) {
        if (j) pos=(pos+(r->offsets ? r->offset[j-1] : 2))%r->period;
        if (pos!=10+2*j) return -EPROTO;
        if (read_si(a,r->period,pos,5,tb,&b)) return -ENODATA;
        if ((!j && b.part->count!=3) || (j && b.part->index!=j) ||
            umts_si_append(&state,b.part,&complete)!=(int)(j==2)) return -EPROTO;
    }
    if (complete.nbits!=sizeof bits) return -EPROTO;
    a->verified=true;
    return 0;
}

int acq_predict(const struct acq *a, uint64_t now, struct acq_target *out)
{
    if (!a || !out) return -EINVAL;
    memset(out,0,sizeof *out);
    if (!a->verified || now<a->last || now-a->last>2000000ULL*a->mhz) return -ENODATA;
    const struct acq_lock *l=&a->history[(a->count-1)%HISTORY];
    if (l->peak<60 || fabsf(l->hz)>=250) return -ERANGE;
    /* Centre frame numbers for numerical stability over the SFN rollover. */
    double x=0,y=0,xx=0,xy=0;
    for (int i=0;i<HISTORY;i++) {
        double f=(int)a->history[i].frame-(int)l->frame, e=a->history[i].error_chips;
        x+=f; y+=e; xx+=f*f; xy+=f*e;
    }
    double den=HISTORY*xx-x*x;
    if (den<=0) return -ERANGE;
    double slope=(HISTORY*xy-x*y)/den, b=(y-slope*x)/HISTORY, residual=0;
    for (int i=0;i<HISTORY;i++) {
        double f=(int)a->history[i].frame-(int)l->frame;
        residual=fmax(residual,fabs(a->history[i].error_chips-(f*slope+b)));
    }
    if (fabs(slope)>.25 || residual>1.5) return -ERANGE;
    double ticks=(FRAME+slope)*a->mhz/3.84;
    unsigned frame=(a->origin+l->frame)&4095;
    unsigned n=(unsigned)llround(((int64_t)now-(int64_t)a->at+170000*a->mhz)*15/ticks);
    /* Detector looks five slots later. Include the six-chip filter delay. */
    n+=(21+24-(frame*15+n)%24)%24;
    uint64_t target=a->at+llround(n*ticks/15+36*a->mhz/3.84);
    if (target<=now+100000ULL*a->mhz || target>=now+240000ULL*a->mhz) return -ERANGE;
    *out=(struct acq_target){target,a->origin,(frame*15+n)%61440,residual,slope};
    return 0;
}
