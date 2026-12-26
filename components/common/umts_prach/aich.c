// SPDX-License-Identifier: AGPL-3.0-or-later
#include "umts/aich.h"
#include <errno.h>
#include <math.h>

/* AICH is 16 symbols spanning 10 + 6 across adjacent slots. Restart the
 * downlink scrambling sequence on a frame crossing, even within a reply. */
int aich_prepare(struct aich_code *c, unsigned psc, unsigned tn)
{
    if (!c || psc>=512 || tn>=15) return -EINVAL;
    uint32_t x=1,y=0x3ffff;
    for (unsigned j=0;j<16*psc;j++) x=(x>>1)|(((x^(x>>7))&1)<<17);
    uint32_t x0=x;
    for (unsigned n=0;n<tn*2560+AICH_CHIPS;n++) {
        if (n==38400) { x=x0; y=0x3ffff; }
        if (n>=tn*2560) {
            unsigned k=n-tn*2560;
            c->i[k]=1-2*(int)((x^y)&1);
            c->q[k]=1-2*__builtin_parity((x&0x8050)^(y&0xff60));
        }
        x=(x>>1)|(((x^(x>>7))&1)<<17);
        y=(y>>1)|(((y^(y>>5)^(y>>7)^(y>>10))&1)<<17);
    }
    return 0;
}
static inline int iv(uint32_t w) { return (int32_t)(w<<12)>>22; }
static inline int qv(uint32_t w) { return (int32_t)(w<<22)>>22; }
static inline unsigned index16(unsigned chip) { return (25*chip+3)/6; }
static inline float power(float x,float y) { return x*x+y*y; }

static inline float pilot_score(const uint32_t *a, unsigned s, const struct aich_code *code, unsigned count)
{
    int pi=0,pq=0;
    /* A 64-chip prefix sees constant signs on Cch,256,1 and Cch,256,2.
     * Sample all four quarters so both channels cancel in the CPICH
     * search. Keep the original 64/128 multiplies per timing hypothesis. */
    unsigned stride=256/count;
    for (unsigned j=256;j<512;j+=stride) {
        uint32_t w=a[s+index16(j)];
        pi+=iv(w)*code->i[j]+qv(w)*code->q[j];
        pq+=qv(w)*code->i[j]-iv(w)*code->q[j];
    }
    return power(pi,pq);
}

static inline unsigned seek(const uint32_t *a, const struct aich_code *code,
                            unsigned first,unsigned last,unsigned stride,unsigned count)
{
    float best=0;
    unsigned peak=first;
    for (unsigned s=first;s<=last;s+=stride) {
        float p=pilot_score(a,s,code,count);
        if (p>best) { best=p; peak=s; }
    }
    return peak;
}

static inline int decide(const uint32_t *a, size_t na, const uint32_t *b, const struct aich_code *code,
                         unsigned peak, unsigned symbols, struct aich_result *r)
{
    r->offset_samples=(int)peak-AICH_LEAD;
    float pp=0,aa=0,energy=0,dot[16];
    for (unsigned sym=0;sym<symbols;sym++) {
        int pi=0,pq=0,ai=0,aq=0;
        uint32_t e=0;
        for (unsigned j=sym*256;j<(sym+1)*256;j++) {
            unsigned n=peak+index16(j);
            uint32_t w=n<na ? a[n] : b[n-na];
            int i=iv(w)*code->i[j]+qv(w)*code->q[j];
            int q=qv(w)*code->i[j]-iv(w)*code->q[j];
            int sign=(j&64) ? -1 : 1; /* C_ch,256,2 */
            pi+=i; pq+=q;
            ai+=sign*i; aq+=sign*q;
            e+=(uint32_t)(i*i+q*q);
        }
        /* Same I/Q sign for both bits of an AICH symbol. The pilot
         * cancels channel phase independently on every symbol. */
        pp+=power(pi,pq); aa+=power(ai,aq); energy+=e;
        dot[sym]=(float)pi*ai+(float)pq*aq;
    }
    if (!energy || !pp || !aa) return 0;
    r->pilot=pp/(256*energy);
    float winning=0;
    int signature=-1;
    for (int s=0;s<16;s++) {
        float sum=0;
        for (unsigned k=0;k<symbols;k++) sum+=__builtin_parity((unsigned)(s&k)) ? -dot[k] : dot[k];
        if (fabsf(sum)>fabsf(winning)) { winning=sum; signature=s; }
    }
    r->amplitude=winning/pp;
    r->coherence=winning*winning/(pp*aa);
    /* A silent code must not become an ACK just because one projection
     * wins. These are lab thresholds for pilot amplitude 5, common 2. */
    if (r->pilot>=.07f && fabsf(r->amplitude)>=.12f && r->coherence>=.55f) {
        r->signature=signature;
        r->indication=winning>0 ? 1 : -1;
    }
    return 0;
}

int aich_decode(const uint32_t *a, size_t na, const uint32_t *b, size_t nb,
                unsigned psc, unsigned slot, struct aich_code *code,
                struct aich_result *r)
{
    if (!a || !code || !r || psc>=512 || slot>=15 || na<4096 ||
        (na<AICH_WORDS && (!b || nb<AICH_WORDS-na))) return -EINVAL;
    *r=(struct aich_result){.signature=-1};
    aich_prepare(code,psc,slot);
    unsigned peak=seek(a,code,AICH_LEAD-192,AICH_LEAD+192,1,128);
    return decide(a,na,b,code,peak,16,r);
}

int aich_early(const uint32_t *a, size_t n, const struct aich_code *code,
               int hint, struct aich_result *r)
{
    if (!a || !code || !r || n<AICH_EARLY_WORDS || hint < -192 || hint > 192) return -EINVAL;
    *r=(struct aich_result){.signature=-1};
    /* At 25/6 samples per chip the coarse grid is never more than one
     * sample away. Refine locally using CPICH only, independent of AI. */
    /* Bound the highest refined index even at the extreme +192 hint. */
    _Static_assert(AICH_LEAD+192+30+2+(2559*25+3)/6<AICH_EARLY_WORDS,
                   "early AICH search exceeds capture");
    unsigned center=AICH_LEAD+hint;
    unsigned peak=seek(a,code,center-30,center+30,3,64);
    peak=seek(a,code,peak-2,peak+2,1,128);
    return decide(a,n,NULL,code,peak,10,r);
}
