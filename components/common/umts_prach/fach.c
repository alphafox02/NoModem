/* SPDX-License-Identifier: AGPL-3.0-or-later */
#include "umts/fach.h"
#include <errno.h>
#include <string.h>

/* Lab primary scrambling code 469. The frame repeats every 38400 chips. */
static void reference(struct fach_work *w)
{
    uint32_t x=1,y=0x3ffff;
    for (int i=0;i<16*469;i++) x=(x>>1)|(((x^(x>>7))&1)<<17);
    for (int i=0;i<38400;i++) {
        w->i[i]=1-2*(int)((x^y)&1);
        w->q[i]=1-2*__builtin_parity((x&0x8050)^(y&0xff60));
        x=(x>>1)|(((x^(x>>7))&1)<<17);
        y=(y>>1)|(((y^(y>>5)^(y>>7)^(y>>10))&1)<<17);
    }
}

/* Hold the missing samples between pages at zero. Never splice out time. */
static inline uint32_t sample(const struct fach_page *p,unsigned n,unsigned *page,int k)
{
    if (k<0) return 0;
    unsigned t=(unsigned)k;
    while (*page+1<n && t>=p[*page+1].first) ++*page;
    unsigned j=t-p[*page].first;
    return j<FACH_WORDS ? p[*page].words[j] : 0;
}
static inline void chip(uint32_t v,int i,int q,int *re,int *im)
{
    int a=(int32_t)(v<<12)>>24,b=(int32_t)(v<<22)>>24;
    *re=a*i+b*q;
    *im=b*i-a*q;
}

static int align(const struct fach_page *p,unsigned n,const struct fach_work *w,int at,int radius)
{
    int best=at;
    int64_t peak=0;
    for (int d=-radius;d<=radius;d++) {
        unsigned page=0;
        int i=0,q=0;
        for (int j=256;j<768;j++) {
            uint32_t v=sample(p,n,&page,at+d+(j*25+3)/6);
            int a,b;
            chip(v,w->i[j],w->q[j],&a,&b);
            i+=a; q+=b;
        }
        int64_t power=(int64_t)i*i+(int64_t)q*q;
        if (power>peak) { peak=power; best=at+d; }
    }
    return best;
}

/* CPICH estimate over 256 chips for four Cch,64,2 symbols. TFCI 1
 * repeats the 32-bit codeword LSB first in the first four symbols
 * of each slot. The rest is 72 payload bits per slot. */
static int demod(const struct fach_page *p,unsigned n,struct fach_work *w,int at)
{
    static const unsigned perm[30]={0,20,10,5,15,25,3,13,23,8,18,28,1,11,21,
                                    6,16,26,4,14,24,19,9,29,12,2,7,22,27,17};
    unsigned page=0,h=0,t=0;
    int match=0;
    for (int sym=0;sym<150;sym++) {
        int i=0,q=0,re[4]={0},im[4]={0};
        for (int j=0;j<256;j++) {
            int k=256*sym+j,a,b;
            uint32_t v=sample(p,n,&page,at+(k*25+3)/6);
            chip(v,w->i[k],w->q[k],&a,&b);
            i+=a; q+=b;
            int sign=(j&16) ? -1 : 1;
            re[j/64]+=sign*a;
            im[j/64]+=sign*b;
        }
        for (int j=0;j<4;j++) {
            int a=re[j]*i+im[j]*q, b=im[j]*i-re[j]*q;
            int ll[2]={(a-b)/4096,(a+b)/4096};
            for (int bit=0;bit<2;bit++) {
                if (sym%10==0) {
                    unsigned expected=(0x2aaad555u>>(t++%32))&1;
                    if (ll[bit] && (unsigned)(ll[bit]<0)==expected) match++;
                } else {
                    w->llr[(h%36)*30+perm[h/36]]=ll[bit];
                    ++h;
                }
            }
        }
    }
    return match;
}

/* Combine the 320 repeated bits while decoding the terminated K=9
 * stream. One bit per state per step for traceback. */
static int transport(struct fach_work *w,uint8_t tb[45])
{
    int32_t *old=w->metric[0],*next=w->metric[1];
    for (int j=0;j<256;j++) old[j]=j ? -100000000 : 0;
    int e=1,h=0;
    for (int k=0;k<380;k++) {
        int v[2];
        for (int j=0;j<2;j++) {
            v[j]=w->llr[h++];
            e-=640;
            if (e<=0) { e+=1520; v[j]+=w->llr[h++]; }
        }
        memset(w->decisions[k],0,sizeof w->decisions[k]);
        for (unsigned s=0;s<256;s++) {
            unsigned u=s<<1, prev=u&255;
            int m=(__builtin_parity(u&0561) ? -v[0] : v[0])
                 +(__builtin_parity(u&0753) ? -v[1] : v[1]);
            int x=old[prev]+m, y=old[prev+1]-m;
            next[s]=x;
            if (y>x) { next[s]=y; w->decisions[k][s/32]|=1u<<(s%32); }
        }
        int32_t *swap=next; next=old; old=swap;
    }
    unsigned state=0,check=0,crc=0;
    memset(tb,0,45);
    for (int k=379;k>=0;k--) {
        unsigned bit=state>>7;
        if (k<360) tb[k/8]|=bit<<(7-k%8);
        else if (k<372) check|=bit<<(k-360);
        state=((state<<1)&255)|((w->decisions[k][state/32]>>(state%32))&1);
    }
    for (unsigned k=0;k<360;k++) {
        unsigned bit=(tb[k/8]>>(7-k%8))&1;
        crc=((crc<<1)&4095)^((bit^(crc>>11)) ? 0x80f : 0);
    }
    return crc==check;
}

static uint32_t bits(const uint8_t *p,unsigned start,unsigned len)
{
    uint32_t x=0;
    for (unsigned k=start;k<start+len;k++) x=(x<<1)|((p[k/8]>>(7-k%8))&1);
    return x;
}

/* Only the OpenBTS Release 3 option bitmap, 15 synthetic digits,
 * no activation time, both temporary identifiers and CELL_FACH.
 * The remaining SRB configuration is retained for host ASN.1 validation. */
static int setup(struct fach_setup *r)
{
    const uint8_t *p=r->pdu;
    if (bits(p,0,16)!=0x3180 || bits(p,16,7)!=9 || bits(p,133,2)!=1) return 0;
    for (unsigned i=0;i<15;i++) if (bits(p,23+4*i,4)!=i%10) return 0;
    r->transaction=bits(p,83,2);
    r->u_rnti=bits(p,85,32);
    r->c_rnti=bits(p,117,16);
    return 1;
}

/* Downlink AM SN 1 immediately follows the single SRB2 SMC. This
 * receiver accepts one contiguous SDU, not general AM concatenation. */
static void bearer_block(struct fach_bearer *r,const uint8_t *tb)
{
    if (r->complete || r->invalid) return;
    unsigned sn=bits(tb,25,12);
    if (sn!=r->segments+1 || (tb[4]&3)>1) { r->invalid=1; return; }
    unsigned offset=5,n=40;
    if (tb[4]&1) {
        n=tb[offset++]>>1;
        if (tb[5]&1) {
            if (tb[offset]!=0xfe && tb[offset]!=0xfc) { r->invalid=1; return; }
            offset++;
        }
        if (n>45-offset || (!(tb[5]&1) && n!=39)) { r->invalid=1; return; }
        r->complete=1;
    }
    if (n>sizeof r->sdu-r->bytes) { r->invalid=1; return; }
    memcpy(r->sdu+r->bytes,tb+offset,n);
    r->bytes+=n;
    r->segments++;
}

static int scan(const struct fach_page *pages,unsigned count,unsigned nominal,struct fach_work *w,
                struct fach_setup *r,uint16_t crnti,struct fach_status *status,
                struct fach_pair *pair,struct fach_after_reply *after,
                struct fach_after_complete *complete,unsigned ack_lsn,
                struct fach_bearer *bearer)
{
    if (!pages || !count || count>256 || nominal>=160000 || !w) return -EINVAL;
    for (unsigned j=0;j<count;j++)
        if (!pages[j].words || pages[j].first>4200000 ||
            (j && pages[j].first<pages[j-1].first+FACH_WORDS)) return -EINVAL;
    reference(w);
    int limit=(int)pages[count-1].first+FACH_WORDS;
    int at=(int)nominal,seq=-1;
    unsigned page=0;
    int reacquire=0;
    for (unsigned f=0;at+160000<=limit;f++,at+=160000) {
        int radius=f ? 4 : 128;
        if (after || complete) {
            /* A timed retry may leave whole frames uncaptured. Skip
             * those frames, then reacquire CPICH after oscillator drift. */
            unsigned probe=(unsigned)at+1067; /* chip 256, as in align() */
            while (page+1<count && pages[page+1].first<=probe) page++;
            if (page+1<count && probe>=pages[page].first+FACH_WORDS &&
                (unsigned)at+160000<=pages[page+1].first) {
                reacquire=1;
                continue;
            }
            if (reacquire && probe<pages[page].first+FACH_WORDS) {
                radius=32;
            }
        }
        at=align(pages,count,w,at,radius);
        int expected=seq;
        seq=-1;
        if (demod(pages,count,w,at)<88) continue;
        reacquire=0;
        uint8_t tb[45];
        if (!transport(w,tb)) continue;
        if (bearer) {
            bearer->crc_count++;
            if ((tb[0]>>4)!=13 || bits(tb,4,16)!=crnti) continue;
            if ((tb[2]&15)==2) {
                if (tb[3]==2 && bits(tb,32,12)==5) bearer->ack++;
                if (tb[3]&0x80) bearer->srb3++;
            }
            if ((tb[2]&15)==1 && (tb[3]&0x80)) bearer_block(bearer,tb);
            continue;
        }
        if (complete) {
            ++complete->crc_count;
            if ((tb[0]>>4)!=13 || bits(tb,4,16)!=crnti) continue;
            if ((tb[2]&15)==1 && tb[3]==2 && bits(tb,32,12)==1) ++complete->ack;
            if ((tb[2]&15)==2 && (tb[3]&0x80)) {
                ++complete->srb3;
                if (pair) {
                    if (bits(tb,25,12)!=1) return 0;
                    if (complete->srb3==1) memcpy(pair->tb,tb,sizeof tb);
                    else if (((pair->tb[4]^tb[4])&~4) ||
                             memcmp(pair->tb+5,tb+5,sizeof tb-5)) return 0;
                }
            }
            continue;
        }
        if (after) {
            ++after->crc_count;
            if ((tb[0]>>4)!=13 || bits(tb,4,16)!=crnti) continue;
            /* SRB3 cumulative ACK of uplink SN 2. */
            if ((tb[2]&15)==2 && tb[3]==2 && bits(tb,32,12)==3) ++after->reply_ack;
            if ((tb[2]&15)!=1 || !(tb[3]&0x80)) continue;
            ++after->srb2;
            /* Lab SRB2 SN 0, one padded 15-byte SDU. Protected DL DCCH
             * with R3 Security Mode Command, integrity start and PS domain.
             * MAC-I and the sequence number are deliberately not logged. */
            if (tb[3]!=0x80 || (tb[4]!=1 && tb[4]!=5) || tb[5]!=31 || tb[6]!=254) continue;
            const uint8_t *p=tb+7;
            if ((p[0]&128) && bits(p,37,5)==16 && bits(p,42,5)==2 &&
                bits(p,81,2)==2 && (p[14]&31)==16) {
                if (pair) {
                    if (after->candidates && memcmp(pair->tb+7,tb+7,15)) return 0;
                    memcpy(pair->tb,tb,sizeof tb);
                }
                ++after->candidates;
            }
            continue;
        }
        if (status) {
            status->crc_count++;
            /* FACH DCCH with C-RNTI and C/T 2. RLC AM D/C=0, type
             * STATUS, one ACK SUFI with the expected LSN. NACK lists are not ACKs. */
            if ((tb[0]>>4)!=13 || bits(tb,4,16)!=crnti || (tb[2]&15)!=2) continue;
            status->directed++;
            if (tb[3]&0x80) {
                ++status->data;
                if (pair) {
                    /* Expect SN=0. Accept identical retransmissions with
                     * a different poll bit. Conflicting data is ambiguous. */
                    if (bits(tb,25,12)!=0) return 0;
                    if (status->data==1) memcpy(pair->tb,tb,sizeof tb);
                    else if (((pair->tb[4]^tb[4])&~4) ||
                             memcmp(pair->tb+5,tb+5,sizeof tb-5)) return 0;
                }
            } else if (tb[3]==2 && bits(tb,32,12)==ack_lsn) status->ack++;
            else status->other++;
            continue;
        }
        r->crc_count++;
        if (tb[0]!=0x40 || !(tb[1]&1)) continue;
        if (tb[2]==0xf8) {
            memcpy(r->pdu,tb+3,42);
            seq=((tb[1]>>1)+1)&127;
        } else if (expected==(tb[1]>>1) && tb[2]==0x21 && tb[3]==0xfe) {
            memcpy(r->pdu+42,tb+4,16);
            if (setup(r)) { r->frame=f-1; return 1; }
        }
    }
    if (bearer) return bearer->complete && !bearer->invalid && bearer->bytes;
    if (complete) return pair && complete->ack && complete->srb3;
    if (after) return pair && after->reply_ack && after->candidates && after->srb2==after->candidates;
    return pair && status->data && status->ack && !status->other;
}

int fach_receive(const struct fach_page *pages,unsigned count,unsigned nominal,
                 struct fach_work *w,struct fach_setup *r)
{
    if (!r) return -EINVAL;
    memset(r,0,sizeof *r);
    return scan(pages,count,nominal,w,r,0,NULL,NULL,NULL,NULL,0,NULL);
}

int fach_packet_status(const struct fach_page *pages,unsigned count,unsigned nominal,
                       struct fach_work *w,uint16_t crnti,struct fach_status *out)
{
    if (!out || !crnti) return -EINVAL;
    memset(out,0,sizeof *out);
    int rc=scan(pages,count,nominal,w,NULL,crnti,out,NULL,NULL,NULL,2,NULL);
    return rc<0 ? rc : out->ack!=0;
}

int fach_packet_pair(const struct fach_page *pages,unsigned count,unsigned nominal,
                     struct fach_work *w,uint16_t crnti,struct fach_pair *out,
                     struct fach_status *status)
{
    if (!out) return -EINVAL;
    struct fach_status unused;
    if (!status) status=&unused;
    memset(status,0,sizeof *status);
    int rc=crnti ? scan(pages,count,nominal,w,NULL,crnti,status,out,NULL,NULL,2,NULL) : -EINVAL;
    if (rc!=1) memset(out,0,sizeof *out);
    return rc;
}

int fach_observe_after_reply(const struct fach_page *pages,unsigned count,unsigned nominal,
                             struct fach_work *w,uint16_t crnti,struct fach_after_reply *out)
{
    if (!out || !crnti) return -EINVAL;
    memset(out,0,sizeof *out);
    return scan(pages,count,nominal,w,NULL,crnti,NULL,NULL,out,NULL,0,NULL);
}

int fach_security_pair(const struct fach_page *pages,unsigned count,unsigned nominal,
                       struct fach_work *w,uint16_t crnti,struct fach_after_reply *out,
                       struct fach_pair *pair)
{
    if (!pair || !out) return -EINVAL;
    memset(out,0,sizeof *out);
    int rc=crnti ? scan(pages,count,nominal,w,NULL,crnti,NULL,pair,out,NULL,0,NULL) : -EINVAL;
    if (rc!=1) memset(pair,0,sizeof *pair);
    return rc;
}

int fach_observe_after_complete(const struct fach_page *pages,unsigned count,unsigned nominal,
                               struct fach_work *w,uint16_t crnti,struct fach_after_complete *out)
{
    if (!out || !crnti) return -EINVAL;
    memset(out,0,sizeof *out);
    return scan(pages,count,nominal,w,NULL,crnti,NULL,NULL,NULL,out,0,NULL);
}

int fach_attach_pair(const struct fach_page *pages,unsigned count,unsigned nominal,
                     struct fach_work *w,uint16_t crnti,struct fach_after_complete *out,
                     struct fach_pair *pair)
{
    if (!out || !pair) return -EINVAL;
    memset(out,0,sizeof *out);
    int rc=crnti ? scan(pages,count,nominal,w,NULL,crnti,NULL,pair,NULL,out,0,NULL) : -EINVAL;
    if (rc!=1) memset(pair,0,sizeof *pair);
    return rc;
}

int fach_attach_ack(const struct fach_page *pages,unsigned count,unsigned nominal,
                    struct fach_work *w,uint16_t crnti,struct fach_status *out)
{
    if (!out || !crnti) return -EINVAL;
    memset(out,0,sizeof *out);
    int rc=scan(pages,count,nominal,w,NULL,crnti,out,NULL,NULL,NULL,4,NULL);
    return rc<0 ? rc : out->ack!=0;
}

int fach_bearer_setup(const struct fach_page *pages,unsigned count,unsigned nominal,
                      struct fach_work *w,uint16_t crnti,struct fach_bearer *out)
{
    if (!out || !crnti) return -EINVAL;
    memset(out,0,sizeof *out);
    return scan(pages,count,nominal,w,NULL,crnti,NULL,NULL,NULL,NULL,0,out);
}

/* Observe the last four QPSK symbols per SF64 slot. Use CPICH in the
 * same 256 chips as the phase reference. Compare a second OVSF code on
 * the same samples to give the reported match count a local control. */
int fach_dch_pilots(const struct fach_page *pages,unsigned count,unsigned nominal,
                    struct fach_work *w,unsigned dl_code,unsigned offset,
                    struct fach_pilots *out)
{
    static const uint8_t col1[]={3,0,1,0,2,3,3,2,1,3,1,2,2,0,0};
    static const uint8_t col3[]={2,2,1,0,1,2,0,0,2,3,1,3,0,3,3};
    if (!out) return -EINVAL;
    memset(out,0,sizeof *out);
    if (!pages || !count || count>256 || !w || nominal>=160000 ||
        offset>38144 || offset%256 || dl_code>=64 || dl_code<2) return -EINVAL;
    for (unsigned j=0;j<count;j++)
        if (!pages[j].words || pages[j].first>4200000 ||
            (j && pages[j].first<pages[j-1].first+FACH_WORDS)) return -EINVAL;
    reference(w);
    unsigned mask=0;
    for (unsigned j=0;j<6;j++) mask=(mask<<1)|((dl_code>>j)&1);
    int limit=pages[count-1].first+FACH_WORDS;
    for (int at=(int)nominal;at+160000+(int)(offset*25/6)+128<limit;at+=160000) {
        at=align(pages,count,w,at,out->frames ? 4 : 128);
        out->frames++;
        out->last_frame_sample=(unsigned)at;
        unsigned page=0;
        for (unsigned slot=0;slot<15;slot++) {
            int re[2][4]={{0}},im[2][4]={{0}},ci=0,cq=0;
            unsigned used[4]={0};
            unsigned expected=0xcc|(col1[slot]<<4)|col3[slot];
            for (unsigned j=0;j<256;j++) {
                unsigned k=offset+slot*2560+2304+j;
                uint32_t v=sample(pages,count,&page,at+(k*25+3)/6);
                if (!v) continue;
                used[j/64]++;
                int a,b;
                chip(v,w->i[k%38400],w->q[k%38400],&a,&b);
                ci+=a; cq+=b;
                for (unsigned code=0;code<2;code++) {
                    int sign=__builtin_parity(j&(mask^(code*32))) ? -1 : 1;
                    re[code][j/64]+=sign*a;
                    im[code][j/64]+=sign*b;
                }
            }
            for (unsigned sym=0;sym<4;sym++) {
                if (used[sym]<60 || !(ci||cq)) continue;
                unsigned pair=(expected>>(6-2*sym))&3;
                out->compared+=2;
                for (unsigned code=0;code<2;code++) {
                    int64_t a=(int64_t)re[code][sym]*ci+(int64_t)im[code][sym]*cq;
                    int64_t b=(int64_t)im[code][sym]*ci-(int64_t)re[code][sym]*cq;
                    unsigned matches=(a!=b && ((a<b)==(pair>>1)))+
                                     (a!=-b && ((a< -b)==(pair&1)));
                    if (code) out->control_matched+=matches;
                    else out->matched+=matches;
                }
            }
        }
    }
    return 0;
}

/* Reacquire the common pilot after half-duplex TX. Compare coherent
 * energy within each symbol, then combine noncoherently across slots.
 * A page gap or a fade in the first slot must not steer the whole capture. */
static int dch_align(const struct fach_page *pages,unsigned count,const struct fach_work *w,
                     int at,int radius,unsigned *quality)
{
    int best=at;
    *quality=0;
    for (int step=2;step;step--) {
        int center=best,span=step==2 ? radius : 3;
        for (int d=-span;d<=span;d+=step) {
            unsigned page=0;
            int64_t coherent=0,total=0;
            for (int slot=0;slot<=10;slot+=5) {
                int ci=0,cq=0;
                for (int j=256;j<512;j++) {
                    int k=slot*2560+j,a,b;
                    uint32_t v=sample(pages,count,&page,center+d+(k*25+3)/6);
                    chip(v,w->i[k],w->q[k],&a,&b);
                    ci+=a; cq+=b;
                    total+=a*a+b*b;
                }
                coherent+=(int64_t)ci*ci+(int64_t)cq*cq;
            }
            unsigned q=total ? (unsigned)(1000*coherent/(256*total)) : 0;
            if (q>*quality) { *quality=q; best=center+d; }
        }
    }
    return best;
}

int fach_dch_demod(const struct fach_page *pages,unsigned count,unsigned nominal,
                   struct fach_work *w,unsigned dl_code,struct fach_dch_frame *frames,unsigned capacity)
{
    static const unsigned perm[30]={0,20,10,5,15,25,3,13,23,8,18,28,1,11,21,
                                    6,16,26,4,14,24,19,9,29,12,2,7,22,27,17};
    if (!pages || !count || count>256 || !w || !frames || !capacity ||
        nominal>=160000 || dl_code<2 || dl_code>=64) return -EINVAL;
    for (unsigned j=0;j<count;j++)
        if (!pages[j].words || pages[j].first>4200000 ||
            (j && pages[j].first<pages[j-1].first+FACH_WORDS)) return -EINVAL;
    reference(w);
    unsigned mask=0,num=0;
    for (unsigned j=0;j<6;j++) mask=(mask<<1)|((dl_code>>j)&1);
    int limit=pages[count-1].first+FACH_WORDS;
    unsigned searches=2;
    for (int at=(int)nominal;at+160000+128<limit && num<capacity;at+=160000) {
        struct fach_dch_frame *f=&frames[num];
        int peak=dch_align(pages,count,w,at,num ? 32 : 512,&f->pilot_permille);
        /* A weak pilot can walk the narrow tracker away from the frame.
         * Retry from the predicted boundary, at most twice per capture.
         * Keep the prediction through a fade unless the wide search finds
         * a pilot strong enough for the relay's idle-window check. */
        if (num && f->pilot_permille<50 && searches) {
            unsigned quality;
            int wide=dch_align(pages,count,w,at,512,&quality);
            searches--;
            if (quality>=100) {
                peak=wide;
                f->pilot_permille=quality;
            }
        }
        if (f->pilot_permille>=50) at=peak;
        num++;
        f->first=at<0 ? 0 : (unsigned)at;
        f->tfci1=f->tfci0=0;
        unsigned page=0,h=0,t=0;
        for (unsigned sym=0;sym<150;sym++) {
            if (sym%10==9) continue; /* last eight bits are pilots */
            int ci=0,cq=0,re[4]={0},im[4]={0};
            for (unsigned j=0;j<256;j++) {
                int k=256*sym+j,a,b;
                uint32_t v=sample(pages,count,&page,at+(k*25+3)/6);
                chip(v,w->i[k],w->q[k],&a,&b);
                ci+=a; cq+=b;
                int sign=__builtin_parity(j&mask) ? -1 : 1;
                re[j/64]+=sign*a;
                im[j/64]+=sign*b;
            }
            for (unsigned j=0;j<4;j++) {
                int64_t a=(int64_t)re[j]*ci+(int64_t)im[j]*cq;
                int64_t b=(int64_t)im[j]*ci-(int64_t)re[j]*cq;
                int ll[2]={(a-b)/256,(a+b)/256};
                for (unsigned bit=0;bit<2;bit++) {
                    unsigned pos=(sym%10)*8+j*2+bit;
                    /* Format 12: 12 data, 4 TPC, 8 TFCI, 48 data, 8 pilots. */
                    if (pos<12 || pos>=24) {
                        f->soft[(h%30)*30+perm[h/30]]=ll[bit];
                        h++;
                    } else if (pos>=16) {
                        unsigned expected=(0x2aaad555u>>(t++%32))&1;
                        f->tfci1+=ll[bit] && (unsigned)(ll[bit]<0)==expected;
                        f->tfci0+=ll[bit]>0;
                    }
                }
            }
        }
    }
    return (int)num;
}
