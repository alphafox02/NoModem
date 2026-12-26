// SPDX-License-Identifier: AGPL-3.0-or-later
#include "umts/lab_security.h"
#include "uia1.h"
#include "uicc/utils.h"
#include <errno.h>
#include <stdbool.h>
#include <string.h>

void umts_lab_security_clear(struct umts_lab_security *s)
{
    if (s) ss_memzero(s,sizeof(*s));
}

/* TS 33.102 conversion c5 for GSM security material on UTRAN. */
static void derive_ik(uint8_t ik[16],const uint8_t kc[8])
{
    memcpy(ik+4,kc,8);
    for (unsigned i=0;i<4;++i) ik[i]=ik[i+12]=kc[i]^kc[i+4];
}

static uint32_t field32(const uint8_t *p,unsigned first)
{
    uint32_t v=0;
    for (unsigned i=first;i<first+32;++i) v=(v<<1)|((p[i/8]>>(7-i%8))&1);
    return v;
}

static void set_mac(uint8_t *p,uint32_t mac)
{
    /* The first bit is the IntegrityCheckInfo presence flag. */
    p[0]=0x80 | (mac>>25);
    p[1]=(uint8_t)(mac>>17);
    p[2]=(uint8_t)(mac>>9);
    p[3]=(uint8_t)(mac>>1);
    p[4]=(p[4]&127) | ((mac&1)<<7);
}

int umts_lab_security_complete(const uint8_t kc[8],uint16_t crnti,
                               const uint8_t *dl,size_t n,struct umts_lab_security *out)
{
    umts_lab_security_clear(out);
    if (!kc || !dl || !out || !crnti) return -EINVAL;
    unsigned provisioned=0;
    for (unsigned i=0;i<8;i++) provisioned|=kc[i];
    if (!provisioned) return -EACCES;
    if (n!=45 || dl[0]!=(0xd0 | (crnti>>12)) ||
        dl[1]!=(uint8_t)(crnti>>4) || dl[2]!=(uint8_t)((crnti<<4)|1) ||
        dl[3]!=0x80 || (dl[4]!=1 && dl[4]!=5) || dl[5]!=31 || dl[6]!=254)
        return -ENOTSUP;

    /* Exact R3 PS profile encoded by the cell. Protected SN 0, start
     * UIA1, no ciphering IE, UEA0/UEA1 and UIA1 capabilities, no
     * extensions. Transaction, FRESH and MAC-I are variable. */
    const uint8_t *p=dl+7;
    if (!(p[0]&128) || (p[4]&127)!=4 || (p[5]&0xfe)!=4 || (p[6]&127) ||
        p[7]!=1 || p[8]!=128 || p[9]!=1 || (p[10]&0xe0)!=0x40 ||
        (p[14]&31)!=16) return -ENOTSUP;
    uint32_t fresh=field32(p,83);
    uint8_t signed_input[15];
    memcpy(signed_input,p,sizeof signed_input);
    set_mac(signed_input,2); /* SRB2 in the MAC-I placeholder */
    derive_ik(out->ik,kc);
    /* START and initial RRC SN are zero. The lab encoder feeds the
     * octet-padded UPER message into f9 (URRCMessages.cpp, runF9). */
    uint32_t expected=umts_lab_f9(out->ik,0,fresh,1,signed_input,120);
    ss_memzero(signed_input,sizeof signed_input);
    if ((expected ^ field32(p,1))!=0) {
        umts_lab_security_clear(out);
        return -EACCES;
    }

    out->fresh=fresh;
    const unsigned transaction=((p[5]&1)<<1) | (p[6]>>7);
    uint8_t *tb=out->tb;
    tb[0]=0x50 | (crnti>>12);
    tb[1]=(uint8_t)(crnti>>4);
    tb[2]=(uint8_t)((crnti<<4)|1); /* SRB2 */
    tb[3]=0x80; tb[4]=5; /* first AM uplink on this bearer, poll */
    tb[5]=17; tb[6]=0xfc; /* eight bytes followed by STATUS */
    uint8_t *u=tb+7;
    /* Protected SecurityModeComplete, RRC SN 0, activation list of
     * four zero sequence numbers (TS 25.331 initial integrity start). */
    u[4]=5; u[5]=0x20 | (transaction<<1);
    set_mac(u,2);
    set_mac(u,umts_lab_f9(out->ik,0,fresh,0,u,64));
    tb[15]=2; tb[17]=0x10; /* SRB2 ACK SUFI, LSN 1 */
    return 0;
}

int umts_lab_attach_complete(const struct umts_lab_security *state,uint16_t crnti,
                             const uint8_t *dl,size_t n,uint8_t tb[32])
{
    if (!tb) return -EINVAL;
    memset(tb,0,32);
    if (!state || !dl || !crnti) return -EINVAL;
    unsigned active=0;
    for (unsigned i=0;i<16;i++) active|=state->ik[i];
    if (!active) return -EACCES;
    /* The first DL SRB3 SDU was the unprotected challenge. Expect AM SN 1,
     * with one padded 26-byte protected R3 Direct Transfer. */
    if (n!=45 || dl[0]!=(0xd0 | (crnti>>12)) ||
        dl[1]!=(uint8_t)(crnti>>4) || dl[2]!=(uint8_t)((crnti<<4)|2) ||
        dl[3]!=0x80 || (dl[4]!=9 && dl[4]!=13) || dl[5]!=53 || dl[6]!=254)
        return -ENOTSUP;
    const uint8_t *p=dl+7;
    if (!(p[0]&128) || (p[4]&127)!=1 || (p[5]&0xf3)!=0x42 ||
        p[6]!=2 || (p[7]&0xe0)!=0x20 || (p[25]&31)) return -ENOTSUP;

    /* SRB3 has its own initial RRC SN and COUNT-I. */
    uint8_t input[26];
    memcpy(input,p,sizeof input);
    set_mac(input,3);
    uint32_t expected=umts_lab_f9(state->ik,0,state->fresh,1,input,208);
    ss_memzero(input,sizeof input);
    if ((expected ^ field32(p,1))!=0) return -EACCES;

    /* 59-bit header. The last four NAS bytes are the temporary identity.
     * They are not needed for this one-shot acknowledgment. */
    uint8_t nas[14];
    for (unsigned i=0;i<14;++i) nas[i]=(uint8_t)((p[7+i]<<3)|(p[8+i]>>5));
    static const uint8_t rai[]={0,0xf1,0x10,0,132,100};
    if (nas[0]!=8 || nas[1]!=2 || (nas[2]&15)!=1 || memcmp(nas+5,rai,sizeof rai) ||
        nas[11]!=0x18 || nas[12]!=5 || nas[13]!=0xf4) return -EPROTO;

    tb[0]=0x50 | (crnti>>12);
    tb[1]=(uint8_t)(crnti>>4);
    tb[2]=(uint8_t)((crnti<<4)|2);
    tb[3]=0x80; tb[4]=(3<<3)|5; /* SRB3 AM SN 3, poll */
    tb[5]=21; tb[6]=0xfc; /* 10 bytes, then STATUS */
    /* Protected UplinkDirectTransfer, PS domain, GMM Attach Complete
     * (08 03). The 73-bit encoding is zero padded to 10 bytes. */
    static const uint8_t complete[]={0x80,0,0,1,0x86,0xc8,0,0x84,1,0x80};
    memcpy(tb+7,complete,sizeof complete);
    set_mac(tb+7,umts_lab_f9(state->ik,0,state->fresh,0,tb+7,80));
    tb[17]=2; tb[19]=0x20; /* ACK SUFI LSN 2 */
    return 0;
}

static int have_integrity(const struct umts_lab_security *s)
{
    unsigned active=0;
    if (s) for (unsigned i=0;i<16;++i) active|=s->ik[i];
    return active!=0;
}

int umts_lab_pdp_request(const struct umts_lab_security *state,uint16_t crnti,uint8_t tb[32])
{
    if (!tb) return -EINVAL;
    memset(tb,0,32);
    if (!crnti || !have_integrity(state)) return -EACCES;
    /* Lab SGSN short QoS profile, 16000 octets/s peak and best effort.
     * TI 0, NSAPI 5, unused UMTS LLC SAPI, dynamic IETF IPv4. */
    static const uint8_t nas[]={0x0a,0x41,5,0,3,0,0x50,0x1f,2,1,0x21};
    tb[0]=0x50 | (crnti>>12);
    tb[1]=(uint8_t)(crnti>>4);
    tb[2]=(uint8_t)((crnti<<4)|2);
    tb[3]=0x80; tb[4]=(4<<3)|5; /* AM SN 4, poll */
    tb[5]=(19<<1)|1; tb[6]=0xfe; /* one 19-octet SDU, then padding */
    uint8_t *p=tb+7;
    /* UplinkDirectTransfer, 57 bits before NAS. Use SN 0 for MAC
     * calculation and put the real 4-bit SN on the wire afterward. */
    p[4]=6; p[5]=0xc8; p[6]=(sizeof nas-1)>>1;
    for (unsigned i=0;i<sizeof nas;i++) {
        p[7+i]|=nas[i]>>1;
        p[8+i]=(uint8_t)(nas[i]<<7);
    }
    set_mac(p,3);
    set_mac(p,umts_lab_f9(state->ik,1,state->fresh,0,p,152));
    p[4]|=8;
    return 0;
}

int umts_lab_verify_rab(const struct umts_lab_security *state,const uint8_t *p,size_t n)
{
    uint8_t input[512];
    if (!p || n<10 || n>sizeof input || !have_integrity(state)) return -EINVAL;
    /* DL-DCCH radioBearerSetup (choice 14), SRB2 SN 1 follows SMC. */
    if (!(p[0]&128) || (p[4]&127)!=11 || (p[5]&0xc0)!=0x80) return -ENOTSUP;
    memcpy(input,p,n);
    input[4]&=0x87;
    set_mac(input,2);
    uint32_t expected=umts_lab_f9(state->ik,1,state->fresh,1,input,(int)(8*n));
    ss_memzero(input,sizeof input);
    if (expected ^ field32(p,1)) return -EACCES;
    /* Release 3, no later extensions or early optional fields before
     * rrc-StateIndicator. The 24-bit optional bitmap begins at bit 44.
     * The transaction is at bit 68 and CELL_DCH is state zero. */
    if ((p[5]&0x3f) || (p[6]&0x80) || (p[8]&3)) return -ENOTSUP;
    return 0;
}

static unsigned read_bits(const uint8_t *p,unsigned first,unsigned width)
{
    unsigned v=0;
    for (unsigned i=first;i<first+width;i++) v=(v<<1)|((p[i/8]>>(7-i%8))&1);
    return v;
}

int umts_lab_read_dch(const struct umts_lab_security *state,const uint8_t *p,size_t n,
                      struct umts_lab_dch *out)
{
    /* Fixed UPER choices and transport formats from the peer-decoded
     * run 22 setup. Ignore only MAC-I and the five ASN.1 fields below
     * during profile comparison. MAC verification covers all of them. */
    static const uint8_t profile[96]={
        0x80,0x00,0x00,0x00,0x0b,0x80,0x0c,0xaa,0x70,0x50,0x36,0x82,
        0x34,0x00,0x21,0x00,0x10,0xb3,0xfa,0x18,0x59,0x31,0x05,0x04,
        0x68,0x01,0x4a,0x00,0x62,0x67,0xf4,0x30,0xb2,0x62,0x0a,0x08,
        0xd0,0x04,0xa4,0x01,0x00,0x0b,0x89,0x2d,0x9f,0xec,0xda,0x7f,
        0xa0,0x0b,0x20,0x34,0x02,0x31,0x00,0x84,0x00,0x03,0x03,0xfe,
        0x87,0xf8,0x00,0x00,0x28,0xee,0x11,0x2f,0xf6,0x40,0x00,0x20,
        0x80,0x00,0x00,0x40,0x42,0x25,0xfe,0xd4,0xf0,0x22,0x00,0x00,
        0x00,0xfe,0x40,0x11,0x40,0x00,0x20,0x00,0x00,0x00,0x20,0x00,
    };
    if (!out) return -EINVAL;
    memset(out,0,sizeof *out);
    if (!p || n!=sizeof profile) return -ENOTSUP;
    int rc=umts_lab_verify_rab(state,p,n);
    if (rc) return rc;
    uint8_t normalized[96];
    memcpy(normalized,p,n);
    set_mac(normalized,0);
    const unsigned fields[][2]={{68,2},{655,24},{727,9},{741,8},{757,6}};
    for (unsigned k=0;k<sizeof fields/sizeof fields[0];k++) {
        for (unsigned j=fields[k][0];j<fields[k][0]+fields[k][1];j++)
            normalized[j/8]&=(uint8_t)~(128u>>(j%8));
    }
    if (memcmp(normalized,profile,n)) return -ENOTSUP;
    unsigned offset=read_bits(p,741,8);
    if (offset>149 || read_bits(p,727,9)!=469) return -ENOTSUP;
    out->transaction=read_bits(p,68,2);
    out->ul_scrambling=read_bits(p,655,24);
    out->psc=read_bits(p,727,9);
    out->offset_chips=256*offset;
    out->dl_code=read_bits(p,757,6);
    return 0;
}

int umts_lab_bearer_complete(const struct umts_lab_security *state,unsigned transaction,uint8_t tb[48])
{
    if (!tb) return -EINVAL;
    memset(tb,0,48);
    if (transaction>3 || !have_integrity(state)) return -EINVAL;
    /* 4-bit C/T = RB2 minus one. OpenBTS allocates a new AM entity
     * because the DCH PDU size differs from the previous FACH size.
     * AM SN 0, poll, 7-byte SDU then padding. RRC COUNT-I stays at 1. */
    uint8_t am[47]={0x80,5,15,0xfe,0x80,0,0,1,3,0xc0,0};
    am[10]=(uint8_t)(transaction<<5);
    uint8_t *p=am+4;
    set_mac(p,umts_lab_f9(state->ik,1,state->fresh,0,p,56));
    p[4]|=8;
    tb[0]=0x10;
    for (unsigned j=0;j<47;j++) {
        tb[j]|=am[j]>>4;
        tb[j+1]=(uint8_t)(am[j]<<4);
    }
    return 0;
}

int umts_lab_pdp_accept(const struct umts_lab_security *state,const uint8_t first[34],
                        const uint8_t last[34],uint8_t ipv4[4])
{
    if (!ipv4) return -EINVAL;
    memset(ipv4,0,4);
    if (!first || !last || !have_integrity(state)) return -EINVAL;
    /* SN 0 holds 32 octets, SN 1 ends the SDU with one octet then padding. */
    if (first[0]!=0x80 || (first[1]&0xfb)!=0 || last[0]!=0x80 ||
        (last[1]&0xfb)!=9 || last[2]!=3 || last[3]!=254) return -ENOTSUP;
    uint8_t p[33];
    memcpy(p,first+2,32);
    p[32]=last[4];
    if (!(p[0]&128) || (p[4]&127)!=9 || (p[5]&0xf3)!=0x42 ||
        p[6]!=3 || (p[7]&0xe0) || (p[32]&31)) return -ENOTSUP;
    uint32_t received=field32(p,1);
    p[4]&=0x87;
    set_mac(p,3);
    uint32_t expected=umts_lab_f9(state->ik,1,state->fresh,1,p,sizeof p*8);
    if (received!=expected) return -EACCES;
    uint8_t nas[25];
    for (unsigned i=0;i<sizeof nas;i++) nas[i]=(uint8_t)((p[7+i]<<3)|(p[8+i]>>5));
    /* Transaction zero, Activate PDP Context Accept, unassigned LLC SAPI,
     * twelve QoS octets, radio priority and a six-octet IPv4 address IE. */
    if (nas[0]!=0x8a || nas[1]!=0x42 || nas[2]!=0 || nas[3]!=12 ||
        nas[17]!=0x2b || nas[18]!=6 || nas[19]!=1 || nas[20]!=0x21 ||
        !nas[21] || nas[21]>=224) return -EPROTO;
    memcpy(ipv4,nas+21,4);
    return 0;
}

/* Lab SRB2 after RadioBearerSetupComplete. RLC restarted on DCH at
 * SN 0. RRC COUNT-I continues after SecurityModeComplete and setup. */
static int release_ul(const struct umts_lab_security *state,bool complete,
                      unsigned transaction,uint8_t tb[48])
{
    if (!tb) return -EINVAL;
    memset(tb,0,48);
    if (transaction>3 || !have_integrity(state)) return -EINVAL;
    unsigned count=complete ? 3 : 2;
    uint8_t am[47]={0x80,0,13,254,0x80,0,0,1,5,0x90};
    am[1]=(uint8_t)(((count-1)<<3)|5);
    /* SignallingConnectionReleaseIndication (PS) or
     * RRCConnectionReleaseComplete for the verified transaction. */
    uint8_t *p=am+4;
    if (complete) {
        p[4]=4;
        p[5]=(uint8_t)(0x40|(transaction<<2));
    }
    set_mac(p,umts_lab_f9(state->ik,count,state->fresh,0,p,48));
    p[4]|=(uint8_t)(count<<3);
    tb[0]=0x10;
    for (unsigned j=0;j<47;j++) {
        tb[j]|=am[j]>>4;
        tb[j+1]=(uint8_t)(am[j]<<4);
    }
    return 0;
}

int umts_lab_release_request(const struct umts_lab_security *state,uint8_t tb[48])
{
    return release_ul(state,false,0,tb);
}

int umts_lab_release_response(const struct umts_lab_security *state,
                              const uint8_t dl[35],uint8_t tb[48])
{
    if (!tb) return -EINVAL;
    memset(tb,0,48);
    if (!dl || !have_integrity(state)) return -EINVAL;
    /* One complete seven-byte SDU on the new SRB2 AM entity, SN 0.
     * The last LI denotes padding or trailing STATUS. */
    if (dl[0]>>4!=1) return -ENOTSUP;
    uint8_t am[11];
    for (unsigned i=0;i<sizeof am;i++) am[i]=(uint8_t)((dl[i]<<4)|(dl[i+1]>>4));
    if (am[0]!=0x80 || (am[1]&0xfb)!=1 || am[2]!=15 ||
        (am[3]!=254 && am[3]!=252)) return -ENOTSUP;
    uint8_t *p=am+4;
    /* DL Release 3, protected SRB2 sequence 2, N308=1, normal event. */
    if (!(p[0]&128) || (p[4]&127)!=0x13 || (p[5]&0xfc)!=0xc8 || p[6])
        return -ENOTSUP;
    uint32_t received=field32(p,1);
    p[4]&=0x87;
    set_mac(p,2);
    if (umts_lab_f9(state->ik,2,state->fresh,1,p,56)!=received) return -EACCES;
    return release_ul(state,true,p[5]&3,tb);
}
