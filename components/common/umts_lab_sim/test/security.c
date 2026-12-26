// SPDX-License-Identifier: AGPL-3.0-or-later
#include "umts/lab_security.h"
#include "DL-DCCH-Message.h"
#include "UL-DCCH-Message.h"
#include "per_decoder.h"
#include "per_encoder.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

uint32_t peer_f9(uint8_t *,uint32_t,int,uint8_t *,int);
static BIT_STRING_t bits(uint8_t *bytes,int n)
{
    return (BIT_STRING_t){.buf=bytes,.size=n};
}
static void store32(uint8_t out[4],uint32_t v)
{
    for (unsigned i=0;i<4;++i) out[i]=(uint8_t)(v>>(24-8*i));
}
uint32_t peer_next(uint8_t *,uint32_t,int,uint8_t *,int);

uint32_t peer_count(uint8_t *,uint32_t,int,uint8_t *,int,unsigned);

static void check_release_tb(struct umts_lab_security *s,uint8_t tb[48],unsigned count,unsigned txn)
{
    uint8_t am[47],actual[4],plain[6]={0},tag[4];
    assert(tb[0]>>4==1 && !(tb[47]&15));
    for (unsigned i=0;i<47;i++) am[i]=(tb[i]<<4)|(tb[i+1]>>4);
    assert(am[0]==128 && am[1]==(count-1)*8+5 && am[2]==13 && am[3]==254);
    UL_DCCH_Message_t *m=NULL;
    asn_dec_rval_t rv=uper_decode(NULL,&asn_DEF_UL_DCCH_Message,(void **)&m,am+4,6,0,0);
    assert(rv.code==RC_OK && rv.consumed==(count==2 ? 44u : 46u));
    if (count==2) {
        long domain=-1;
        assert(m->message.present==UL_DCCH_MessageType_PR_signallingConnectionReleaseIndication);
        assert(!asn_INTEGER2long(&m->message.choice.signallingConnectionReleaseIndication.cn_DomainIdentity,&domain));
        assert(domain==CN_DomainIdentity_ps_domain);
    } else {
        assert(m->message.present==UL_DCCH_MessageType_PR_rrcConnectionReleaseComplete);
        assert(m->message.choice.rrcConnectionReleaseComplete.rrc_TransactionIdentifier==(long)txn);
    }
    assert(m->integrityCheckInfo && m->integrityCheckInfo->rrc_MessageSequenceNumber==(long)count);
    memcpy(actual,m->integrityCheckInfo->messageAuthenticationCode.buf,4);
    store32(m->integrityCheckInfo->messageAuthenticationCode.buf,2);
    m->integrityCheckInfo->rrc_MessageSequenceNumber=0;
    assert(uper_encode_to_buffer(&asn_DEF_UL_DCCH_Message,m,plain,6).encoded==(long)rv.consumed);
    store32(tag,peer_count(s->ik,s->fresh,0,plain,48,count));
    assert(!memcmp(actual,tag,4));
    ASN_STRUCT_FREE(asn_DEF_UL_DCCH_Message,m);
}

static void check_release(struct umts_lab_security *s,unsigned txn)
{
    uint8_t tb[48],am[34]={128,5,15,254},tag[]={0,0,0,2};
    assert(!umts_lab_release_request(s,tb));
    check_release_tb(s,tb,2,txn);
    DL_DCCH_Message_t dl={0};
    IntegrityCheckInfo_t ici={0};
    ici.messageAuthenticationCode=bits(tag,4);
    dl.integrityCheckInfo=&ici;
    dl.message.present=DL_DCCH_MessageType_PR_rrcConnectionRelease;
    RRCConnectionRelease_t *rel=&dl.message.choice.rrcConnectionRelease;
    rel->present=RRCConnectionRelease_PR_r3;
    RRCConnectionRelease_r3_IEs_t *r=&rel->choice.r3.rrcConnectionRelease_r3;
    r->rrc_TransactionIdentifier=txn;
    long n=1;
    r->n_308=&n;
    assert(!asn_long2INTEGER(&r->releaseCause,ReleaseCause_normalEvent));
    assert(uper_encode_to_buffer(&asn_DEF_DL_DCCH_Message,&dl,am+4,7).encoded==54);
    store32(tag,peer_count(s->ik,s->fresh,1,am+4,56,2));
    ici.rrc_MessageSequenceNumber=2;
    assert(uper_encode_to_buffer(&asn_DEF_DL_DCCH_Message,&dl,am+4,7).encoded==54);
    uint8_t block[35]={16};
    for (unsigned i=0;i<34;i++) {
        block[i]|=am[i]>>4;
        block[i+1]=(uint8_t)(am[i]<<4);
    }
    assert(!umts_lab_release_response(s,block,tb));
    check_release_tb(s,tb,3,txn);
    block[0]^=0x10;
    assert(umts_lab_release_response(s,block,tb)<0);
    assert(!memcmp(tb,(uint8_t[48]){0},48));
    ASN_STRUCT_FREE_CONTENTS_ONLY(asn_DEF_ReleaseCause,&r->releaseCause);
}

/* Exercise the actual Release 3 ASN.1 encoder for the DCCH header and
 * state. No dedicated transport formats are needed for this test. */
static void check_bearer_header(struct umts_lab_security *s,unsigned transaction)
{
    DL_DCCH_Message_t dl={0};
    IntegrityCheckInfo_t ici={0};
    uint8_t tag[4]={0,0,0,2},encoded[64]={0};
    ici.messageAuthenticationCode=bits(tag,4);
    dl.integrityCheckInfo=&ici;
    dl.message.present=DL_DCCH_MessageType_PR_radioBearerSetup;
    RadioBearerSetup_t *msg=&dl.message.choice.radioBearerSetup;
    msg->present=RadioBearerSetup_PR_r3;
    RadioBearerSetup_r3_IEs_t *r=&msg->choice.r3.radioBearerSetup_r3;
    r->rrc_TransactionIdentifier=transaction;
    assert(!asn_long2INTEGER(&r->rrc_StateIndicator,RRC_StateIndicator_cell_DCH));
    r->modeSpecificPhysChInfo.present=RadioBearerSetup_r3_IEs__modeSpecificPhysChInfo_PR_fdd;
    asn_enc_rval_t e=uper_encode_to_buffer(&asn_DEF_DL_DCCH_Message,&dl,encoded,sizeof encoded);
    assert(e.encoded>72);
    size_t bytes=(e.encoded+7)/8;
    store32(tag,peer_next(s->ik,s->fresh,1,encoded,bytes*8));
    ici.rrc_MessageSequenceNumber=1;
    assert(uper_encode_to_buffer(&asn_DEF_DL_DCCH_Message,&dl,encoded,sizeof encoded).encoded==e.encoded);
    assert(!umts_lab_verify_rab(s,encoded,bytes));
    assert((encoded[8]&15)==transaction*4);
    assert(umts_lab_verify_rab(s,encoded,bytes-1)<0);
    encoded[4]^=8;
    assert(umts_lab_verify_rab(s,encoded,bytes)<0);
    ASN_STRUCT_FREE_CONTENTS_ONLY(asn_DEF_RRC_StateIndicator,&r->rrc_StateIndicator);
}

/* Run 22 setup with its live MAC removed. Decode with the peer ASN,
 * assign new codes, then sign using the independent peer implementation. */
static void check_dch(struct umts_lab_security *s,unsigned trial)
{
    static const uint8_t fixture[96]={
        0x80,0x00,0x00,0x00,0x0b,0x80,0x0c,0xaa,0x70,0x50,0x36,0x82,
        0x34,0x00,0x21,0x00,0x10,0xb3,0xfa,0x18,0x59,0x31,0x05,0x04,
        0x68,0x01,0x4a,0x00,0x62,0x67,0xf4,0x30,0xb2,0x62,0x0a,0x08,
        0xd0,0x04,0xa4,0x01,0x00,0x0b,0x89,0x2d,0x9f,0xec,0xda,0x7f,
        0xa0,0x0b,0x20,0x34,0x02,0x31,0x00,0x84,0x00,0x03,0x03,0xfe,
        0x87,0xf8,0x00,0x00,0x28,0xee,0x11,0x2f,0xf6,0x40,0x00,0x20,
        0x80,0x00,0x00,0x40,0x42,0x25,0xfe,0xd4,0xf0,0x22,0x4b,0x14,
        0x60,0xfe,0x40,0x11,0x40,0x00,0x21,0xd5,0x00,0x00,0x20,0xa0,
    };
    DL_DCCH_Message_t *m=NULL;
    assert(uper_decode(NULL,&asn_DEF_DL_DCCH_Message,(void **)&m,fixture,96,0,0).consumed==766);
    RadioBearerSetup_r3_IEs_t *r=&m->message.choice.radioBearerSetup.choice.r3.radioBearerSetup_r3;
    UL_DPCH_Info_t *ul=&r->ul_ChannelRequirement->choice.ul_DPCH_Info;
    DL_InformationPerRL_t *rl=r->dl_InformationPerRL_List->list.array[0];
    struct DL_DPCH_InfoPerRL__fdd *dl=&rl->dl_DPCH_InfoPerRL->choice.fdd;
    unsigned code=4+trial,offset=(trial*11)%150,sc=(2460208u+trial*1237)&0xffffff;
    ul->modeSpecificInfo.choice.fdd.scramblingCode=sc;
    dl->dpch_FrameOffset=offset;
    dl->dl_ChannelisationCodeList.list.array[0]->sf_AndCodeNumber.choice.sf64=code;
    r->rrc_TransactionIdentifier=trial%4;
    for (unsigned mismatch=0;mismatch<2;mismatch++) {
        uint8_t encoded[96]={0};
        rl->modeSpecificInfo.choice.fdd.primaryCPICH_Info.primaryScramblingCode=469+mismatch;
        m->integrityCheckInfo->rrc_MessageSequenceNumber=0;
        uint8_t *tag=m->integrityCheckInfo->messageAuthenticationCode.buf;
        store32(tag,2);
        assert(uper_encode_to_buffer(&asn_DEF_DL_DCCH_Message,m,encoded,96).encoded==766);
        store32(tag,peer_next(s->ik,s->fresh,1,encoded,768));
        m->integrityCheckInfo->rrc_MessageSequenceNumber=1;
        assert(uper_encode_to_buffer(&asn_DEF_DL_DCCH_Message,m,encoded,96).encoded==766);
        struct umts_lab_dch out;
        int rc=umts_lab_read_dch(s,encoded,96,&out);
        if (mismatch) assert(rc<0 && out.ul_scrambling==0);
        else assert(!rc && out.offset_chips==offset*256 && out.dl_code==code &&
                    out.ul_scrambling==sc && out.transaction==trial%4 && out.psc==469);
        encoded[85]^=1;
        assert(umts_lab_read_dch(s,encoded,96,&out)<0);
    }
    ASN_STRUCT_FREE(asn_DEF_DL_DCCH_Message,m);
}

static void check_complete_tb(struct umts_lab_security *s,unsigned transaction)
{
    uint8_t tb[48],am[47],tag[4],input[7];
    assert(!umts_lab_bearer_complete(s,transaction,tb));
    assert((tb[0]>>4)==1 && !(tb[47]&15));
    for (unsigned j=0;j<47;j++) am[j]=(tb[j]<<4)|(tb[j+1]>>4);
    assert(!memcmp(am,"\x80\x05\x0f\xfe",4));
    UL_DCCH_Message_t *m=NULL;
    assert(uper_decode(NULL,&asn_DEF_UL_DCCH_Message,(void **)&m,am+4,7,0,0).consumed==51);
    assert(m->message.present==UL_DCCH_MessageType_PR_radioBearerSetupComplete &&
           m->message.choice.radioBearerSetupComplete.rrc_TransactionIdentifier==(long)transaction);
    assert(m->integrityCheckInfo && m->integrityCheckInfo->rrc_MessageSequenceNumber==1);
    memcpy(tag,m->integrityCheckInfo->messageAuthenticationCode.buf,4);
    store32(m->integrityCheckInfo->messageAuthenticationCode.buf,2);
    m->integrityCheckInfo->rrc_MessageSequenceNumber=0;
    memset(input,0,sizeof input);
    assert(uper_encode_to_buffer(&asn_DEF_UL_DCCH_Message,m,input,7).encoded==51);
    uint8_t expected[4]; store32(expected,peer_next(s->ik,s->fresh,0,input,56));
    assert(!memcmp(expected,tag,sizeof tag));
    ASN_STRUCT_FREE(asn_DEF_UL_DCCH_Message,m);
}

static void check_pdp(struct umts_lab_security *s)
{
    uint8_t tb[32];
    assert(!umts_lab_pdp_request(s,0x3456,tb));
    assert(!memcmp(tb,"\x53\x45\x62\x80\x25\x27\xfe",7));
    void *ptr=NULL;
    asn_dec_rval_t d=uper_decode(NULL,&asn_DEF_UL_DCCH_Message,&ptr,tb+7,19,0,0);
    assert(d.code==RC_OK && d.consumed==145);
    UL_DCCH_Message_t *ul=ptr;
    assert(ul->message.present==UL_DCCH_MessageType_PR_uplinkDirectTransfer);
    UplinkDirectTransfer_t *u=&ul->message.choice.uplinkDirectTransfer;
    long domain;
    assert(!asn_INTEGER2long(&u->cn_DomainIdentity,&domain) && domain==CN_DomainIdentity_ps_domain);
    const uint8_t nas[]={10,65,5,0,3,0,80,31,2,1,33};
    assert(u->nas_Message.size==sizeof nas && !memcmp(u->nas_Message.buf,nas,sizeof nas));
    assert(ul->integrityCheckInfo && ul->integrityCheckInfo->rrc_MessageSequenceNumber==1);
    ul->integrityCheckInfo->rrc_MessageSequenceNumber=0;
    BIT_STRING_t *mac=&ul->integrityCheckInfo->messageAuthenticationCode;
    uint8_t tag[4],received[4],plain[19]={0};
    memcpy(received,mac->buf,4);
    store32(mac->buf,3);
    assert(uper_encode_to_buffer(&asn_DEF_UL_DCCH_Message,ul,plain,19).encoded==145);
    store32(tag,peer_next(s->ik,s->fresh,0,plain,152));
    assert(!memcmp(tag,received,4));
    ASN_STRUCT_FREE(asn_DEF_UL_DCCH_Message,ul);

    uint8_t setup[160]={0x80,0,0,1,3,0x80};
    for (unsigned i=9;i<sizeof setup;i++) setup[i]=(uint8_t)(i*17);
    uint32_t auth=peer_next(s->ik,s->fresh,1,setup,sizeof setup*8);
    setup[3]=0; /* Replace the SRB2 placeholder with the peer MAC. */
    for (unsigned i=0;i<32;i++)
        setup[(i+1)/8]|=((auth>>(31-i))&1)<<(7-(i+1)%8);
    setup[4]|=8;
    assert(!umts_lab_verify_rab(s,setup,sizeof setup));
    setup[84]^=4;
    assert(umts_lab_verify_rab(s,setup,sizeof setup)<0);
    struct umts_lab_security empty={0};
    assert(umts_lab_pdp_request(&empty,0x3456,tb)<0);
    assert(!memcmp(tb,(uint8_t[32]){0},32));
}

static void check_pdp_accept(unsigned n,struct umts_lab_security *state)
{
    uint8_t nas[25]={0x8a,0x42,0,12,[16]=2,0x2b,6,1,0x21,192,0,2,17};
    uint8_t tag[4]={0,0,0,3},sdu[33]={0},ip[4],a[34]={0x80},b[34]={0x80,13,3,254};
    DL_DCCH_Message_t msg={0};
    IntegrityCheckInfo_t ici={0};
    ici.messageAuthenticationCode=bits(tag,4);
    msg.integrityCheckInfo=&ici;
    msg.message.present=DL_DCCH_MessageType_PR_downlinkDirectTransfer;
    DownlinkDirectTransfer_t *dt=&msg.message.choice.downlinkDirectTransfer;
    dt->present=DownlinkDirectTransfer_PR_r3;
    DownlinkDirectTransfer_r3_IEs_t *ies=&dt->choice.r3.downlinkDirectTransfer_r3;
    ies->rrc_TransactionIdentifier=n&3;
    assert(!asn_long2INTEGER(&ies->cn_DomainIdentity,CN_DomainIdentity_ps_domain));
    ies->nas_Message.buf=nas;
    ies->nas_Message.size=sizeof nas;
    assert(uper_encode_to_buffer(&asn_DEF_DL_DCCH_Message,&msg,sdu,sizeof sdu).encoded==259);
    store32(tag,peer_next(state->ik,state->fresh,1,sdu,264));
    ici.rrc_MessageSequenceNumber=1;
    assert(uper_encode_to_buffer(&asn_DEF_DL_DCCH_Message,&msg,sdu,sizeof sdu).encoded==259);
    memcpy(a+2,sdu,32);
    b[4]=sdu[32];
    assert(!umts_lab_pdp_accept(state,a,b,ip));
    assert(!memcmp(ip,nas+21,4));
    for (unsigned j=0;j<33;j++) {
        uint8_t *v=j<32 ? a+2+j : b+4;
        *v^=0x20;
        assert(umts_lab_pdp_accept(state,a,b,ip)<0);
        assert(!(ip[0]|ip[1]|ip[2]|ip[3]));
        *v^=0x20;
    }
    assert(umts_lab_pdp_accept(state,b,a,ip)<0);
    ASN_STRUCT_FREE_CONTENTS_ONLY(asn_DEF_CN_DomainIdentity,&ies->cn_DomainIdentity);
}

static void check_attach(unsigned n,struct umts_lab_security *state)
{
    uint8_t nas[18]={8,2,1,0,0x44,0,0xf1,0x10,0,132,100,0x18,5,0xf4,1,2,3,4};
    uint8_t tag[4]={0,0,0,3},tb[45]={0xd3,0x45,0x62,0x80,13,53,254};
    DL_DCCH_Message_t msg={0};
    IntegrityCheckInfo_t ici={0};
    ici.messageAuthenticationCode=bits(tag,4);
    msg.integrityCheckInfo=&ici;
    msg.message.present=DL_DCCH_MessageType_PR_downlinkDirectTransfer;
    DownlinkDirectTransfer_t *dt=&msg.message.choice.downlinkDirectTransfer;
    dt->present=DownlinkDirectTransfer_PR_r3;
    DownlinkDirectTransfer_r3_IEs_t *ies=&dt->choice.r3.downlinkDirectTransfer_r3;
    ies->rrc_TransactionIdentifier=n&3;
    assert(!asn_long2INTEGER(&ies->cn_DomainIdentity,CN_DomainIdentity_ps_domain));
    ies->nas_Message.buf=nas;
    ies->nas_Message.size=sizeof nas;
    assert(uper_encode_to_buffer(&asn_DEF_DL_DCCH_Message,&msg,tb+7,26).encoded==203);
    store32(tag,peer_f9(state->ik,state->fresh,1,tb+7,208));
    assert(uper_encode_to_buffer(&asn_DEF_DL_DCCH_Message,&msg,tb+7,26).encoded==203);
    uint8_t answer[32];
    assert(!umts_lab_attach_complete(state,0x3456,tb,45,answer));
    assert(!memcmp(answer,"\x53\x45\x62\x80\x1d\x15\xfc",7));
    assert(!memcmp(answer+17,"\x02\x00\x20",3));
    void *ptr=NULL;
    asn_dec_rval_t d=uper_decode(NULL,&asn_DEF_UL_DCCH_Message,&ptr,answer+7,10,0,0);
    assert(d.code==RC_OK && d.consumed==73);
    UL_DCCH_Message_t *ul=ptr;
    assert(ul->message.present==UL_DCCH_MessageType_PR_uplinkDirectTransfer);
    UplinkDirectTransfer_t *u=&ul->message.choice.uplinkDirectTransfer;
    long domain;
    assert(!asn_INTEGER2long(&u->cn_DomainIdentity,&domain) && domain==CN_DomainIdentity_ps_domain);
    assert(u->nas_Message.size==2 && !memcmp(u->nas_Message.buf,"\x08\x03",2));
    assert(ul->integrityCheckInfo && !ul->integrityCheckInfo->rrc_MessageSequenceNumber);
    BIT_STRING_t *mac=&ul->integrityCheckInfo->messageAuthenticationCode;
    uint8_t received[4],plain[10]={0};
    memcpy(received,mac->buf,4);
    store32(mac->buf,3);
    assert(uper_encode_to_buffer(&asn_DEF_UL_DCCH_Message,ul,plain,10).encoded==73);
    store32(tag,peer_f9(state->ik,state->fresh,0,plain,80));
    assert(!memcmp(tag,received,4));
    ASN_STRUCT_FREE(asn_DEF_UL_DCCH_Message,ul);
    if (n==0) {
        for (unsigned i=0;i<208;++i) {
            tb[7+i/8]^=1u<<(i%8);
            assert(umts_lab_attach_complete(state,0x3456,tb,45,answer)<0);
            assert(!memcmp(answer,(uint8_t[32]){0},32));
            tb[7+i/8]^=1u<<(i%8);
        }
        nas[9]++; /* Correctly authenticated, but for another routing area */
        store32(tag,3);
        assert(uper_encode_to_buffer(&asn_DEF_DL_DCCH_Message,&msg,tb+7,26).encoded==203);
        store32(tag,peer_f9(state->ik,state->fresh,1,tb+7,208));
        assert(uper_encode_to_buffer(&asn_DEF_DL_DCCH_Message,&msg,tb+7,26).encoded==203);
        assert(umts_lab_attach_complete(state,0x3456,tb,45,answer)<0);
        assert(!memcmp(answer,(uint8_t[32]){0},32));
    }
    ASN_STRUCT_FREE_CONTENTS_ONLY(asn_DEF_CN_DomainIdentity,&ies->cn_DomainIdentity);
}

static void check(unsigned n)
{
    uint8_t kc[8],ik[16];
    for (unsigned j=0;j<8;++j) kc[j]=(uint8_t)(17*n+19*j);
    memcpy(ik+4,kc,8);
    for (unsigned j=0;j<4;++j) ik[j]=ik[j+12]=kc[j]^kc[j+4];
    uint32_t fresh=1u+0x10203745u*n;
    uint8_t init[4],tag[4]={0,0,0,2},cipher[2]={0,3},integrity[2]={0,2};
    store32(init,fresh);
    DL_DCCH_Message_t msg={0};
    IntegrityCheckInfo_t ici={0};
    ici.messageAuthenticationCode=bits(tag,4);
    msg.integrityCheckInfo=&ici;
    msg.message.present=DL_DCCH_MessageType_PR_securityModeCommand;
    SecurityModeCommand_t *s=&msg.message.choice.securityModeCommand;
    s->present=SecurityModeCommand_PR_r3;
    SecurityModeCommand_r3_IEs_t *ies=&s->choice.r3.securityModeCommand_r3;
    ies->rrc_TransactionIdentifier=n&3;
    ies->securityCapability.cipheringAlgorithmCap=bits(cipher,2);
    ies->securityCapability.integrityProtectionAlgorithmCap=bits(integrity,2);
    IntegrityProtectionModeInfo_t mode={0};
    ies->integrityProtectionModeInfo=&mode;
    mode.integrityProtectionModeCommand.present=IntegrityProtectionModeCommand_PR_startIntegrityProtection;
    mode.integrityProtectionModeCommand.choice.startIntegrityProtection.integrityProtInitNumber=bits(init,4);
    IntegrityProtectionAlgorithm_t alg={0};
    mode.integrityProtectionAlgorithm=&alg;
    assert(!asn_long2INTEGER(&alg,IntegrityProtectionAlgorithm_uia1));
    assert(!asn_long2INTEGER(&ies->cn_DomainIdentity,CN_DomainIdentity_ps_domain));
    uint8_t tb[45]={0xd3,0x45,0x61,0x80,5,31,254};
    assert(uper_encode_to_buffer(&asn_DEF_DL_DCCH_Message,&msg,tb+7,15).encoded==116);
    store32(tag,peer_f9(ik,fresh,1,tb+7,120));
    assert(uper_encode_to_buffer(&asn_DEF_DL_DCCH_Message,&msg,tb+7,15).encoded==116);
    ASN_STRUCT_FREE_CONTENTS_ONLY(asn_DEF_IntegrityProtectionAlgorithm,&alg);
    ASN_STRUCT_FREE_CONTENTS_ONLY(asn_DEF_CN_DomainIdentity,&ies->cn_DomainIdentity);

    struct umts_lab_security out;
    assert(umts_lab_security_complete(kc,0x3456,tb,sizeof tb,&out)==0);
    assert(out.fresh==fresh && !memcmp(out.ik,ik,16));
    assert(!memcmp(out.tb,"\x53\x45\x61\x80\x05\x11\xfc",7));
    assert(!memcmp(out.tb+15,"\x02\x00\x10",3));
    void *ptr=NULL;
    asn_dec_rval_t d=uper_decode(NULL,&asn_DEF_UL_DCCH_Message,&ptr,out.tb+7,8,0,0);
    assert(d.code==RC_OK && d.consumed==64);
    UL_DCCH_Message_t *ul=ptr;
    assert(ul->message.present==UL_DCCH_MessageType_PR_securityModeComplete);
    SecurityModeComplete_t *c=&ul->message.choice.securityModeComplete;
    assert(c->rrc_TransactionIdentifier==(long)(n&3) && c->ul_IntegProtActivationInfo);
    RRC_MessageSequenceNumberList_t *list=&c->ul_IntegProtActivationInfo->rrc_MessageSequenceNumberList;
    assert(list->list.count==4);
    for (int i=0;i<4;i++) assert(*list->list.array[i]==0);
    assert(ul->integrityCheckInfo && !ul->integrityCheckInfo->rrc_MessageSequenceNumber);
    BIT_STRING_t *mac=&ul->integrityCheckInfo->messageAuthenticationCode;
    assert(mac->size==4 && mac->bits_unused==0);
    uint8_t received[4],plain[8]={0};
    memcpy(received,mac->buf,4);
    store32(mac->buf,2);
    assert(uper_encode_to_buffer(&asn_DEF_UL_DCCH_Message,ul,plain,8).encoded==64);
    store32(tag,peer_f9(ik,fresh,0,plain,64));
    assert(!memcmp(tag,received,4));
    ASN_STRUCT_FREE(asn_DEF_UL_DCCH_Message,ul);
    check_attach(n,&out);
    check_pdp_accept(n,&out);
    check_complete_tb(&out,n%4);
    check_pdp(&out);
    check_dch(&out,n);
    check_bearer_header(&out,n&3);
    check_release(&out,n&3);
    umts_lab_security_clear(&out);
    assert(!memcmp(&out,&(struct umts_lab_security){0},sizeof out));
    if (n==0) {
        for (unsigned i=0;i<120;++i) {
            tb[7+i/8]^=1u<<(i%8);
            memset(&out,0xa5,sizeof out);
            assert(umts_lab_security_complete(kc,0x3456,tb,sizeof tb,&out)<0);
            assert(!memcmp(&out,&(struct umts_lab_security){0},sizeof out));
            tb[7+i/8]^=1u<<(i%8);
        }
        assert(umts_lab_security_complete(kc,0x3457,tb,sizeof tb,&out)<0);
        assert(umts_lab_security_complete(kc,0x3456,tb,44,&out)<0);
        kc[0]^=1;
        assert(umts_lab_security_complete(kc,0x3456,tb,sizeof tb,&out)<0);
    }
}
int main(void)
{
    for (unsigned n=0;n<16;n++) check(n);
    puts("PASS 16 release indications, verified commands and completions vs OpenBTS");
    puts("PASS 16 PDP requests and follow-up MAC checks, 16 protected SRB2 and SRB3 exchanges vs OpenBTS, 328 rejected bit changes");
}
