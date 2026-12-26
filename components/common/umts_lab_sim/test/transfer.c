// SPDX-License-Identifier: AGPL-3.0-or-later
#include "umts/lab_sim.h"
#include "fixture.h"
#include "umts/rach_message.h"
#include "DL-DCCH-Message.h"
#include "UL-DCCH-Message.h"
#include "per_encoder.h"
#include "per_decoder.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static void check_asn(unsigned n, uint8_t req[22], const uint8_t dl[45],
                      const struct umts_lab_reply *reply, const uint8_t tb[32])
{
    DL_DCCH_Message_t msg={0};
    msg.message.present=DL_DCCH_MessageType_PR_downlinkDirectTransfer;
    DownlinkDirectTransfer_t *dt=&msg.message.choice.downlinkDirectTransfer;
    dt->present=DownlinkDirectTransfer_PR_r3;
    DownlinkDirectTransfer_r3_IEs_t *ies=&dt->choice.r3.downlinkDirectTransfer_r3;
    ies->rrc_TransactionIdentifier=n&3;
    assert(!asn_long2INTEGER(&ies->cn_DomainIdentity,CN_DomainIdentity_ps_domain));
    ies->nas_Message.buf=req;
    ies->nas_Message.size=22;
    uint8_t ref[25]={0};
    asn_enc_rval_t enc=uper_encode_to_buffer(&asn_DEF_DL_DCCH_Message,&msg,ref,sizeof ref);
    assert(enc.encoded==199 && !memcmp(ref,dl+7,sizeof ref));
    ies->nas_Message.buf=NULL;
    ASN_STRUCT_FREE_CONTENTS_ONLY(asn_DEF_DL_DCCH_Message,&msg);

    assert(!memcmp(tb,"\x53\x45\x62\x80\x15\x17\xfc",7));
    assert(!memcmp(tb+18,"\x02\x00\x10",3));
    for (unsigned i=21; i<32; i++) assert(!tb[i]);
    void *ptr=NULL;
    asn_dec_rval_t dec=uper_decode(NULL,&asn_DEF_UL_DCCH_Message,&ptr,tb+7,11,0,0);
    assert(dec.code==RC_OK && dec.consumed==85);
    UL_DCCH_Message_t *ul=ptr;
    assert(!ul->integrityCheckInfo && ul->message.present==UL_DCCH_MessageType_PR_uplinkDirectTransfer);
    UplinkDirectTransfer_t *u=&ul->message.choice.uplinkDirectTransfer;
    long domain;
    assert(!asn_INTEGER2long(&u->cn_DomainIdentity,&domain) && domain==CN_DomainIdentity_ps_domain);
    assert(!u->measuredResultsOnRACH && !u->laterNonCriticalExtensions);
    assert(u->nas_Message.size==8 && !memcmp(u->nas_Message.buf,reply->nas,8));
    memset(ref,0,sizeof ref);
    enc=uper_encode_to_buffer(&asn_DEF_UL_DCCH_Message,ul,ref,sizeof ref);
    assert(enc.encoded==85 && !memcmp(ref,tb+7,11));
    ASN_STRUCT_FREE(asn_DEF_UL_DCCH_Message,ul);
}

static void reject(struct umts_lab_sim *sim, uint16_t id, const uint8_t *dl, size_t n)
{
    struct umts_lab_transfer transfer;
    memset(&transfer,0xa5,sizeof transfer);
    assert(umts_lab_sim_transfer(sim,id,dl,n,&transfer)<0);
    assert(!memcmp(&transfer,&(struct umts_lab_transfer){0},sizeof transfer));
}

int main(int argc, char **argv)
{
    int samples=argc==2 && !strcmp(argv[1],"--samples");
    assert(argc==1 || samples);
    for (unsigned n=0; n<512; n++) {
        if (samples && n>=4 && (n<260 || n>=264)) continue;
        struct umts_lab_sim sim={.algorithm=n<256 ? UMTS_LAB_GSM_MILENAGE : UMTS_LAB_COMP128V1};
        uint8_t dl[45], req[22]={8,0x12,0,0,0x21,[21]=0x80};
        fixture(n,sim.key,sim.opc,req+5);
        if (samples) assert(fread(dl,1,sizeof dl,stdin)==sizeof dl);
        else fixture_dl(n,req,dl);
        struct umts_lab_reply reply;
        assert(!umts_lab_sim_answer(&sim,req,sizeof req,&reply));
        struct umts_lab_transfer result;
        assert(!umts_lab_sim_transfer(&sim,0x3456,dl,45,&result));
        check_asn(n,req,dl,&reply,result.tb);
        assert(!memcmp(reply.kc,result.kc,8));
        if (samples) {
            uint8_t phase[RACH_PHASE_BYTES];
            static uint32_t wave[RACH_WAVE_WORDS];
            assert(!rach_message(469,0,13,result.tb,sizeof result.tb,phase,sizeof phase));
            assert(rach_render_slice(phase,150,0,wave,RACH_WAVE_WORDS)==RACH_WAVE_WORDS);
        }
        umts_lab_reply_clear(&reply);
        umts_lab_transfer_clear(&result);
        assert(!memcmp(&result,&(struct umts_lab_transfer){0},sizeof result));
        if (!n) {
            reject(&sim,0x3457,dl,45);
            reject(&sim,0,dl,45);
            reject(NULL,0x3456,dl,45);
            reject(&sim,0x3456,NULL,45);
            for (unsigned i=0; i<45; ++i) reject(&sim,0x3456,dl,i);
            for (unsigned i=0; i<12; ++i) {
                dl[i]^=2;
                reject(&sim,0x3456,dl,45);
                dl[i]^=2;
            }
            dl[8]^=0x20; /* CS domain */
            reject(&sim,0x3456,dl,45);
            dl[8]^=0x20;
            dl[31]|=1;
            reject(&sim,0x3456,dl,45);
        }
        umts_lab_sim_clear(&sim);
    }
    if (samples) {
        assert(getchar()==EOF);
        puts("PASS 8 synthetic FACH pairs through SRB3, SIM, OpenBTS UPER and PRACH rendering");
        return 0;
    }
    puts("PASS 512 SRB3 responses vs OpenBTS UPER, four transactions, AM headers and invalid input");
}
