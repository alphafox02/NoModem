/* SPDX-License-Identifier: AGPL-3.0-or-later */
#include <stdio.h>
#include <assert.h>
#include <stdint.h>
#include <string.h>
#include "DL-CCCH-Message.h"
#include "per_decoder.h"
#include "per_encoder.h"

int main(void)
{
    uint8_t raw[58],check[58]={0};
    assert(fread(raw,1,sizeof raw,stdin)==sizeof raw && getchar()==EOF);
    void *decoded=NULL;
    asn_dec_rval_t r=uper_decode(NULL,&asn_DEF_DL_CCCH_Message,&decoded,raw,sizeof raw,0,0);
    assert(r.code==RC_OK);
    DL_CCCH_Message_t *msg=decoded;
    assert(!msg->integrityCheckInfo && msg->message.present==DL_CCCH_MessageType_PR_rrcConnectionSetup);
    RRCConnectionSetup_t *setup=&msg->message.choice.rrcConnectionSetup;
    assert(setup->present==RRCConnectionSetup_PR_r3);
    RRCConnectionSetup_r3_IEs_t *s=&setup->choice.r3.rrcConnectionSetup_r3;
    assert(s->initialUE_Identity.present==InitialUE_Identity_PR_imsi);
    IMSI_GSM_MAP_t *id=&s->initialUE_Identity.choice.imsi;
    assert(id->list.count==15);
    for (int i=0;i<15;i++) assert(*id->list.array[i]==i%10);
    long state=-1;
    assert(!asn_INTEGER2long(&s->rrc_StateIndicator,&state) && state==RRC_StateIndicator_cell_FACH);
    assert(s->new_c_RNTI);
    assert(s->new_c_RNTI->size==2);
    unsigned crnti=(raw[14]&7)*8192u+raw[15]*32u+(raw[16]>>3);
    assert(crnti && crnti==(unsigned)(s->new_c_RNTI->buf[0]*256+s->new_c_RNTI->buf[1]));
    assert(s->rrc_TransactionIdentifier==((raw[10]>>3)&3));
    asn_enc_rval_t e=uper_encode_to_buffer(&asn_DEF_DL_CCCH_Message,msg,check,sizeof check);
    assert(e.encoded==(long)r.consumed && !memcmp(check,raw,sizeof raw));
    printf("Setup r3 matched, CELL_FACH, SRBs=%d transaction=%ld bits=%zu UPER exact\n",
           s->srb_InformationSetupList.list.count,s->rrc_TransactionIdentifier,r.consumed);
    ASN_STRUCT_FREE(asn_DEF_DL_CCCH_Message,msg);
}
