/* SPDX-License-Identifier: AGPL-3.0-or-later */
#include "umts/ccch.h"
#include "UL-DCCH-Message.h"
#include "per_decoder.h"
#include "per_encoder.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
int main(void)
{
    uint8_t a[32],b[32],payload[34],reference[34]={0};
    assert(!umts_lab_packet_request(0x4567,0,a,sizeof a));
    assert(!umts_lab_packet_request(0x4567,1,b,sizeof b));
    assert(!memcmp(a,"\x54\x56\x72\x80\x00",5));
    assert(!memcmp(b,"\x54\x56\x72\x80\x0d\x0f\xfe",7));
    for (unsigned j=14;j<32;j++) assert(!b[j]);
    memcpy(payload,a+5,27);
    memcpy(payload+27,b+7,7);
    void *ptr=NULL;
    asn_dec_rval_t d=uper_decode(NULL,&asn_DEF_UL_DCCH_Message,&ptr,payload,sizeof payload,0,0);
    assert(d.code==RC_OK && d.consumed==269);
    UL_DCCH_Message_t *ul=ptr;
    assert(!ul->integrityCheckInfo && ul->message.present==UL_DCCH_MessageType_PR_initialDirectTransfer);
    InitialDirectTransfer_t *msg=&ul->message.choice.initialDirectTransfer;
    long domain;
    assert(!asn_INTEGER2long(&msg->cn_DomainIdentity,&domain) && domain==CN_DomainIdentity_ps_domain);
    assert(!msg->measuredResultsOnRACH && !msg->v3a0NonCriticalExtensions);
    assert(msg->nas_Message.size==29);
    uint8_t *nas=msg->nas_Message.buf;
    assert(nas[0]==8 && nas[1]==1 && nas[2]==2 && nas[5]==0x71 && nas[8]==8 && nas[9]==9);
    for (int i=1;i<15;i++) assert(((nas[10+(i-1)/2]>>(i%2?0:4))&15)==i%10);
    assert(nas[23]==5);
    asn_enc_rval_t e=uper_encode_to_buffer(&asn_DEF_UL_DCCH_Message,ul,reference,sizeof reference);
    assert(e.encoded==269 && !memcmp(payload,reference,sizeof payload));
    ASN_STRUCT_FREE(asn_DEF_UL_DCCH_Message,ul);
    assert(umts_lab_packet_request(0,0,a,32)<0 && umts_lab_packet_request(1,2,a,32)<0);
    assert(umts_lab_packet_request(1,1,NULL,32)<0 && umts_lab_packet_request(1,0,a,31)<0);
    puts("SRB3 initial direct transfer PASS two AM PDUs, PS, 269 UPER bits exact");
}
