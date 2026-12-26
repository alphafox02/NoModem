/* SPDX-License-Identifier: AGPL-3.0-or-later */
#include "umts/ccch.h"
#include <string.h>
#include "UL-DCCH-Message.h"
#include "STARTSingle.h"
#include "per_encoder.h"
#include <assert.h>
int main(void){
 for (unsigned i=0;i<4;i++){
  UL_DCCH_Message_t msg={0};
  msg.message.present=UL_DCCH_MessageType_PR_rrcConnectionSetupComplete;
  RRCConnectionSetupComplete_t *s=&msg.message.choice.rrcConnectionSetupComplete;
  s->rrc_TransactionIdentifier=i;
  for (int j=0;j<2;j++) {
   STARTSingle_t *el=calloc(1,sizeof(*el));
   assert(!asn_long2INTEGER(&el->cn_DomainIdentity,j));
   el->start_Value.buf=calloc(3,1);
   el->start_Value.size=3;
   el->start_Value.bits_unused=4;
   ASN_SEQUENCE_ADD(&s->startList.list,el);
  }
  unsigned char buf[48]={0};
  asn_enc_rval_t e=uper_encode_to_buffer(&asn_DEF_UL_DCCH_Message,&msg,buf,sizeof buf);
  assert(e.encoded==55);
  for (unsigned crnti=1;crnti<65536;crnti+=257) {
   uint8_t tb[32];
   assert(umts_setup_complete(crnti,i,tb,sizeof tb)==111);
   assert(tb[0]==(0x50|(crnti>>12)) && tb[1]==((crnti>>4)&255) && tb[2]==((crnti<<4)&255));
   assert(tb[3]==1 && tb[4]==249 && tb[5]==15 && tb[6]==254);
   assert(!memcmp(tb+7,buf,7));
   for (int k=14;k<32;k++) assert(!tb[k]);
  }
  ASN_STRUCT_FREE_CONTENTS_ONLY(asn_DEF_UL_DCCH_Message,&msg);
 }
 uint8_t tb[32];
 assert(umts_setup_complete(0,1,tb,32)<0);
 assert(umts_setup_complete(1,4,tb,32)<0);
 assert(umts_setup_complete(1,0,tb,31)<0);
 assert(umts_setup_complete(1,0,NULL,32)<0);
 puts("Setup Complete PASS all four transactions vs OpenBTS UPER, SRB1 MAC and UM headers");
}
