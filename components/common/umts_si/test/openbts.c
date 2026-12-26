/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Optional independent reference. Link against the local OpenBTS ASN library
 * only on the host. The firmware does not depend on asn1c. */
#include "umts/umts_si.h"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <MasterInformationBlock.h>
#include <SchedulingInformationSIBSb.h>
#include <SystemInformation-BCH.h>
#include <CompleteSIBshort.h>
#include <SibOFF-List.h>
#include <SibOFF.h>
#include <per_encoder.h>

static void bitstring(BIT_STRING_t *s, uint8_t *data, int n)
{
	s->buf = data;
	s->size = (n + 7) / 8;
	s->bits_unused = s->size * 8 - n;
}

static void check(int three, int offsets, int fixed)
{
	MasterInformationBlock_t m = {0};
	m.mib_ValueTag = 8;
	m.plmn_Type.present = PLMN_Type_PR_gsm_MAP;
	PLMN_Identity_t *id = &m.plmn_Type.choice.gsm_MAP.plmn_Identity;
	long digits[] = {0,0,1,0,1,7};
	for (int i = 0; i < 3; i++) assert(!ASN_SEQUENCE_ADD(&id->mcc.list, digits+i));
	for (int i = 3; i < 5+three; i++) assert(!ASN_SEQUENCE_ADD(&id->mnc.list, digits+i));
	const int types[] = {1,2,3,5,7,11}, periods[] = {16,32,32,16,32,32}, pos[] = {2,4,6,10,20,22};
	SchedulingInformationSIBSb_t refs[6] = {0};
	SibOFF_List_t off = {0};
	SibOFF_t delta[2] = {0};
	long count = 3;
	for (int i = 0; i < 6; i++) {
		SIBSb_TypeAndTag_t *tag = &refs[i].sibSb_Type;
		tag->present = types[i];
		switch (types[i]) {
		case 1: tag->choice.sysInfoType1 = 256; break;
		case 2: tag->choice.sysInfoType2 = 2; break;
		case 3: tag->choice.sysInfoType3 = 3; break;
		case 5: tag->choice.sysInfoType5 = 4; break;
		case 11: tag->choice.sysInfoType11 = 1; break;
		}
		struct SchedulingInformation__scheduling *s = &refs[i].scheduling.scheduling;
		if (periods[i] == 16) {
			s->sib_Pos.present = SchedulingInformation__scheduling__sib_Pos_PR_rep16;
			s->sib_Pos.choice.rep16 = pos[i]/2;
		} else {
			s->sib_Pos.present = SchedulingInformation__scheduling__sib_Pos_PR_rep32;
			s->sib_Pos.choice.rep32 = pos[i]/2;
		}
		if (types[i] == 5) {
			s->segCount = &count;
			if (offsets) {
				for (int j = 0; j < 2; j++) {
					assert(!asn_long2INTEGER(&delta[j], j));
					assert(!ASN_SEQUENCE_ADD(&off.list, &delta[j]));
				}
				s->sib_PosOffsetInfo = &off;
			}
		}
		assert(!ASN_SEQUENCE_ADD(&m.sibSb_ReferenceList.list, &refs[i]));
	}
	uint8_t inner[32] = {0}, packed[32] = {0}, bits[246];
	asn_enc_rval_t res = uper_encode_to_buffer(&asn_DEF_MasterInformationBlock, &m, inner, sizeof(inner));
	assert(res.encoded > 0 && res.encoded <= 214);
	SystemInformation_BCH_t msg = {0};
	msg.sfn_Prime = 2044;
	CompleteSIBshort_t item = {0};
	if (fixed) {
		msg.payload.present = SystemInformation_BCH__payload_PR_completeSIB;
		CompleteSIB_t *p = &msg.payload.choice.completeSIB;
		assert(!asn_long2INTEGER(&p->sib_Type, 0));
		bitstring(&p->sib_Data_fixed, inner, 226);
	} else {
		msg.payload.present = SystemInformation_BCH__payload_PR_completeSIB_List;
		assert(!asn_long2INTEGER(&item.sib_Type, 0));
		bitstring(&item.sib_Data_variable, inner, (int)res.encoded);
		assert(!ASN_SEQUENCE_ADD(&msg.payload.choice.completeSIB_List.list, &item));
	}
	res = uper_encode_to_buffer(&asn_DEF_SystemInformation_BCH, &msg, packed, sizeof(packed));
	assert(res.encoded > 0 && res.encoded <= 246);
	for (int i = 0; i < 246; i++) bits[i] = (packed[i/8] >> (7-i%8)) & 1;
	struct umts_si_message decoded;
	struct umts_si_mib mib;
	assert(!umts_si_decode(bits, sizeof(bits), &decoded));
	assert(decoded.sfn == 4088 && decoded.count == 1);
	assert(!umts_si_read_mib(&decoded.part[0], &mib));
	assert(mib.count == 6 && mib.tag == 8 && !strcmp(mib.mcc, "001"));
	assert(!strcmp(mib.mnc, three ? "017" : "01"));
	for (int i = 0; i < 6; i++) {
		const struct umts_si_ref *r = &mib.ref[i];
		assert(r->type == types[i] && r->period == periods[i] && r->position == pos[i]);
		assert(r->segments == (i == 3 ? 3 : 1));
	}
	assert(mib.ref[0].tag == 256 && mib.ref[3].tag == 4 && mib.ref[4].tag == 0);
	assert(mib.ref[3].offsets == offsets * 2);
	if (offsets) assert(mib.ref[3].offset[0] == 2 && mib.ref[3].offset[1] == 4);
	free(id->mcc.list.array);
	free(id->mnc.list.array);
	free(m.sibSb_ReferenceList.list.array);
	free(off.list.array);
	free(delta[0].buf);
	free(delta[1].buf);
	if (!fixed) free(msg.payload.choice.completeSIB_List.list.array);
	free(fixed ? msg.payload.choice.completeSIB.sib_Type.buf : item.sib_Type.buf);
}

int main(void)
{
	for (unsigned i = 0; i < 8; i++) check(i&1, (i>>1)&1, (i>>2)&1);
	puts("OpenBTS ASN.1 reference passed 8/8 MIB checks");
}
