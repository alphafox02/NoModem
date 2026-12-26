/* SPDX-License-Identifier: AGPL-3.0-or-later */
#include "umts/umts_si.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

static int show(const struct umts_si_part *p)
{
	printf("type=%u kind=%u bits=%u index=%u segments=%u\n",
	       p->type, p->kind, p->nbits, p->index, p->count);
	if (p->kind != UMTS_SI_COMPLETE) return 0;
	if (!p->type) {
		struct umts_si_mib m;
		int rc = umts_si_read_mib(p, &m);
		if (rc) return rc;
		printf("MIB PLMN=%s-%s valueTag=%u references=%u\n", m.mcc, m.mnc, m.tag, m.count);
		for (unsigned i = 0; i < m.count; ++i) {
			struct umts_si_ref *r = &m.ref[i];
			printf("  SIB-Type=%u period=%u position=%u segments=%u tag=%u",
			       r->type, r->period, r->position, r->segments, r->tag);
			for (unsigned j = 0; j < r->offsets; j++) printf(" offset=%u", r->offset[j]);
			puts("");
		}
	} else if (p->type <= 3) {
		struct umts_si_identity id;
		int rc = umts_si_read_identity(p, &id);
		if (rc) return rc;
		if (p->type == 1) printf("LAC=%u\n", id.lac);
		if (p->type == 2) for (unsigned j = 0; j < id.ura_count; j++) printf("URA=%u\n", id.ura[j]);
		if (p->type == 3) printf("cell=%u sib4=%u\n", (unsigned)id.cell, id.sib4);
	}
	return 0;
}

int main(int argc, char **argv)
{
	if (argc != 3 || (strcmp(argv[1], "--scanner") && strcmp(argv[1], "--uper")) ||
	    strlen(argv[2]) != 62 || strspn(argv[2], "0123456789abcdefABCDEF") != 62) {
		fprintf(stderr, "usage: %s --scanner|--uper 62_HEX_DIGITS\n", argv[0]);
		return 2;
	}
	uint8_t bits[UMTS_SI_BITS];
	for (unsigned i = 0; i < 31; ++i) {
		char byte[3] = {argv[2][2*i], argv[2][2*i+1], 0};
		unsigned v = (unsigned)strtoul(byte, NULL, 16);
		if (i == 30) {
			if (!strcmp(argv[1], "--scanner")) {
				if (v > 63) return 2;
				v <<= 2;
			} else if (v & 3) return 2;
		}
		for (unsigned j = 0; j < 8 && 8*i+j < sizeof(bits); ++j)
			bits[8*i+j] = (v >> (7-j)) & 1;
	}
	struct umts_si_message m;
	int rc = umts_si_decode(bits, sizeof(bits), &m);
	printf("SFN=%u choice=%u\n", m.sfn, m.choice);
	for (unsigned i = 0; !rc && i < m.count; ++i) rc = show(&m.part[i]);
	if (rc) fprintf(stderr, "SI rejected (%d)\n", rc);
	return rc != 0;
}
