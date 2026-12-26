/* SPDX-License-Identifier: AGPL-3.0-or-later */
#include "umts/umts_si.h"
#include <assert.h>
#include <errno.h>
#include <stdio.h>
#include <string.h>

/* Public system information from the lab encoder. */
static const uint8_t mib[] = {0,0,0x40,0x25,0,0,0x44,0x20,0x64,0x20,0x33,0x21,
			      0x91,0x51,0,0x30,0x74,0xa0,0x3b};
static const uint8_t sib1[] = {0xc4,2,0x10,0x8b,0x20,0,1,0,0xce,1,0xab,0x40};
static const uint8_t sib2[] = {0,6,0x40};
static const uint8_t sib3[] = {0,0,0,0x28,0x42,0xc0,0x60,0,4,0xb4,0xff,0xff,0xfc};

struct block { uint8_t b[246]; unsigned n; };
static void put(struct block *x, unsigned v, unsigned n)
{
	assert(n <= 16 && x->n+n <= sizeof(x->b));
	while (n) x->b[x->n++] = (v >> --n) & 1;
}
static struct block start(unsigned choice)
{
	struct block x = {0};
	put(&x,88,11);
	put(&x,choice,4);
	return x;
}
static void item(struct block *x, unsigned type, const uint8_t *b, unsigned n)
{
	put(x,type,5);
	put(x,n-1,8);
	for (unsigned i = 0; i < n; ++i) put(x,b[i/8] >> (7-i%8),1);
}
static void check_mib(void)
{
	struct block x = start(7);
	put(&x,0,4);
	item(&x,0,mib,152);
	struct umts_si_message m;
	struct umts_si_mib v;
	assert(!umts_si_decode(x.b,246,&m) && m.sfn == 176 && m.choice == 7 && m.count == 1);
	struct umts_si_part p = m.part[0];
	assert(p.nbits == 152 && !umts_si_read_mib(&p,&v));
	assert(v.tag == 1 && !strcmp(v.mcc,"001") && !strcmp(v.mnc,"01") && v.count == 6);
	unsigned types[] = {1,2,3,5,7,11}, pos[] = {2,4,6,10,20,22};
	for (unsigned i = 0; i < v.count; ++i) {
		assert(v.ref[i].type == types[i] && v.ref[i].position == pos[i]);
		assert(v.ref[i].period == ((i == 0 || i == 3) ? 16 : 32));
		assert(v.ref[i].segments == (i == 3 ? 3 : 1));
	}
	assert(v.ref[3].offsets == 2 && v.ref[3].offset[0] == 2 && v.ref[3].offset[1] == 2);
	for (p.nbits = 0; p.nbits < 152; ++p.nbits) assert(umts_si_read_mib(&p,&v) < 0);
	memset(x.b+38,1,4);
	assert(umts_si_read_mib(&p,&v) == -EBADMSG);
	for (unsigned i = 0; i < 246; ++i) assert(umts_si_decode(x.b,i,&m) == -EMSGSIZE);
	x.b[245] = 1;
	assert(umts_si_decode(x.b,246,&m) == -EBADMSG);
	x.b[245] = 0;
	x.b[47] = 2;
	assert(umts_si_decode(x.b,246,&m) == -EBADMSG);
	x = start(12);
	assert(umts_si_decode(x.b,246,&m) == -EBADMSG);
}
static void check_identity(void)
{
	struct block x = start(7);
	put(&x,1,4);
	item(&x,1,sib1,94);
	item(&x,2,sib2,20);
	struct umts_si_message m;
	struct umts_si_identity id;
	assert(!umts_si_decode(x.b,246,&m) && m.count == 2);
	assert(!umts_si_read_identity(&m.part[0],&id) && id.lac == 132);
	assert(!umts_si_read_identity(&m.part[1],&id) && id.ura_count == 1 && id.ura[0] == 100);
	x = start(9);
	put(&x,3,5);
	for (unsigned i = 0; i < 102; ++i) put(&x,sib3[i/8] >> (7-i%8),1);
	assert(!umts_si_decode(x.b,246,&m) && m.part[0].nbits == 226);
	assert(!umts_si_read_identity(&m.part[0],&id) && id.cell == 10);
}
static void segment(struct block *x, unsigned field, unsigned n, unsigned value)
{
	put(x,5,5);
	put(x,field,4);
	if (n != 222) put(x,n-1,8);
	for (unsigned j = 0; j < n; ++j) put(x,value,1);
}
static void check_segments(void)
{
	struct block x[] = {start(1),start(2),start(3)};
	segment(x,2,222,1);
	segment(x+1,0,222,0);
	segment(x+2,1,22,1);
	struct umts_si_message m[3];
	for (int i = 0; i < 3; ++i) assert(!umts_si_decode(x[i].b,246,m+i));
	uint8_t buf[466];
	struct umts_si_assembly s = {.bits=buf,.capacity=465};
	struct umts_si_part out;
	assert(!umts_si_append(&s,m[0].part,&out));
	assert(umts_si_append(&s,m[2].part,&out) == -EBADMSG);
	assert(!umts_si_append(&s,m[1].part,&out));
	assert(umts_si_append(&s,m[2].part,&out) == -ENOSPC);
	s.capacity = sizeof(buf);
	assert(umts_si_append(&s,m[2].part,&out) == 1);
	assert(out.nbits == 466 && out.type == 5 && out.kind == UMTS_SI_COMPLETE);
	for (unsigned i = 0; i < 466; i++) assert(out.bits[i] == (i < 222 || i >= 444));
	assert(umts_si_append(&s,m[2].part,&out) == -EBADMSG);
	for (unsigned c = 0; c <= 10; ++c) {
		if (c == 1 || c == 2 || c == 9) continue;
		struct block y = start(c);
		unsigned n = 0;
		if (c >= 3 && c <= 6) segment(&y,0,5,1), ++n;
		if (c >= 5 && c <= 8) {
			put(&y,0,4);
			item(&y,2,sib2,20);
			++n;
		}
		if (c == 4 || c == 6 || c == 8) segment(&y,1,50,1), ++n;
		if (c == 10) segment(&y,0,222,0), ++n;
		assert(!umts_si_decode(y.b,246,m) && m->count == n);
	}
}
int main(void)
{
	check_mib();
	check_identity();
	check_segments();
	puts("SI wrapper, MIB, identities, segmentation and error cases passed");
}
