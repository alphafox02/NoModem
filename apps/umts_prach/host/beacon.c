/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Offline receiver for the OpenBTS lab beacon. Score only the header on
 * every SI transmission, then independently decode scheduled SI blocks.
 * The receiver never adjusts the clock using a CRC or expected SI content. */
#include "umts/umts_bch.h"
#include "umts/umts_si.h"
#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum { MAXSLOTS=16384 };
struct slot { unsigned fn, sl; float x[18]; };
static struct slot obs[MAXSLOTS];
static unsigned n;
static uint8_t mask[4096][270];
static int header[270];
static unsigned origin, orientation;

static void init(void)
{
	/* t=0..10 depend only on the frame number, before the SI payload. */
	static const unsigned col[] = {0,12,25,6,18,3,15,26,9,22,2};
	for (unsigned i = 0; i < 11; ++i) header[9*col[i]] = 1;
	for (unsigned even = 0; even < 4096; even += 2) {
		uint8_t bits[246] = {0};
		for (unsigned i = 0; i < 11; ++i) bits[i] = (even >> (11-i)) & 1;
		umts_bch_encode(bits,mask[even],mask[even+1]);
	}
}

static int load(FILE *f)
{
	char line[2048];
	unsigned ln = 0, origins = 0;
	while (fgets(line,sizeof(line),f)) {
		++ln;
		if (strstr(line,"PSPAN_ORIGIN ")) {
			if (origins++ || n) { fprintf(stderr,"Multiple frame origins in scan\n"); return -1; }
			continue;
		}
		char *p = strstr(line,"PSPAN ");
		int packed = p != NULL;
		if (!packed) p = strstr(line,"MIBSLOT ");
		if (!p) continue;
		if (n == MAXSLOTS) return -1;
		struct slot *a = obs+n;
		char *q;
		p += packed ? 6 : 8;
		errno = 0;
		long fn = strtol(p,&q,10);
		if (errno || p == q) goto invalid;
		p = q;
		long sl = strtol(p,&q,10);
		if (errno || p == q || sl < 0 || sl >= 15) goto invalid;
		a->fn = (unsigned)fn & 4095U;
		a->sl = (unsigned)sl;
		p = q + strspn(q," \t");
		if (packed) {
			if (strspn(p,"0123456789abcdefABCDEF") != 36) goto invalid;
			for (int j = 0; j < 18; j++, p += 2) {
				char hex[3] = {p[0],p[1],0};
				int v = (int)strtol(hex,NULL,16);
				a->x[j] = (float)(v >= 128 ? v - 256 : v);
			}
		} else for (int j = 0; j < 18; j++) {
			a->x[j] = strtof(p,&q);
			if (p == q || !isfinite(a->x[j]) || fabsf(a->x[j]) > 1e10f) goto invalid;
			p = q;
		}
		if (p[strspn(p," \t\r\n")]) goto invalid;
		++n;
		continue;
invalid:
		fprintf(stderr,"Invalid slot on line %u\n",ln);
		return -1;
	}
	return !n || ferror(f) ? -1 : 0;
}

/* Positive soft value means bit zero. Conjugate before rotating. */
static float soft(const struct slot *a, unsigned j, unsigned o)
{
	float v = a->x[j ^ (o&1)];
	if ((o&4) && ((j^o)&1)) v = -v;
	if (o&2) v = -v;
	if ((o&1) && !(j&1)) v = -v;
	return v;
}

static int clock_fit(void)
{
	double top = -2, runner = -2;
	unsigned top_count = 0;
	for (unsigned o = 0; o < 8; ++o) {
		double score[4096] = {0}, energy = 0;
		unsigned used = 0;
		for (unsigned i = 0; i < n; ++i) {
			const struct slot *a = obs+i;
			for (unsigned j = 0; j < 18; ++j) {
				unsigned k = 18*a->sl+j;
				if (!header[k]) continue;
				float v = soft(a,j,o);
				if (!v) continue;
				++used;
				energy += fabs(v);
				for (unsigned s = 0; s < 4096; ++s)
					score[s] += mask[(s+a->fn)&4095][k] ? -v : v;
			}
		}
		if (!energy) continue;
		for (unsigned s = 0; s < 4096; ++s) {
			double val = score[s]/energy;
			if (val > top) {
				runner = top;
				top = val;
				origin = s;
				orientation = o;
				top_count = used;
			} else if (val > runner) runner = val;
		}
	}
	printf("slots=%u header_bits=%u best=%.5f second=%.5f\n",n,top_count,top,runner);
	if (top_count < 12 || !(top > runner + 1e-8) || top <= 0) return -1;
	printf("Candidate SFN(fn=0)=%u MIB phase=%u rot=%u conj=%u\n",
	       origin,(8-origin)&7,orientation&3,orientation>>2);
	return 0;
}

struct block { uint8_t bits[246]; struct umts_si_message si; };
static int read_si(unsigned period, unsigned pos, unsigned type, struct block *b)
{
	/* Normalize to an SFN of pos using the linearity of CRC, convolution
	 * and interleaving. Pos is a reference, not a captured timestamp. */
	float f[2][270] = {{0}};
	unsigned seen[2] = {0}, cnt[2] = {0}, observed = 0;
	for (unsigned i = 0; i < n; ++i) {
		const struct slot *a = obs+i;
		unsigned s = (origin + a->fn) & 4095U;
		if ((s & ~1U) % period != pos) continue;
		unsigned h = s & 1;
		for (unsigned j = 0; j < 18; ++j) {
			unsigned k = 18*a->sl + j;
			float v = soft(a,j,orientation);
			if (!v) continue;
			if (!(seen[h] & (1U<<a->sl))) ++cnt[h];
			seen[h] |= 1U<<a->sl;
			++observed;
			f[h][k] += (mask[s][k] ^ mask[pos+h][k]) ? -v : v;
		}
	}
	if (type) printf("SIB%u",type); else printf("MIB");
	printf(" pos=%u/%u slots=%u+%u soft=%u ",
	       pos,period,cnt[0],cnt[1],observed);
	if (!cnt[0] || !cnt[1] || !umts_bch_decode(f[0],f[1],b->bits)) {
		puts("unconfirmed");
		return -1;
	}
	if (umts_si_decode(b->bits,246,&b->si) || b->si.sfn != pos ||
	    b->si.count != 1 || b->si.part[0].type != type) {
		puts("SI header or schedule mismatch");
		return -1;
	}
	printf("normalized CRC OK bits=%u\n", b->si.part[0].nbits);
	return 0;
}

static int decode(void)
{
	struct block b;
	struct umts_si_mib mib;
	if (read_si(8,0,0,&b) || umts_si_read_mib(b.si.part,&mib)) return 1;
	printf("PLMN=%s-%s tag=%u refs=%u\n",mib.mcc,mib.mnc,mib.tag,mib.count);
	unsigned complete = 0;
	for (unsigned i = 0; i < mib.count; i++) {
		const struct umts_si_ref *r = &mib.ref[i];
		unsigned pos = r->position;
		uint8_t buf[16*222];
		struct umts_si_assembly s = {.bits=buf,.capacity=sizeof(buf)};
		struct umts_si_part p;
		int ok = 1;
		for (unsigned j = 0; j < r->segments; j++) {
			if (j) pos = (pos + (r->offsets ? r->offset[j-1] : 2)) % r->period;
			if (read_si(r->period,pos,r->type,&b)) { ok = 0; continue; }
			if (!ok) continue;
			const struct umts_si_part *a = b.si.part;
			if ((!j && a->count != r->segments) || (j && a->index != j) ||
			    umts_si_append(&s,a,&p) != (int)(j+1 == r->segments)) {
				puts("Segment sequence mismatch");
				ok = 0;
			}
		}
		if (!ok) continue;
		if (r->segments > 1) printf("SIB%u assembled %u bits\n",r->type,p.nbits);
		if (p.type <= 3) {
			struct umts_si_identity id;
			if (umts_si_read_identity(&p,&id)) { puts("Identity IE unsupported"); continue; }
			if (p.type == 1) printf("LAC=%u\n",id.lac);
			if (p.type == 2) for (unsigned k=0;k<id.ura_count;k++) printf("URA=%u\n",id.ura[k]);
			if (p.type == 3) printf("cell=%u\n",(unsigned)id.cell);
		}
		complete++;
	}
	printf("Scheduled SIBs completed=%u/%u\n",complete,mib.count);
	return 0;
}

int main(int argc, char **argv)
{
	if (argc != 2) { fprintf(stderr,"usage: beacon SINGLE_SCAN.log\n"); return 2; }
	FILE *f = fopen(argv[1],"r");
	if (!f) { perror("capture"); return 2; }
	int rc = load(f);
	fclose(f);
	if (rc) { fprintf(stderr,"Need one scan of PSPAN or MIBSLOT rows\n"); return 2; }
	init();
	if (clock_fit()) { puts("No unambiguous header estimate"); return 1; }
	return decode();
}
