/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* SystemInformation-BCH and selected broadcast IEs in TS 25.331 section 11.
 * No heap, shared workspace or radio calls. */
#include "umts/umts_si.h"
#include <errno.h>
#include <string.h>

struct reader {
	const uint8_t *p;
	size_t left;
	int error;
};

static unsigned take(struct reader *r, unsigned n)
{
	if (r->error) return 0;
	if (n > r->left) {
		r->error = -EMSGSIZE;
		return 0;
	}
	unsigned v = 0;
	for (unsigned i = 0; i < n; ++i) {
		if (r->p[i] > 1) {
			r->error = -EBADMSG;
			return 0;
		}
		v = (v << 1) | r->p[i];
	}
	r->p += n;
	r->left -= n;
	return v;
}

static int padding(struct reader *r)
{
	if (r->error) return r->error;
	while (r->left) if (take(r, 1) || r->error) return -EBADMSG;
	return 0;
}

static int add(struct reader *r, struct umts_si_message *m, unsigned kind, int variable)
{
	if (m->count >= UMTS_SI_PARTS) return -EBADMSG;
	struct umts_si_part *p = &m->part[m->count++];
	p->kind = kind;
	p->type = take(r, 5);
	if (p->type == 31 || (p->type >= 8 && p->type <= 10)) return -EBADMSG;
	if (kind == UMTS_SI_FIRST) {
		p->count = 1 + take(r, 4);
		if (p->count < 2) return -EBADMSG;
	} else if (kind == UMTS_SI_COMPLETE) {
		p->count = 1;
	} else {
		p->index = 1 + take(r, 4);
		if (p->index > 15) return -EBADMSG;
	}
	p->nbits = variable ? 1 + take(r, 8) : kind == UMTS_SI_COMPLETE ? 226 : 222;
	if (r->error) return r->error;
	if (variable && p->nbits > 214) return -EBADMSG;
	if (p->nbits > r->left) return -EMSGSIZE;
	p->bits = r->p;
	r->p += p->nbits;
	r->left -= p->nbits;
	return 0;
}

int umts_si_decode(const uint8_t *bits, size_t nbits, struct umts_si_message *m)
{
	if (!bits || !m) return -EINVAL;
	if (nbits != UMTS_SI_BITS) return -EMSGSIZE;
	for (size_t i = 0; i < nbits; i++) if (bits[i] > 1) return -EBADMSG;
	memset(m, 0, sizeof(*m));
	struct reader r = {bits, nbits, 0};
	m->sfn = 2 * take(&r, 11);
	unsigned c = m->choice = take(&r, 4);
	int rc = 0;
	switch (c) {
	case 0: break;
	case 1: rc = add(&r, m, UMTS_SI_FIRST, 0); break;
	case 2: rc = add(&r, m, UMTS_SI_NEXT, 0); break;
	case 3: case 4: case 5: case 6: case 7: case 8:
		/* lastSegmentShort, completeSIB-List and firstSegmentShort
		 * occur in that order whenever concatenated. */
		if (c <= 6) rc = add(&r, m, UMTS_SI_LAST, 1);
		if (!rc && c >= 5) {
			unsigned n = 1 + take(&r, 4);
			for (unsigned i = 0; !rc && i < n; ++i) rc = add(&r, m, UMTS_SI_COMPLETE, 1);
		}
		if (!rc && (c == 4 || c == 6 || c == 8)) rc = add(&r, m, UMTS_SI_FIRST, 1);
		break;
	case 9: rc = add(&r, m, UMTS_SI_COMPLETE, 0); break;
	case 10: rc = add(&r, m, UMTS_SI_LAST, 0); break;
	default: return -EBADMSG;
	}
	return rc ? rc : padding(&r);
}

static int digits(struct reader *r, char *out, unsigned count)
{
	for (unsigned i = 0; i < count; i++) {
		unsigned v = take(r, 4);
		if (v > 9) return -EBADMSG;
		out[i] = (char)('0' + v);
	}
	out[count] = 0;
	return r->error;
}

static int reference(struct reader *r, struct umts_si_ref *ref)
{
	/* SIBSb-TypeAndTag is a different enumeration from SIB-Type.
	 * Support the simple PLMN, cell and untagged choices. */
	static const uint8_t type[32] = {
		1,2,3,4,5,6,7,0,0,0,11,12,13,14,15,16,17,18,19,0,24,27,28,20,0,0,25,26,29,30,0,0
	};
	ref->type = type[take(r, 5)];
	if (!ref->type) return -ENOTSUP;
	if (ref->type == 1) ref->tag = 1 + take(r, 8);
	else if (ref->type != 7 && ref->type != 18 && ref->type != 24) ref->tag = 1 + take(r, 2);
	unsigned has_count = take(r, 1);
	unsigned has_offsets = take(r, 1);
	ref->segments = has_count ? 1 + take(r, 4) : 1;
	unsigned pos = take(r, 4);
	if (pos > 10) return -EBADMSG;
	ref->period = 4U << pos;
	ref->position = 2 * take(r, pos + 1);
	if (has_offsets) {
		ref->offsets = 1 + take(r, 4);
		if (ref->offsets != ref->segments - 1) return -EBADMSG;
		for (unsigned i = 0; i < ref->offsets; ++i) ref->offset[i] = 2 + 2 * take(r, 4);
	}
	return r->error;
}

int umts_si_read_mib(const struct umts_si_part *p, struct umts_si_mib *mib)
{
	if (!p || !mib || !p->bits || p->kind != UMTS_SI_COMPLETE || p->type != 0) return -EINVAL;
	memset(mib, 0, sizeof(*mib));
	struct reader r = {p->bits, p->nbits, 0};
	if (take(&r, 1)) return -ENOTSUP; /* v690 extension */
	mib->tag = 1 + take(&r, 3);
	if (take(&r, 2)) return -ENOTSUP; /* GSM-MAP only */
	int rc = digits(&r, mib->mcc, 3);
	if (rc) return rc;
	unsigned len = 2 + take(&r, 1);
	rc = digits(&r, mib->mnc, len);
	if (rc) return rc;
	mib->count = 1 + take(&r, 5);
	for (unsigned i = 0; i < mib->count; i++) {
		rc = reference(&r, &mib->ref[i]);
		if (rc) return rc;
	}
	return padding(&r);
}

int umts_si_read_identity(const struct umts_si_part *p, struct umts_si_identity *id)
{
	if (!p || !id || !p->bits || p->kind != UMTS_SI_COMPLETE) return -EINVAL;
	struct reader r = {p->bits, p->nbits, 0};
	memset(id, 0, sizeof(*id));
	switch (p->type) {
	case 1:
		take(&r, 3); /* optional timers and extensions */
		if (take(&r, 3) != 1) return r.error ? r.error : -ENOTSUP;
		id->lac = take(&r, 16); /* two NAS octets in network order */
		break;
	case 2:
		take(&r, 1);
		id->ura_count = 1 + take(&r, 3);
		for (unsigned i = 0; i < id->ura_count; i++) id->ura[i] = take(&r, 16);
		return padding(&r);
	case 3:
		take(&r, 1);
		id->sib4 = take(&r, 1);
		id->cell = take(&r, 28);
		break;
	default: return -ENOTSUP;
	}
	return r.error;
}

int umts_si_append(struct umts_si_assembly *s, const struct umts_si_part *p, struct umts_si_part *out)
{
	if (!s || !p || !out || !p->bits || !p->nbits || !s->bits) return -EINVAL;
	if (p->kind == UMTS_SI_COMPLETE) {
		s->next = 0;
		*out = *p;
		return 1;
	}
	if (p->kind == UMTS_SI_FIRST) {
		if (p->count < 2 || p->count > 16 || p->index) return -EBADMSG;
		s->used = s->next = 0;
		s->type = p->type;
		s->count = p->count;
	} else if (!s->next || s->type != p->type || s->next != p->index ||
		   p->kind != (s->next + 1 == s->count ? UMTS_SI_LAST : UMTS_SI_NEXT)) {
		return -EBADMSG;
	}
	if (s->used > s->capacity || p->nbits > s->capacity - s->used) return -ENOSPC;
	if (p->nbits > 222) return -EBADMSG;
	memcpy(s->bits + s->used, p->bits, p->nbits);
	s->used += p->nbits;
	if (++s->next != s->count) return 0;
	s->next = 0;
	*out = (struct umts_si_part){.bits = s->bits, .nbits = (uint16_t)s->used,
		.type = s->type, .kind = UMTS_SI_COMPLETE, .count = 1};
	return 1;
}
