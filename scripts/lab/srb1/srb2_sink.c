/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The SRB2 sink must ACK exactly what the full RLC AM receiver would: random AMD PDUs and segments, both
 * receivers fed alike, their STATUS PDUs compared after every PDU. */
#include "s3_lte_dl.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static uint32_t rng = 0x5eed2u;

static unsigned rnd(unsigned n)
{
	rng ^= rng << 13;
	rng ^= rng >> 17;
	rng ^= rng << 5;
	return rng % n;
}

/* One AMD PDU (or segment of a 6-byte data field) for sn; returns its size. */
static size_t amd(uint8_t *out, unsigned sn, bool poll)
{
	enum { field = 6 };
	const unsigned fi = rnd(4);
	if (rnd(3)) {
		out[0] = (uint8_t)(0x80U | (poll ? 0x20U : 0) | fi << 3 | (sn >> 8));
		out[1] = (uint8_t)sn;
		memset(out + 2, 0xa5, field);
		return 2 + field;
	}
	const unsigned so = rnd(field), len = 1 + rnd(field - so);
	const bool lsf = so + len == field;
	out[0] = (uint8_t)(0xc0U | (poll ? 0x20U : 0) | fi << 3 | (sn >> 8));
	out[1] = (uint8_t)sn;
	out[2] = (uint8_t)((lsf ? 0x80U : 0) | so >> 8);
	out[3] = (uint8_t)so;
	memset(out + 4, 0x5a, len);
	return 4 + len;
}

int main(void)
{
	static struct s3_lte_rlc_am_rx full;
	unsigned runs = 2000, pdus = 0, moved = 0;
	for (unsigned run = 0; run < runs; run++) {
		memset(&full, 0, sizeof(full));
		struct s3_lte_rlc_am_sink sink = {0};
		const unsigned base = rnd(1024);
		full.vr_r = sink.vr_r = (uint16_t)base;
		for (unsigned i = 0; i < 300; i++) {
			/* Mostly near VR(R): in order, reordered, duplicated or beyond the window. */
			const unsigned ahead = rnd(8) ? rnd(6) : rnd(40);
			const unsigned sn = (full.vr_r + ahead + (rnd(10) ? 0 : 1023)) % 1024;
			uint8_t pdu[16];
			const size_t size = amd(pdu, sn, !rnd(4));
			const uint16_t before = sink.vr_r;
			assert(s3_lte_rlc_am_rx_pdu(&full, pdu, size, NULL, NULL) >= 0);
			assert(s3_lte_rlc_am_sink_pdu(&sink, pdu, size) == (sink.vr_r != before));
			moved += sink.vr_r != before;
			assert(full.vr_r == sink.vr_r && full.vr_h == sink.vr_h && full.held == sink.held);
			assert(full.seg_so == sink.seg_so && full.status_needed == sink.status_needed);
			uint8_t a[64], b[64];
			const int na = s3_lte_rlc_am_status(&full, a, sizeof(a));
			const int nb = s3_lte_rlc_am_sink_status(&sink, b, sizeof(b));
			assert(na > 0 && na == nb && !memcmp(a, b, (size_t)na));
			full.status_needed = sink.status_needed = false;
			pdus++;
		}
	}
	/* Through the MAC: an SRB2 AMD PDU is accounted and ACKed, never queued as an SRB1 message. */
	struct s3_lte_srb1_rx rx = {0};
	struct s3_lte_srb1_rx_result r;
	const uint8_t mac[] = {0x02, 0xa0, 0x00, 0xde, 0xad};	/* LCID 2, P = 1, SN 0 */
	assert(s3_lte_srb1_rx_mac(&rx, mac, sizeof(mac), &r) == 1);
	assert(r.kind == S3_LTE_SRB1_RX_SRB2 && !rx.pdus && rx.srb2.vr_r == 1 && rx.srb2.status_needed);
	uint8_t status[4];
	assert(s3_lte_rlc_am_sink_status(&rx.srb2, status, sizeof(status)) == 2);
	assert(status[0] == 0x00 && status[1] == 0x04);	/* ACK_SN 1, no NACKs */
	printf("SRB2 sink: %u PDUs in %u runs match the full receiver (%u advances), MAC path ok\n", pdus, runs,
	       moved);
	return 0;
}
