/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Exercise SRB1 MAC demultiplexing with synthetic RLC AM blocks. */
#include "s3_lte_dl.h"
#include <assert.h>
#include <stdio.h>

static void expect_byte(struct s3_lte_srb1_rx *rx, uint8_t value)
{
	size_t size;
	const uint8_t *p = s3_lte_srb1_rx_peek(rx, &size);
	assert(p && size == 1 && *p == value);
	s3_lte_srb1_rx_pop(rx);
}

int main(void)
{
	/* Two SRB1 subheaders. The final length is implicit. STATUS acknowledges SN 7. */
	const uint8_t first[] = {0x21, 2, 1, 0, 28, 0x80, 0, 0xaa};
	const uint8_t last[] = {0x21, 3, 1, 0x80, 0, 0xaa, 0, 28};
	const uint8_t both[] = {0x21, 3, 1, 0x80, 0, 0xaa, 0x80, 1, 0xbb};
	const uint8_t bad[] = {0x21, 1, 1, 0, 0x80, 0, 0xaa};
	const uint8_t *cases[] = {first, last, both, bad};
	const size_t sizes[] = {sizeof(first), sizeof(last), sizeof(both), sizeof(bad)};
	for (unsigned i = 0; i < 4; ++i) {
		struct s3_lte_srb1_rx rx = {0};
		struct s3_lte_srb1_rx_result r;
		assert(s3_lte_srb1_rx_mac(&rx, cases[i], sizes[i], &r) == 2);
		assert((r.kind & S3_LTE_SRB1_RX_DATA) && r.rlc == 1);
		expect_byte(&rx, 0xaa);
		if (cases[i] == both) {
			assert(r.kind == S3_LTE_SRB1_RX_DATA);
			expect_byte(&rx, 0xbb);
		} else {
			assert(r.kind & S3_LTE_SRB1_RX_STATUS);
			if (cases[i] == bad) assert(r.status < 0 && r.sn == -1);
			else assert(!r.status && r.sn == 7 && !r.nacks && r.nack_sn == -1);
		}
		assert(!rx.queue_used);
	}
	puts("SRB1 multi-SDU 4/4 passed");
}
