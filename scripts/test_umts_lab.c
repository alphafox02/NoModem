// SPDX-License-Identifier: AGPL-3.0-or-later
/* Regression vectors for the public lab profile, checked with the OpenBTS
 * reference tests in umts_ccch and umts_prach. No hardware or external ASN.1. */
#include <assert.h>
#include <errno.h>
#include <stdio.h>
#include <string.h>
#include "umts/ccch.h"
#include "umts/prach.h"

static void check_messages(void)
{
	static const uint8_t registration[32] = {
		0x08, 0x24, 0x1d, 0x06, 0x14, 0xa5, 0x8c, 0x1d, 0x06, 0x18
	};
	static const uint8_t complete[32] = {
		0x51, 0x21, 0x30, 0x01, 0xf9, 0x0f, 0xfe, 0x48, 0x48, 0x00, 0x00, 0x20
	};
	static const uint8_t packet[2][32] = {
		{ 0x54, 0x56, 0x72, 0x80, 0x00, 0x14, 0x90, 0x7b,
		  0x00, 0xe0, 0x40, 0x08, 0x10, 0x08, 0x03, 0x88,
		  0x00, 0x00, 0x40, 0x49, 0x0a, 0x1b, 0x2c, 0x38,
		  0x49, 0x0a, 0x18, 0x07, 0x88, 0x80, 0x04, 0x23 },
		{ 0x54, 0x56, 0x72, 0x80, 0x0d, 0x0f, 0xfe, 0x20,
		  0x28, 0x1c, 0x00, 0x18 }
	};
	uint8_t tb[UMTS_CCCH_TB_BYTES];
	_Static_assert(sizeof tb == sizeof registration, "review message sizes");
	/* Same synthetic digits as seed 0, length 15 in the UPER comparison. */
	assert(umts_ccch_registration("074185296307418", 15, tb, sizeof tb) == 80);
	assert(!memcmp(tb, registration, sizeof tb));
	assert(umts_setup_complete(0x1213, 2, tb, sizeof tb) == 111);
	assert(!memcmp(tb, complete, sizeof tb));
	for (unsigned i = 0; i < 2; ++i) {
		assert(!umts_lab_packet_request(0x4567, i, tb, sizeof tb));
		assert(!memcmp(tb, packet[i], sizeof tb));
	}
}

static void check_preamble(void)
{
	static struct prach_chip chips[PRACH_CHIPS];
	static uint32_t words[PRACH_WORDS];
	assert(prach_chips(469, 0, 16, chips) == -EINVAL);
	assert(!prach_chips(469, 0, 13, chips));
	assert(prach_render(chips, 80, words, PRACH_WORDS - 1) == -ENOSPC);
	assert(prach_render(chips, 80, words, PRACH_WORDS) == PRACH_WORDS);
	uint32_t h = 0;
	for (size_t k = 0; k < PRACH_WORDS; ++k) h = h * 131u + words[k];
	assert(h == 0x165ef720u);
	for (unsigned s = 0; s < 120; ++s)
		assert(prach_access(s / 15, s % 15, 1, 5) == (s % 24 == 21));
}

int main(void)
{
	check_messages();
	check_preamble();
	puts("Lab transport blocks, preamble waveform and access slots passed");
	return 0;
}
