/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Host check for umts_ssc_match_group (25.213 Table 4): recover code group and
 * frame offset from a 15-slot SSC sequence, exactly and with a few slot slips.
 * Table *values* are proven comma-free at generation; this proves the matcher
 * logic. Build: cc -Iinclude -O2 test/test_group.c umts_ssc_table.c -o /tmp/tg */

#include <stdio.h>
#include "umts/umts_sync.h"

static unsigned rng = 2246;
static int irand(int n){ rng = rng*1103515245u + 12345u; return (int)((rng>>16) % (unsigned)n); }

int main(void)
{
	const uint8_t (*tbl)[15] = umts_ssc_table();
	int exact_ok = 0, rot_ok = 0, err1_ok = 0, err2_ok = 0, trials = 5000;

	for (int t = 0; t < trials; t++) {
		unsigned g = irand(64), f = irand(15);
		int det[15];
		for (int i = 0; i < 15; i++) det[i] = tbl[g][(f + i) % 15] - 1; /* 0-based, frame-slot f */

		unsigned gg, ff;
		int h = umts_ssc_match_group(det, &gg, &ff);
		if (h == 15 && gg == g && ff == f) exact_ok++;

		/* a different rotation must track to the shifted offset, same group */
		int r = 1 + irand(14), rot[15];
		for (int i = 0; i < 15; i++) rot[i] = det[(i + r) % 15];
		unsigned gr, fr;
		if (umts_ssc_match_group(rot, &gr, &fr) == 15 && gr == g && fr == (f + r) % 15) rot_ok++;

		/* 1 slip */
		int e1[15]; for (int i = 0; i < 15; i++) e1[i] = det[i];
		e1[irand(15)] = irand(16);
		unsigned g1, f1;
		if (umts_ssc_match_group(e1, &g1, &f1) >= 13 && g1 == g && f1 == f) err1_ok++;

		/* 2 slips */
		int e2[15]; for (int i = 0; i < 15; i++) e2[i] = det[i];
		e2[irand(15)] = irand(16); e2[irand(15)] = irand(16);
		unsigned g2, f2;
		if (umts_ssc_match_group(e2, &g2, &f2) >= 12 && g2 == g && f2 == f) err2_ok++;
	}
	printf("exact recovery:    %d/%d  (%.1f%%)\n", exact_ok, trials, 100.0*exact_ok/trials);
	printf("rotation tracking: %d/%d  (%.1f%%)\n", rot_ok, trials, 100.0*rot_ok/trials);
	printf("1-slip recovery:   %d/%d  (%.1f%%)\n", err1_ok, trials, 100.0*err1_ok/trials);
	printf("2-slip recovery:   %d/%d  (%.1f%%)\n", err2_ok, trials, 100.0*err2_ok/trials);

	int fail = (exact_ok != trials) || (rot_ok != trials) || (err1_ok < trials*0.95);
	printf("\n%s\n", fail ? "FAILED" : "ALL PASS");
	return fail ? 1 : 0;
}
