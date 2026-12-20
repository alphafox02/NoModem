/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* One-port grants. The generator independently checks the expected TBS with srsRAN. */
static const struct dl_case {
	int prbs, mcs, bytes;
} dl_cases[] = {
	{3, 0, 7}, {6, 4, 51}, {18, 0, 61}, {21, 0, 71},
	{50, 0, 173}, {9, 9, 177}, {33, 2, 185}, {15, 6, 193},
	{6, 14, 193}, {3, 15, 105},
};
enum { dl_case_count = sizeof(dl_cases) / sizeof(dl_cases[0]) };
