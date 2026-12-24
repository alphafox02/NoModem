/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* PRACH timing for preamble format 0, configurations 0-15 (FDD), from the subframe the preamble goes out in.
 * Plain C: also checked on a PC. Configuration 3 (subframe 1) gives RAR subframes 5 and 6, RA-RNTI 2 and the Msg3
 * DMRS slot 14. */
#ifndef PRACH_TIMING_H
#define PRACH_TIMING_H

#include <stdbool.h>

/* Configurations 0-2 and 15 send in even frames only (36.211 table 5.7.1-2). */
static inline bool prach_even_frames(unsigned index)
{
	return index < 3U || index == 15U;
}

/* The two RAR captures (which 0, 1): 4 and 5 subframes after the preamble's. Not wrapped: 10 and up are the next
 * frame's. */
static inline unsigned prach_rar_subframe(unsigned prach_subframe, unsigned which)
{
	return prach_subframe + 4U + which;
}

/* RA-RNTI = 1 + t_id + 10 f_id (36.321 5.1.4): t_id the subframe, f_id 0 in FDD. */
static inline unsigned prach_ra_rnti(unsigned prach_subframe)
{
	return 1U + prach_subframe;
}

/* The slot of Msg3's HARQ retry `retry` (8 subframes apart) when the first RAR capture answers with no delay
 * (Msg3 6 subframes after it): the slot whose DMRS is made ahead. */
static inline unsigned prach_msg3_slot(unsigned prach_subframe, unsigned retry)
{
	return 2U * ((prach_rar_subframe(prach_subframe, 0) + 6U + 8U * retry) % 10U);
}

#endif
