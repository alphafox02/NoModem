/* SPDX-License-Identifier: AGPL-3.0-or-later */
#pragma once
#include "umts/prach.h"
#ifdef __cplusplus
extern "C" {
#endif
enum { DPCCH_CHIPS=38400, DPCCH_WORDS=160000, DCH_LONG_WORDS=7360, DCH_SHORT_WORDS=4800, DCH_WIRED_SHORT_WORDS=5472 };
/* FDD uplink DPCCH slot format 0. Each slot supplies four control bits
 * in transmission order (two TFCI and two TPC, MSB first). */
int dpcch_chips(unsigned scrambling,const uint8_t control[15],struct prach_chip *dst,size_t room);
int dpdch_chips(unsigned scrambling,const uint8_t tb[48],struct prach_chip *dst,size_t room);
/* Periodic waveform. Sample zero is chip zero's center. Wraparound is
 * appropriate for repetitions of this same frame and control pattern. */
int dpcch_render(const struct prach_chip *chips,unsigned amp,unsigned first,uint32_t *dst,size_t count);
#ifdef __cplusplus
}
#endif
