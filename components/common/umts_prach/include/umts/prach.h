/* SPDX-License-Identifier: AGPL-3.0-or-later */
#pragma once
#include <stdint.h>
#include <stddef.h>
#ifdef __cplusplus
extern "C" {
#endif
enum { PRACH_CHIPS = 4096, PRACH_DELAY = 25, PRACH_WORDS = 17067 + 2*PRACH_DELAY };
struct prach_chip { int8_t i, q; };
int prach_chips(unsigned psc, unsigned word, unsigned signature, struct prach_chip *dst);
int prach_render(const struct prach_chip *chips, unsigned amp, uint32_t *dst, size_t room);
/* Slots in OpenBTS time. Test subchannel after the configured AICH offset. */
int prach_access(unsigned frame, unsigned slot, unsigned subchannel, unsigned offset);
#ifdef __cplusplus
}
#endif
