// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
#include <stdint.h>

/* Internal UIA1 primitive for the one-shot lab UE. The caller provides
 * a bit count and clears unused trailing bits in the final byte. */
uint32_t umts_lab_f9(const uint8_t key[16], uint32_t count, uint32_t fresh,
                     int direction, const uint8_t *data, int bits);
