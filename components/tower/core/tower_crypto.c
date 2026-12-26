/* SPDX-License-Identifier: AGPL-3.0-or-later */
#include <stddef.h>
#include <stdint.h>

/* Milenage's secure wipe (the UE side has it in s3_softsim.c; the tower links it here). */
void ss_memzero(void *ptr, size_t len)
{
	volatile uint8_t *byte = ptr;

	while (len--) *byte++ = 0;
}
