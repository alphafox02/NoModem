// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
#include <stdint.h>

/* Optional wired adapter, implemented in the companion S31 relay project.
 * One sensor datagram is outstanding. Read returns its length, zero on
 * idle, or a negative error. Send returns zero only after local delivery
 * to the socket layer. The adapter owns the address of the last sender. */
int lab_wired_start(void);
int lab_wired_arm(void);
int lab_wired_read(uint8_t *data, unsigned capacity);
int lab_wired_send(const uint8_t *data, unsigned length);
void lab_wired_close(void);
