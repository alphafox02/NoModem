// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
#include <stddef.h>
#include <stdint.h>

/* Fixed 16 Msps OpenBTS lab profile, PSC 469. One workspace per scan.
 * Run on the radio task, never concurrently with another BCH decoder. */
enum { ACQ_SAMPLES=46080, ACQ_LIMIT=240, ACQ_ALIGN=8 };
struct acq;
struct acq_lock {
    unsigned frame;
    float error_chips, hz, peak;
};
struct acq_target {
    uint64_t tick;
    unsigned origin, slot;
    float residual, slope;
};
size_t acq_bytes(void);
/* Provide at least acq_bytes() at an ACQ_ALIGN boundary. */
struct acq *acq_init(void *mem, size_t bytes, unsigned mhz);
int acq_push(struct acq *a, const int8_t *iq, size_t samples, uint64_t tick,
             struct acq_lock *lock);
int acq_verify(struct acq *a);
int acq_predict(const struct acq *a, uint64_t now, struct acq_target *out);
