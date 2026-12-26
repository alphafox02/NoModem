// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
#include <stddef.h>
#include <stdint.h>

/* Lab receiver. 16 MS/s S31 packed words, split at one bank boundary.
 * Supply 512 samples of lead before the nominal first AICH symbol. */
enum { AICH_LEAD=512, AICH_WORDS=18432, AICH_CHIPS=4096 };
struct aich_result {
    int indication, signature, offset_samples;
    float pilot, amplitude, coherence;
};
struct aich_code { int8_t i[AICH_CHIPS], q[AICH_CHIPS]; };
int aich_decode(const uint32_t *a, size_t na, const uint32_t *b, size_t nb,
                unsigned psc, unsigned slot, struct aich_code *code,
                struct aich_result *result);

/* Generate the reference before the access opportunity. Decode the first
 * 10 symbols with a timing prediction from the preceding pilot lock. */
enum { AICH_EARLY_WORDS=11400 };
int aich_prepare(struct aich_code *code, unsigned psc, unsigned slot);
int aich_early(const uint32_t *words, size_t n, const struct aich_code *code,
               int offset_hint, struct aich_result *result);
