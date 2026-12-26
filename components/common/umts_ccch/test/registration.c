// SPDX-License-Identifier: AGPL-3.0-or-later
#include "umts/ccch.h"
#include <assert.h>
#include <errno.h>
#include <stdio.h>
#include <string.h>
void check_ccch_request(const char *, size_t, const uint8_t *);

static void check(const char *digits, size_t n)
{
    uint8_t tb[UMTS_CCCH_TB_BYTES + 1];
    memset(tb, 0xff, sizeof tb);
    int bits = umts_ccch_registration(digits, n, tb, sizeof tb);
    assert(bits == 20 + 4 * (int)n && tb[UMTS_CCCH_TB_BYTES] == 0xff);
    check_ccch_request(digits, n, tb);
}

int main(void)
{
    char digits[22];
    for (unsigned seed=0; seed<10; seed++) {
        for (unsigned j=0; j<sizeof digits; j++) digits[j] = '0'+(j*7+seed)%10;
        for (unsigned n=6; n<=21; n++) check(digits, n);
    }
    uint8_t out[UMTS_CCCH_TB_BYTES];
    memset(out, 0xa5, sizeof out);
    assert(umts_ccch_registration(NULL, 15, out, sizeof out) == -EINVAL);
    assert(umts_ccch_registration(digits, 15, NULL, sizeof out) == -EINVAL);
    assert(umts_ccch_registration(digits, 5, out, sizeof out) == -EINVAL);
    assert(umts_ccch_registration(digits, 22, out, sizeof out) == -EINVAL);
    assert(umts_ccch_registration(digits, 15, out, sizeof out-1) == -ENOSPC);
    digits[14] = 'x';
    assert(umts_ccch_registration(digits, 15, out, sizeof out) == -EINVAL);
    for (size_t i=0; i<sizeof out; i++) assert(out[i] == 0xa5);
    puts("CCCH PASS 160 OpenBTS UPER round trips, MAC header, padding and invalid input");
}
