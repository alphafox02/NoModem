// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
/* OpenBTS lab DCH, SF64, 10ms. Positive soft values mean zero.
 * 276 payload bits, MSB first, followed by four zero fill bits. */
struct dch_decoder {
    int32_t forward[296][8];
    int16_t coded[888], apriori[292], extrinsic[292];
};
int dch_decode(struct dch_decoder *w,const int32_t llr[900],uint8_t tb[35]);
#ifdef __cplusplus
}
#endif
