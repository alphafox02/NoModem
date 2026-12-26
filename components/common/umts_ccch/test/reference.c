// SPDX-License-Identifier: AGPL-3.0-or-later
#include "umts/ccch.h"
#include <assert.h>
#include <errno.h>
#include <stdio.h>
#include <string.h>
#include "UL-CCCH-Message.h"
#include "per_decoder.h"
#include "per_encoder.h"

void check_ccch_request(const char *digits, size_t n, const uint8_t *tb)
{
    uint8_t encoded[UMTS_CCCH_TB_BYTES] = {0};
    int bits = 20 + 4 * (int)n;
    assert((tb[0] & 0xc0) == 0);
    for (int i = bits; i < UMTS_CCCH_TB_BYTES * 8; i++)
        assert(!(tb[i/8] & (128u >> (i%8))));
    // OpenBTS MAC removes exactly two bits before invoking the UPER decoder.
    void *decoded = NULL;
    asn_dec_rval_t r = uper_decode(NULL, &asn_DEF_UL_CCCH_Message, &decoded,
                                  tb, UMTS_CCCH_TB_BYTES, 2, 0);
    assert(r.code == RC_OK && r.consumed == (size_t)bits - 2);
    UL_CCCH_Message_t *msg = decoded;
    assert(!msg->integrityCheckInfo);
    assert(msg->message.present == UL_CCCH_MessageType_PR_rrcConnectionRequest);
    RRCConnectionRequest_t *req = &msg->message.choice.rrcConnectionRequest;
    assert(!req->measuredResultsOnRACH && !req->v3d0NonCriticalExtensions);
    assert(req->initialUE_Identity.present == InitialUE_Identity_PR_imsi);
    IMSI_GSM_MAP_t *id = &req->initialUE_Identity.choice.imsi;
    assert(id->list.count == (int)n);
    for (size_t i = 0; i < n; i++) assert(*id->list.array[i] == digits[i] - '0');
    long value = -1;
    assert(!asn_INTEGER2long(&req->establishmentCause, &value));
    assert(value == EstablishmentCause_registration);
    assert(!asn_INTEGER2long(&req->protocolErrorIndicator, &value));
    assert(value == ProtocolErrorIndicator_noError);

    asn_enc_rval_t e = uper_encode_to_buffer(&asn_DEF_UL_CCCH_Message, msg, encoded, sizeof encoded);
    assert(e.encoded == bits - 2);
    for (int j = 0; j < bits - 2; j++)
        assert(((encoded[j/8] >> (7-j%8)) & 1) == ((tb[(j+2)/8] >> (7-(j+2)%8)) & 1));
    ASN_STRUCT_FREE(asn_DEF_UL_CCCH_Message, msg);
}
