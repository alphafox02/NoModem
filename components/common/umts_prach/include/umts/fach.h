/* SPDX-License-Identifier: AGPL-3.0-or-later */
#pragma once
#include <stdint.h>
#include <stddef.h>

/* OpenBTS lab FACH profile only. Each page has a first sample position
 * measured from the start of the capture, at 16 samples per microsecond. */
enum { FACH_WORDS=15872, FACH_SETUP_BYTES=58 };
struct fach_page { const uint32_t *words; uint32_t first; };
struct fach_setup {
    uint8_t pdu[FACH_SETUP_BYTES];
    uint32_t u_rnti;
    uint16_t c_rnti;
    unsigned transaction, frame, crc_count;
};
struct fach_work {
    int8_t i[38400], q[38400];
    int32_t llr[1080], metric[2][256];
    uint32_t decisions[380][8];
};
/* Return 1 after a consecutive CRC-valid pair for the synthetic identity,
 * zero if absent and a negative error on invalid input. nominal is the
 * expected position of the first full downlink frame, in samples. */
int fach_receive(const struct fach_page *pages, unsigned count, unsigned nominal,
                 struct fach_work *work, struct fach_setup *result);

/* Observe SRB3 STATUS on the current lab connection. Payload is not
 * exported. Return 1 only for an unambiguous cumulative ACK of both PDUs. */
struct fach_status { unsigned crc_count, directed, ack, data, other; };
int fach_packet_status(const struct fach_page *pages, unsigned count, unsigned nominal,
                       struct fach_work *work, uint16_t crnti, struct fach_status *out);

/* Collect the first SRB3 AM data block only with an ACK for both
 * initial uplink PDUs in this capture, in either order. Returns 1 on
 * success, 0 if missing or ambiguous, negative errno on bad arguments.
 * Treat tb as private RAM. Never print it or send it to the host. */
struct fach_pair { uint8_t tb[45]; };
int fach_packet_pair(const struct fach_page *pages, unsigned count, unsigned nominal,
                     struct fach_work *work, uint16_t crnti, struct fach_pair *out,
                     struct fach_status *status);

/* Passive diagnostic only. CRC and RRC shape do not authenticate the
 * message. Do not change security state based on these counters. */
struct fach_after_reply { unsigned crc_count, reply_ack, srb2, candidates; };
int fach_observe_after_reply(const struct fach_page *pages, unsigned count, unsigned nominal,
                             struct fach_work *work, uint16_t crnti, struct fach_after_reply *out);

/* Capture only. A positive return requires a separate MAC-I check. */
int fach_security_pair(const struct fach_page *pages,unsigned count,unsigned nominal,
                       struct fach_work *w,uint16_t crnti,struct fach_after_reply *out,
                       struct fach_pair *pair);
struct fach_after_complete { unsigned crc_count, ack, srb3; };
int fach_observe_after_complete(const struct fach_page *pages,unsigned count,unsigned nominal,
                               struct fach_work *w,uint16_t crnti,struct fach_after_complete *out);

/* After Security Mode Complete require its ACK and the next SRB3 data.
 * Caller must verify that data's MAC and NAS contents independently. */
int fach_attach_pair(const struct fach_page *pages,unsigned count,unsigned nominal,
                     struct fach_work *w,uint16_t crnti,struct fach_after_complete *out,
                     struct fach_pair *pair);
int fach_attach_ack(const struct fach_page *pages,unsigned count,unsigned nominal,
                    struct fach_work *w,uint16_t crnti,struct fach_status *out);

/* First SRB2 AM SDU after Security Mode in the one-shot lab session.
 * A CRC-valid reassembly still requires RRC integrity verification. */
struct fach_bearer {
    unsigned crc_count, ack, srb3, segments, bytes, complete, invalid;
    uint8_t sdu[512];
};
int fach_bearer_setup(const struct fach_page *pages,unsigned count,unsigned nominal,
                      struct fach_work *w,uint16_t crnti,struct fach_bearer *out);

struct fach_pilots { unsigned frames, compared, matched, control_matched, last_frame_sample; };
int fach_dch_pilots(const struct fach_page *pages,unsigned count,unsigned nominal,
                    struct fach_work *work,unsigned dl_code,unsigned offset_chips,
                    struct fach_pilots *out);

/* Decode soft bits of the SF64 OpenBTS downlink profile at zero offset.
 * Positive values mean zero. Hand only TFCI 1 frames to the turbo decoder. */
struct fach_dch_frame {
    unsigned first, tfci1, tfci0, pilot_permille;
    int32_t soft[900];
};
int fach_dch_demod(const struct fach_page *pages,unsigned count,unsigned nominal,
                   struct fach_work *w,unsigned dl_code,struct fach_dch_frame *frames,unsigned capacity);
