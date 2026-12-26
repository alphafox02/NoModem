// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
#include <stdbool.h>
#include <stdint.h>

/* The wired UDP fixture can run on either end of the same lab link. */
#if defined(UMTS_WIRED_RELAY) && defined(ESP_PLATFORM)
#include "sdkconfig.h"
#endif
#if defined(UMTS_WIRED_RELAY) && CONFIG_UMTS_WIRED_TUNNEL_PEER
#define LAB_UDP_PEER_HOST 1u
#else
#define LAB_UDP_PEER_HOST 2u
#endif
#define LAB_UDP_PEER_IPV4 (0xc0000200u | LAB_UDP_PEER_HOST)

/* One outstanding echo at a time. This lab profile carries one IP packet per AM PDU. */
struct lab_echo {
    uint8_t local[4];
    uint32_t token;
    bool rb5_status; /* CRC-valid RB5 control in the current listen window. */
#ifdef UMTS_WIRED_RELAY
    bool idle_window; /* Locked to idle TFCI throughout the last reply window. */
#endif
    uint16_t sn; /* Number of verified request/reply pairs on this bearer. */
};

void lab_echo_request(const struct lab_echo *echo,uint8_t tb[48]);
bool lab_echo_reply(const struct lab_echo *echo,const uint8_t tb[35]);
void lab_echo_status(bool signalling,unsigned next,uint8_t tb[48]);

/* One outstanding SDU per direction, with seven-bit length indicators.
 * At most four uplink or five downlink PDUs for a 156-byte IP packet. */
enum { LAB_UDP_MAX=128, LAB_IP_MAX=28+LAB_UDP_MAX, LAB_UL_BLOCKS=4 };
struct lab_reassembly {
    uint8_t ip[LAB_IP_MAX];
    unsigned seen;
};

bool lab_udp_segment(const uint8_t *ip,unsigned bytes,unsigned first,unsigned index,uint8_t tb[48]);
int lab_udp_collect(struct lab_reassembly *rx,unsigned bytes,unsigned first,const uint8_t tb[35]);
bool lab_udp_from_peer(const uint8_t *ip,unsigned bytes,const uint8_t local[4]);
bool lab_udp_ipv4(const uint8_t *ip,unsigned bytes,const uint8_t local[4],const uint8_t *data,bool reply);

/* An unknown-length IP reply must terminate at a valid AM length
 * indicator and agree with the total length in its IPv4 header. */
int lab_ip_collect(struct lab_reassembly *rx,unsigned *bytes,unsigned first,const uint8_t tb[35]);
bool lab_dns_query(const uint8_t *ip,unsigned bytes,const uint8_t local[4]);
bool lab_dns_reply(const uint8_t *ip,unsigned bytes,const uint8_t local[4],const uint8_t *query);

/* In-order RB5 stream. A downlink PDU may finish a TCP ACK and carry
 * the start of the following IP packet in its remaining bytes. */
struct lab_stream {
    uint8_t ip[LAB_IP_MAX];
    unsigned length,next;
};
int lab_stream_input(struct lab_stream *s,const uint8_t tb[35],
                     int (*deliver)(const uint8_t *,unsigned));
bool lab_tcp_ipv4(const uint8_t *ip,unsigned bytes,const uint8_t local[4],bool reply);
