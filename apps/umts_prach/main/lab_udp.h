// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
#include <stdint.h>
#include <stdbool.h>

/* One BSD UDP socket and one outstanding datagram on the test bearer. */
int lab_udp_open(const uint8_t local[4],uint16_t token);
int lab_udp_send(unsigned bytes);
/* One open PDP socket. Submit, service the DCH until lab_udp_input succeeds,
 * then read once. A pending request or unread reply blocks the next submit.
 * Read returns the actual datagram size or a negative errno. */
enum { LAB_SENSOR_MAX=52, LAB_REPLY_MAX=128, LAB_RELAY_TURNS=8 };
int lab_udp_submit(const uint8_t *data,unsigned bytes);
int lab_udp_read(uint8_t *data,unsigned capacity);
bool lab_udp_pending(unsigned next_dl);
unsigned lab_udp_blocks(void);
unsigned lab_udp_ack(void);
int lab_udp_packet(unsigned index,uint8_t tb[48]);
int lab_udp_input(const uint8_t tb[35]);
/* True only if both the socket and the cellular interface closed. */
bool lab_udp_close(void);
int lab_dns_open(const uint8_t local[4]);
unsigned lab_dns_bytes(bool reply);

/* The TCP probe uses the same radio interface and AM segmentation. */
int lab_tcp_open(const uint8_t local[4],uint32_t token);
enum { LAB_TCP_ROUNDS=6, LAB_HTTP_ROUNDS=16 };
int lab_http_open(const uint8_t local[4],uint32_t token);
extern const uint8_t lab_tcp_sizes[LAB_TCP_ROUNDS];
int lab_tcp_stream_open(const uint8_t local[4],uint32_t token);
int lab_tcp_input(const uint8_t tb[35]);
unsigned lab_tcp_next(void);
bool lab_http_pending(unsigned next_dl);
