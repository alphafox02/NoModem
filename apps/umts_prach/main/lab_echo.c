// SPDX-License-Identifier: AGPL-3.0-or-later
#include "lab_echo.h"
#include <string.h>

/* Documentation network routed only to the lab's isolated echo namespace. */
static const uint8_t peer[4]={192,0,2,2};

static unsigned checksum(const uint8_t *data,unsigned bytes)
{
    unsigned sum=0;
    for (unsigned i=0;i<bytes;i+=2) sum+=((unsigned)data[i]<<8)|data[i+1];
    while (sum>>16) sum=(sum&65535)+(sum>>16);
    return (~sum)&65535;
}

static void put16(uint8_t *out,unsigned value)
{
    out[0]=(uint8_t)(value>>8);
    out[1]=(uint8_t)value;
}

/* OpenBTS uses an ACK SUFI followed by the first missing 12-bit SN. */
static void status(uint8_t *p,unsigned next)
{
    p[0]=2;
    put16(p+1,next<<4);
}

static void pack(unsigned bearer,const uint8_t pdu[47],uint8_t tb[48])
{
    tb[0]=(uint8_t)((bearer-1)<<4);
    for (unsigned j=0;j<47;j++) {
        tb[j]|=pdu[j]>>4;
        tb[j+1]=(uint8_t)(pdu[j]<<4);
    }
}

void lab_echo_status(bool signalling,unsigned next,uint8_t tb[48])
{
    uint8_t pdu[47]={0};
    status(pdu,next);
    pack(signalling ? 3 : 5,pdu,tb);
}

void lab_echo_request(const struct lab_echo *echo,uint8_t tb[48])
{
    /* Poll on every request. After the first pair, replace padding with
     * a piggybacked ACK for the replies verified so far. */
    uint8_t pdu[47]={0x80,5,57,254};
    put16(pdu,0x8005u|(echo->sn<<3));
    if (echo->sn) {
        pdu[3]=252;
        status(pdu+32,echo->sn);
    }
    uint8_t *ip=pdu+4,*icmp=ip+20;
    ip[0]=0x45;
    ip[3]=28;
    ip[6]=0x40;
    ip[8]=4;
    ip[9]=1;
    memcpy(ip+12,echo->local,4);
    memcpy(ip+16,peer,4);
    put16(ip+10,checksum(ip,20));
    icmp[0]=8;
    put16(icmp+4,echo->token>>16);
    put16(icmp+6,echo->token);
    put16(icmp+2,checksum(icmp,8));

    pack(5,pdu,tb);
}

bool lab_echo_reply(const struct lab_echo *echo,const uint8_t tb[35])
{
    if (tb[0]>>4!=4) return false;
    uint8_t pdu[34];
    for (unsigned j=0;j<34;j++) pdu[j]=(uint8_t)((tb[j]<<4)|(tb[j+1]>>4));
    unsigned header=((unsigned)pdu[0]<<8)|pdu[1];
    if ((header&0xfffb)!=(0x8001u|(echo->sn<<3)) || pdu[2]!=57 ||
        (pdu[3]!=254 && pdu[3]!=252)) return false;
    const uint8_t *ip=pdu+4,*icmp=ip+20;
    if (ip[0]!=0x45 || ip[2] || ip[3]!=28 || (ip[6]&0xbf) || ip[7] ||
        !ip[8] || ip[9]!=1 || checksum(ip,20) ||
        memcmp(ip+12,peer,4) || memcmp(ip+16,echo->local,4)) return false;
    uint32_t token=0;
    for (unsigned j=4;j<8;j++) token=(token<<8)|icmp[j];
    return !icmp[0] && !icmp[1] && !checksum(icmp,8) && token==echo->token;
}

/* The AM headers leave 45 bytes on uplink and 32 on downlink. A PDU
 * ending exactly at the boundary needs an extra PDU with LI zero. */
bool lab_udp_segment(const uint8_t *ip,unsigned bytes,unsigned first,unsigned index,uint8_t tb[48])
{
    if (bytes<28 || bytes>LAB_IP_MAX || index>bytes/45 || first>=4096) return false;
    uint8_t pdu[47]={0};
    unsigned header=0x8000u|(((first+index)&4095)<<3);
    unsigned left=bytes-index*45;
    if (left>=45) {
        memcpy(pdu+2,ip+index*45,45);
    } else {
        header|=5; /* Poll only on the last PDU. */
        pdu[2]=(uint8_t)(left<<1);
        unsigned start=3;
        if (left<44) { pdu[2]|=1; pdu[3]=254; start=4; }
        memcpy(pdu+start,ip+index*45,left);
    }
    put16(pdu,header);
    pack(5,pdu,tb);
    return true;
}

/* The terminal LI may arrive before the first block. Preserve the length
 * and bitmap independently. Only deliver a contiguous, consistent SDU. */
static int collect(struct lab_reassembly *rx,unsigned *length,unsigned first,const uint8_t tb[35])
{
    unsigned bytes=*length;
    if ((bytes && bytes<28) || bytes>LAB_IP_MAX || first>=4096) return -1;
    if (tb[0]>>4!=4 || !(tb[0]&8)) return 0;
    uint8_t pdu[34];
    for (unsigned j=0;j<34;j++) pdu[j]=(uint8_t)((tb[j]<<4)|(tb[j+1]>>4));
    unsigned sn=(((unsigned)pdu[0]<<8)|pdu[1])>>3;
    unsigned index=(sn-first)&4095;
    if (index>LAB_IP_MAX/32 || (bytes && index>bytes/32)) return 0;
    unsigned n=32,offset=2;
    if (pdu[1]&3) {
        if ((pdu[1]&3)!=1) return -1;
        n=pdu[2]>>1;
        if (n==31 && pdu[2]==62) offset=3;
        else if (n<31 && (pdu[2]&1) && pdu[3]==254) offset=4;
        else return -1;
        unsigned end=index*32+n;
        if (end<28 || end>LAB_IP_MAX || (bytes && end!=bytes) ||
            (rx->seen>>(index+1)) || (!bytes && (rx->seen&(1u<<index)))) return -1;
        bytes=end;
    } else if (index*32+32>LAB_IP_MAX || (bytes && index>=bytes/32)) return -1;
    uint8_t *dest=rx->ip+index*32;
    if ((rx->seen&(1u<<index)) && memcmp(dest,pdu+offset,n)) return -1;
    memcpy(dest,pdu+offset,n);
    rx->seen|=1u<<index;
    *length=bytes;
    return bytes && rx->seen==(1u<<(bytes/32+1))-1;
}

int lab_udp_collect(struct lab_reassembly *rx,unsigned bytes,unsigned first,const uint8_t tb[35])
{
    if (!bytes) return -1;
    return collect(rx,&bytes,first,tb);
}

int lab_ip_collect(struct lab_reassembly *rx,unsigned *bytes,unsigned first,const uint8_t tb[35])
{
    int complete=collect(rx,bytes,first,tb);
    if (complete==1 && (rx->ip[0]!=0x45 || rx->ip[2] || rx->ip[3]!=*bytes)) return -1;
    return complete;
}

static bool valid_udp(const uint8_t *ip,unsigned bytes,const uint8_t local[4],bool reply)
{
    if (bytes<28 || bytes>LAB_IP_MAX || ip[0]!=0x45 || ip[2] || ip[3]!=bytes ||
        (ip[6]&0xbf) || ip[7] || !ip[8] || ip[9]!=17 || checksum(ip,20) ||
        memcmp(ip+12,reply ? peer : local,4) || memcmp(ip+16,reply ? local : peer,4) ||
        ip[24] || ip[25]!=bytes-20) return false;
    uint8_t pseudo[LAB_IP_MAX-8]={0};
    memcpy(pseudo,ip+12,8);
    pseudo[9]=17;
    pseudo[11]=(uint8_t)(bytes-20);
    memcpy(pseudo+12,ip+20,bytes-20);
    return (ip[26] || ip[27]) && !checksum(pseudo,(bytes-8+1)&~1u);
}

/* Different-length replies still require the lab peer, both ports,
 * the assigned local address, unfragmented IPv4 and both checksums. */
bool lab_udp_from_peer(const uint8_t *ip,unsigned bytes,const uint8_t local[4])
{
    return valid_udp(ip,bytes,local,true) && bytes>28 &&
           ip[20]*256+ip[21]==39031 && ip[22]*256+ip[23]==39032;
}

bool lab_udp_ipv4(const uint8_t *ip,unsigned bytes,const uint8_t local[4],const uint8_t *data,bool reply)
{
    return valid_udp(ip,bytes,local,reply) &&
        (ip[20]*256+ip[21])==(reply ? 39031 : 39032) &&
        (ip[22]*256+ip[23])==(reply ? 39032 : 39031) && !memcmp(ip+28,data,bytes-28);
}

static const uint8_t question[]={3,'s','3','1',4,'t','e','s','t',0,0,1,0,1};

bool lab_dns_query(const uint8_t *ip,unsigned bytes,const uint8_t local[4])
{
    static const uint8_t header[]={1,0,0,1,0,0,0,0,0,0};
    return bytes==40+sizeof question && valid_udp(ip,bytes,local,false) &&
        (ip[20] || ip[21]) && !ip[22] && ip[23]==53 &&
        !memcmp(ip+30,header,sizeof header) && !memcmp(ip+40,question,sizeof question);
}

bool lab_dns_reply(const uint8_t *ip,unsigned bytes,const uint8_t local[4],const uint8_t *query)
{
    /* Check the endpoint, transaction and original question. lwIP must
     * parse the answer and report the resulting address independently. */
    return bytes>40+sizeof question && valid_udp(ip,bytes,local,true) &&
        !ip[20] && ip[21]==53 && !memcmp(ip+22,query+20,2) && !memcmp(ip+28,query+28,2) &&
        (ip[30]&0xfa)==0x80 && !(ip[31]&15) && !ip[32] && ip[33]==1 &&
        (ip[34] || ip[35]) && !memcmp(ip+40,question,sizeof question);
}

bool lab_tcp_ipv4(const uint8_t *ip,unsigned bytes,const uint8_t local[4],bool reply)
{
    if (bytes<40 || bytes>LAB_IP_MAX || ip[0]!=0x45 || ip[2] || ip[3]!=bytes ||
        (ip[6]&0xbf) || ip[7] || !ip[8] || ip[9]!=6 || checksum(ip,20) ||
        memcmp(ip+12,reply ? peer : local,4) || memcmp(ip+16,reply ? local : peer,4) ||
        (ip[20]*256+ip[21])!=(reply ? 39033 : 39034) ||
        (ip[22]*256+ip[23])!=(reply ? 39034 : 39033) ||
        ip[32]>>4<5 || 20u+4u*(ip[32]>>4)>bytes) return false;
    uint8_t pseudo[LAB_IP_MAX-8]={0};
    memcpy(pseudo,ip+12,8);
    pseudo[9]=6;
    pseudo[11]=(uint8_t)(bytes-20);
    memcpy(pseudo+12,ip+20,bytes-20);
    return !checksum(pseudo,(bytes-8+1)&~1u);
}

static int append_ip(struct lab_stream *s,const uint8_t *chunk,unsigned n)
{
    if (s->length>LAB_IP_MAX || n>LAB_IP_MAX-s->length) return -1;
    memcpy(s->ip+s->length,chunk,n);
    s->length+=n;
    if (s->length>=4 && (s->ip[0]!=0x45 || s->ip[2] || s->ip[3]<40 ||
                         s->ip[3]>LAB_IP_MAX || s->ip[3]<s->length)) return -1;
    return 0;
}

int lab_stream_input(struct lab_stream *s,const uint8_t tb[35],
                     int (*deliver)(const uint8_t *,unsigned))
{
    if (tb[0]>>4!=4 || !(tb[0]&8)) return 0;  /* Other bearer or STATUS */
    uint8_t pdu[34];
    for (unsigned j=0;j<34;j++) pdu[j]=(uint8_t)((tb[j]<<4)|(tb[j+1]>>4));
    unsigned sn=(((unsigned)pdu[0]<<8)|pdu[1])>>3 & 4095;
    if (sn!=s->next) return ((sn-s->next)&4095)>2048 ? 0 : -2;
    unsigned he=pdu[1]&3;
    if (he>1) return -1;
    unsigned start=2,end=0;
    bool padding=false;
    if (he) {
        /* IP packets are at least 40 bytes. Only one can end in 32
         * bytes of PDU space. LI zero terminates the preceding PDU. */
        end=pdu[start++]>>1;
        if (pdu[2]&1) {
            if (pdu[start++]!=254) return -1;
            padding=true;
        }
        if (end>34-start || append_ip(s,pdu+start,end) ||
            s->length<40 || s->ip[3]!=s->length) return -1;
        int rc=deliver(s->ip,s->length);
        if (rc<0) return rc;
        s->length=0;
        start+=end;
    }
    if (!padding && append_ip(s,pdu+start,34-start)) return -1;
    s->next=(s->next+1)&4095;
    return he;
}
