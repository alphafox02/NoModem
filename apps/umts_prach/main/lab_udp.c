// SPDX-License-Identifier: AGPL-3.0-or-later
#include "sdkconfig.h"
#if CONFIG_UMTS_PUBLIC_LAB_SIM
#include "lab_udp.h"
#include "lab_echo.h"
#include <errno.h>
#include <string.h>
#include "esp_netif.h"
#include "lwip/dns.h"
#include "lwip/netif.h"
#include "lwip/pbuf.h"
#include "lwip/sockets.h"
#include "lwip/tcpip.h"
#include "lwip/tcp.h"
#include "lwip/ip4.h"

static struct netif bearer;
static ip4_addr_t local;
static bool attached,ready;
static uint8_t packet[LAB_IP_MAX],payload[LAB_UDP_MAX];
static struct lab_reassembly rx;
static unsigned length,ul_sn,dl_sn;
static int fd=-1;
static bool resolving,from_app;
static unsigned unread;
_Static_assert((int)LAB_REPLY_MAX==(int)LAB_UDP_MAX,"UDP receive capacity");
static ip_addr_t saved_server;
static unsigned response_length;
static int dns_result;

static int open_bearer(const uint8_t address[4]);

/* Only the tcpip thread touches the PCB, callbacks and staged output.
 * Copy one validated segment to the radio thread at each turn. */
const uint8_t lab_tcp_sizes[LAB_TCP_ROUNDS]={4,12,32,48,64,96};

struct tcp_plan {
    uint32_t token;
    unsigned rounds;
    bool http;
};

static struct {
    struct tcp_pcb *pcb;
    struct tcp_plan plan;
    uint8_t request[LAB_IP_MAX-40],expected[LAB_IP_MAX-40],out[LAB_IP_MAX];
    unsigned request_bytes,expected_bytes;
    unsigned bytes,received,stage;
    bool eof;
    int error;
} stream;
static bool tcp_active;
static struct lab_stream down;

static err_t tcp_capture(struct pbuf *p)
{
    uint8_t ip[LAB_IP_MAX];
    unsigned n=p->tot_len;
    if (n>sizeof ip || pbuf_copy_partial(p,ip,n,0)!=n ||
        !lab_tcp_ipv4(ip,n,(const uint8_t *)&local.addr,false)) return ERR_IF;
    unsigned flags=ip[33],size=n-20-4*(ip[32]>>4);
    bool syn=flags==2 && !size;
    bool data=stream.stage && stream.stage<=stream.plan.rounds &&
              (flags&~8u)==(stream.stage==stream.plan.rounds ? 0x11u : 0x10u) &&
              size==stream.request_bytes && !memcmp(ip+n-size,stream.request,size);
    bool ack=flags==0x10 && !size;
    if (!(syn || data || ack)) return ERR_IF;
    /* A separate ACK for data can be superseded by the ACK of FIN. */
    memcpy(stream.out,ip,n);
    stream.bytes=n;
    return ERR_OK;
}

static void tcp_failed(void *arg,err_t err)
{
    (void)arg;
    (void)err;
    stream.pcb=NULL;
    stream.error=-ECONNRESET;
}

/* This isolated endpoint has a fixed, bounded HTTP/1.1 representation.
 * Compare the exact status, headers and per-request response body across
 * arbitrary lwIP receive callbacks. No general HTTP parsing is implied. */
static void http_round(void)
{
    static const char get[]="GET /00000000 HTTP/1.1\r\nHost: 192.0.2.2:39033\r\n";
    static const char status[]="HTTP/1.1 200 OK\r\nContent-Type: text/plain\r\nContent-Length: 20\r\n";
    static const char close[]="Connection: close\r\n";
    static const char body[]="\r\nS31 online 00000000\n";
    _Static_assert(sizeof get-1+sizeof close-1+2<=sizeof stream.request,"GET fits");
    _Static_assert(sizeof status-1+sizeof close-1+sizeof body-1<=sizeof stream.expected,"reply fits");
    unsigned q=sizeof get-1,r=sizeof status-1;
    memcpy(stream.request,get,q);
    memcpy(stream.expected,status,r);
    if (stream.stage+1==stream.plan.rounds) {
        memcpy(stream.request+q,close,sizeof close-1);
        memcpy(stream.expected+r,close,sizeof close-1);
        q+=sizeof close-1;
        r+=sizeof close-1;
    }
    memcpy(stream.request+q,"\r\n",2);
    memcpy(stream.expected+r,body,sizeof body-1);
    stream.request_bytes=q+2;
    stream.expected_bytes=r+sizeof body-1;
    uint32_t token=stream.plan.token+stream.stage;
    for (unsigned i=0;i<8;i++) {
        uint8_t hex="0123456789abcdef"[(token>>(28-4*i))&15];
        stream.request[sizeof "GET /"-1+i]=hex;
        stream.expected[stream.expected_bytes-9+i]=hex;
    }
}

/* Only queue the next write after lwIP has delivered the previous
 * echo in full. The last write shares its segment with our FIN. */
static void queue_round(struct tcp_pcb *pcb)
{
    if (stream.stage>=stream.plan.rounds) { stream.error=-EPROTO; return; }
    if (stream.plan.http) http_round();
    else {
        if (stream.stage>=LAB_TCP_ROUNDS) { stream.error=-EPROTO; return; }
        unsigned n=lab_tcp_sizes[stream.stage];
        if (n>sizeof stream.expected) { stream.error=-EOVERFLOW; return; }
        stream.request_bytes=stream.expected_bytes=n;
        for (unsigned i=0;i<n;i++)
            stream.expected[i]=(uint8_t)((stream.plan.token>>(8*(i%4)))+73*(i/4)+31*stream.stage);
        memcpy(stream.request,stream.expected,n);
    }
    unsigned size=stream.request_bytes;
    /* One radio turn can stage one IP segment. A small advertised
     * window can make lwIP split even these short writes. */
    if (size>pcb->mss || size>pcb->snd_wnd_max/2 || size>pcb->snd_wnd) {
        stream.error=-EMSGSIZE;
        return;
    }
    stream.received=0;
    stream.stage++;
    if (tcp_write(pcb,stream.request,size,TCP_WRITE_FLAG_COPY)!=ERR_OK ||
        (stream.stage==stream.plan.rounds && tcp_shutdown(pcb,0,1)!=ERR_OK))
        stream.error=-EIO;
}

static err_t tcp_received(void *arg,struct tcp_pcb *pcb,struct pbuf *p,err_t err)
{
    (void)arg;
    if (!p) {
        stream.eof=true;
        if (stream.stage!=stream.plan.rounds || stream.received!=stream.expected_bytes ||
            err!=ERR_OK) stream.error=-EBADMSG;
        return ERR_OK;
    }
    uint8_t bytes[sizeof stream.expected];
    unsigned n=p->tot_len;
    if (err!=ERR_OK || !n || n>stream.expected_bytes-stream.received ||
        pbuf_copy_partial(p,bytes,n,0)!=n || memcmp(bytes,stream.expected+stream.received,n))
        stream.error=-EBADMSG;
    else stream.received+=n;
    tcp_recved(pcb,n);
    pbuf_free(p);
    if (!stream.error && stream.received==stream.expected_bytes && stream.stage<stream.plan.rounds)
        queue_round(pcb);
    return ERR_OK;
}

static err_t tcp_connected_lab(void *arg,struct tcp_pcb *pcb,err_t err)
{
    (void)arg;
    if (err!=ERR_OK) stream.error=-EIO;
    else queue_round(pcb);
    return ERR_OK;
}

static void start_tcp(void *arg)
{
    ip_addr_t remote;
    IP_ADDR4(&remote,192,0,2,2);
    memset(&stream,0,sizeof stream);
    stream.plan=*(const struct tcp_plan *)arg;
    tcp_active=true;
    stream.pcb=tcp_new_ip_type(IPADDR_TYPE_V4);
    if (!stream.pcb) { stream.error=-ENOMEM; return; }
    tcp_err(stream.pcb,tcp_failed);
    tcp_recv(stream.pcb,tcp_received);
    if (tcp_bind(stream.pcb,IP4_ADDR_ANY,39034)!=ERR_OK ||
        tcp_connect(stream.pcb,&remote,39033,tcp_connected_lab)!=ERR_OK) stream.error=-EIO;
}

static void stop_tcp(void)
{
    if (!tcp_active) return;
    if (stream.pcb) {
        tcp_err(stream.pcb,NULL);
        tcp_abort(stream.pcb);
        stream.pcb=NULL;
    }
    tcp_active=false;
}

struct tcp_turn {
    const uint8_t *ip;
    unsigned bytes;
    int result;
};

static void process_tcp(void *arg)
{
    struct tcp_turn *turn=arg;
    unsigned previous=stream.stage;
    if (turn->ip && !stream.error) {
        struct pbuf *p=pbuf_alloc(PBUF_RAW,turn->bytes,PBUF_RAM);
        if (!p) { turn->result=-ENOMEM; return; }
        if (pbuf_take(p,turn->ip,turn->bytes)!=ERR_OK) {
            pbuf_free(p);
            turn->result=-EIO;
            return;
        }
        /* Already in tcpip_callback_wait on the core thread. */
        ip4_input(p,&bearer);
    }
    if (stream.error) { turn->result=stream.error; return; }
    if (stream.eof && stream.pcb && stream.pcb->state==TIME_WAIT) {
        stream.pcb=NULL; /* TIME_WAIT belongs to lwIP. */
        stream.stage=stream.plan.rounds+1;
    }
    if (turn->ip && stream.stage==previous) { turn->result=0; return; }
    unsigned flags=stream.out[33];
    unsigned rounds=stream.plan.rounds;
    bool valid=stream.stage==0 ? flags==2 :
               stream.stage>rounds ? flags==0x10 :
               (flags&~8u)==(stream.stage==rounds ? 0x11u : 0x10u) &&
               stream.bytes==20+4u*(stream.out[32]>>4)+stream.request_bytes;
    if (!stream.bytes || !valid) {
        turn->result=-EPROTO;
        return;
    }
    length=stream.bytes;
    memcpy(packet,stream.out,length);
    stream.bytes=0;
    ready=true;
    turn->result=1;
}

static int open_tcp(const uint8_t address[4],uint32_t token,unsigned rounds,bool http)
{
    struct tcp_plan plan={token,rounds,http};
    int rc=open_bearer(address);
    if (rc) return rc;
    down=(struct lab_stream){0};
    struct tcp_turn turn={0};
    if (tcpip_callback_wait(start_tcp,&plan)!=ERR_OK ||
        tcpip_callback_wait(process_tcp,&turn)!=ERR_OK) return -EIO;
    return turn.result==1 ? 0 : turn.result;
}

int lab_tcp_open(const uint8_t address[4],uint32_t token)
{
    return open_tcp(address,token,1,false);
}

int lab_tcp_stream_open(const uint8_t address[4],uint32_t token)
{
    return open_tcp(address,token,LAB_TCP_ROUNDS,false);
}

int lab_http_open(const uint8_t address[4],uint32_t token)
{
    return open_tcp(address,token,LAB_HTTP_ROUNDS,true);
}

static bool progressed;
static int deliver_tcp(const uint8_t *ip,unsigned bytes)
{
    if (!lab_tcp_ipv4(ip,bytes,(const uint8_t *)&local.addr,true)) return -EBADMSG;
    struct tcp_turn turn={ip,bytes,0};
    if (tcpip_callback_wait(process_tcp,&turn)!=ERR_OK) return -EIO;
    if (turn.result==1) progressed=true;
    return turn.result;
}

int lab_tcp_input(const uint8_t tb[35])
{
    unsigned sent=lab_udp_blocks();
    progressed=false;
    int rc=lab_stream_input(&down,tb,deliver_tcp);
    if (rc<0) return rc;
    if (!progressed) return -ENODATA;
    ul_sn=(ul_sn+sent)&4095;
    return 0;
}

unsigned lab_tcp_next(void) { return down.next; }

/* The radio owns the frozen IP packet and AM counters. Check the live PCB
 * on its owner thread, including errors that arrived during the RX gap. */
static void check_pending(void *arg)
{
    *(bool *)arg=stream.plan.http && stream.pcb && !stream.error && !stream.eof &&
                 stream.stage && stream.stage<=stream.plan.rounds && !stream.received;
}

bool lab_http_pending(unsigned next_dl)
{
    bool pending=false;
    return ready && next_dl && next_dl==down.next && !down.length &&
           tcpip_callback_wait(check_pending,&pending)==ERR_OK && pending;
}


static err_t output(struct netif *iface,struct pbuf *p,const ip4_addr_t *next)
{
    (void)iface;
    (void)next;
    if (tcp_active) return tcp_capture(p);
    /* DNS can retry while the radio is busy. Keep the first query
     * immutable until the corresponding reply has been consumed. */
    if (resolving) {
        if (ready) return ERR_IF;
        if (p->tot_len>sizeof packet || pbuf_copy_partial(p,packet,p->tot_len,0)!=p->tot_len ||
            !lab_dns_query(packet,p->tot_len,(const uint8_t *)&local.addr)) return ERR_IF;
        length=p->tot_len;
        ready=true;
        return ERR_OK;
    }
    /* Only allow the single fixed lab tuple to reach the physical layer. */
    if (ready || p->tot_len!=length ||
        pbuf_copy_partial(p,packet,length,0)!=length ||
        !lab_udp_ipv4(packet,length,(const uint8_t *)&local.addr,payload,false)) return ERR_IF;
    ready=true;
    return ERR_OK;
}

static err_t init(struct netif *iface)
{
    iface->name[0]='u';
    iface->name[1]='m';
    iface->mtu=576;
    iface->flags=0;
    iface->output=output;
    return ERR_OK;
}

static void attach(void *unused)
{
    (void)unused;
    ip4_addr_t mask,gw;
    IP4_ADDR(&mask,255,255,255,255);
    ip4_addr_set_zero(&gw);
    if (!netif_add(&bearer,&local,&mask,&gw,NULL,init,tcpip_input)) return;
    netif_set_default(&bearer);
    netif_set_link_up(&bearer);
    netif_set_up(&bearer);
    attached=true;
}

static void resolved(const char *name,const ip_addr_t *answer,void *arg)
{
    (void)arg;
    dns_result=name && !strcmp(name,"s31.test") && answer &&
               ip4_addr_get_u32(ip_2_ip4(answer))==htonl(0xc0000202u) ? 0 : -EBADMSG;
}

static void start_dns(void *unused)
{
    (void)unused;
    ip_addr_t server,cached;
    IP_ADDR4(&server,192,0,2,2);
    saved_server=*dns_getserver(0);
    dns_setserver(0,&server);
    resolving=true;
    dns_result=-EINPROGRESS;
    /* Require an actual outbound lwIP query, never a cached answer. */
    if (dns_gethostbyname("s31.test",&cached,resolved,NULL)!=ERR_INPROGRESS || !ready)
        dns_result=-EIO;
}

static void read_result(void *arg)
{
    *(int *)arg=dns_result;
}

static void detach(void *unused)
{
    (void)unused;
    stop_tcp();
    if (resolving) {
        /* This single-use firmware owns the entire lwIP instance. */
        if (dns_result!=0) dns_clear_cache();
        dns_setserver(0,&saved_server);
        resolving=false;
    }
    netif_set_down(&bearer);
    netif_set_link_down(&bearer);
    netif_remove(&bearer);
    attached=false;
}

bool lab_udp_close(void)
{
    bool closed=fd<0 || lwip_close(fd)==0;
    fd=-1;
    if (attached) tcpip_callback_wait(detach,NULL);
    ready=from_app=false;
    unread=response_length=length=0;
    memset(&rx,0,sizeof rx);
    memset(payload,0,sizeof payload);
    memset(packet,0,sizeof packet);
    return closed && !attached;
}

static int open_bearer(const uint8_t address[4])
{
    if (fd>=0 || attached) return -EBUSY;
    memcpy(&local.addr,address,4);
    if (esp_netif_init()!=ESP_OK || tcpip_callback_wait(attach,NULL)!=ERR_OK || !attached)
        return -ENETDOWN;
    ul_sn=dl_sn=0;
    return 0;
}

int lab_dns_open(const uint8_t address[4])
{
    int rc=open_bearer(address);
    if (rc) return rc;
    rx.seen=0;
    response_length=length=0;
    if (tcpip_callback_wait(start_dns,NULL)!=ERR_OK) return -EIO;
    return ready ? 0 : -ENODATA;
}

unsigned lab_dns_bytes(bool reply) { return reply ? response_length : length; }

int lab_udp_open(const uint8_t address[4],uint16_t token)
{
    int rc=open_bearer(address);
    if (rc) return rc;
    fd=lwip_socket(AF_INET,SOCK_DGRAM,IPPROTO_UDP);
    if (fd<0) return -errno;
    struct timeval tv={.tv_sec=1};
    if (lwip_setsockopt(fd,SOL_SOCKET,SO_RCVTIMEO,&tv,sizeof tv)<0) return -errno;
    struct sockaddr_in addr={.sin_family=AF_INET,.sin_port=htons(39032),.sin_addr.s_addr=local.addr};
    if (lwip_bind(fd,(struct sockaddr *)&addr,sizeof addr)<0) return -errno;
    payload[0]=(uint8_t)(token>>8);
    payload[1]=(uint8_t)token;
    for (unsigned i=2;i<sizeof payload;i++) payload[i]=(uint8_t)(i*73+token);
    return 0;
}

static int send_payload(unsigned bytes)
{
    struct sockaddr_in addr={.sin_family=AF_INET,.sin_port=htons(39031),
                             .sin_addr.s_addr=htonl(LAB_UDP_PEER_IPV4)};
    length=bytes+28;
    rx.seen=0;
    response_length=0;
    int n=lwip_sendto(fd,payload,bytes,0,(struct sockaddr *)&addr,sizeof addr);
    if (n<0) return -errno;
    return (unsigned)n==bytes && ready ? 0 : -EIO;
}

int lab_udp_send(unsigned bytes)
{
    if (fd<0 || ready || from_app || bytes<2 || bytes>LAB_UDP_MAX) return -EINVAL;
    payload[0]^=(uint8_t)bytes;
    return send_payload(bytes);
}

int lab_udp_submit(const uint8_t *data,unsigned bytes)
{
    if (fd<0) return -ENOTCONN;
    if (!data || !bytes) return -EINVAL;
    if (bytes>LAB_SENSOR_MAX) return -EMSGSIZE;
    if (ready || unread) return -EBUSY;
    memcpy(payload,data,bytes);
    from_app=true;
    return send_payload(bytes);
}

/* No second socket send. Regenerate the same AM blocks only if no
 * response segment has been accepted and neither cursor advanced. */
bool lab_udp_pending(unsigned next_dl)
{
    return fd>=0 && from_app && ready && !unread && !rx.seen &&
           !response_length && next_dl==dl_sn;
}

int lab_udp_read(uint8_t *data,unsigned capacity)
{
    if (!data) return -EINVAL;
    if (!unread) return -EAGAIN;
    if (capacity<unread) return -EMSGSIZE;
    unsigned n=unread;
    memcpy(data,payload,n);
    unread=0;
    return (int)n;
}

unsigned lab_udp_blocks(void) { return length/45+1; }
unsigned lab_udp_ack(void) { return dl_sn; }

int lab_udp_packet(unsigned index,uint8_t tb[48])
{
    return ready && lab_udp_segment(packet,length,ul_sn,index,tb) ? 0 : -ENODATA;
}

int lab_udp_input(const uint8_t tb[35])
{
    if (!ready) return -ENODATA;
    int complete=(resolving || from_app) ? lab_ip_collect(&rx,&response_length,dl_sn,tb) :
                             lab_udp_collect(&rx,length,dl_sn,tb);
    if (!complete) return -ENODATA;
    if (complete<0) return -EBADMSG;
    const uint8_t *address=(const uint8_t *)&local.addr;
    unsigned bytes=(resolving || from_app) ? response_length : length;
    if (resolving) {
        if (!lab_dns_reply(rx.ip,bytes,address,packet)) return -EBADMSG;
    } else if (from_app) {
        if (!lab_udp_from_peer(rx.ip,bytes,address)) return -EBADMSG;
    } else if (!lab_udp_ipv4(rx.ip,bytes,address,payload,true)) return -EBADMSG;
    struct pbuf *p=pbuf_alloc(PBUF_RAW,bytes,PBUF_RAM);
    if (!p) return -ENOMEM;
    if (pbuf_take(p,rx.ip,bytes)!=ERR_OK || bearer.input(p,&bearer)!=ERR_OK) {
        pbuf_free(p);
        return -EIO;
    }
    if (resolving) {
        /* tcpip_input and this callback share the FIFO. Observe the
         * resolver result on its owner thread after input processing. */
        int result=-EIO;
        if (tcpip_callback_wait(read_result,&result)!=ERR_OK) return -EIO;
        if (!result) dl_sn=bytes/32+1;
        return result;
    }
    struct sockaddr_in from={0};
    socklen_t len=sizeof from;
    uint8_t data[LAB_UDP_MAX+1];
    int n=lwip_recvfrom(fd,data,sizeof data,0,(struct sockaddr *)&from,&len);
    if (n<0) return -errno;
    if ((unsigned)n!=bytes-28 || memcmp(data,rx.ip+28,n) || from.sin_family!=AF_INET ||
        from.sin_addr.s_addr!=htonl(LAB_UDP_PEER_IPV4) || from.sin_port!=htons(39031)) return -EBADMSG;
    /* Credit both directions only after delivery to the same socket. */
    ul_sn=(ul_sn+lab_udp_blocks())&4095;
    dl_sn=(dl_sn+bytes/32+1)&4095;
    if (from_app) {
        memcpy(payload,data,n);
        unread=(unsigned)n;
    }
    ready=false;
    return 0;
}
#endif
