/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Conducted lab only. Receive on boot. Only the opt-in wired image accepts a packet trigger. */
#include "esp_attr.h"
#include "esp_system.h"
#include "driver/uart.h"
#include "soc/uart_pins.h"
#include <inttypes.h>
#include <stdlib.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_sdr/esp_sdr_tx.h"
#include "esp_sdr/esp_sdr_rx.h"
#include "sdr_os.h"
#include "umts/prach.h"
#include "umts/aich.h"
#include "umts/dpcch.h"
#include "umts/dch_rx.h"
#include "esp_heap_caps.h"
#include "umts/ccch.h"
#include "umts/fach.h"
#if CONFIG_UMTS_PUBLIC_LAB_SIM
#include "umts/lab_sim.h"
#include "umts/lab_security.h"
#include "lab_echo.h"
#include "lab_udp.h"
#ifdef UMTS_WIRED_RELAY
#include "lab_wired.h"
#if CONFIG_UMTS_WIRED_AUTONOMOUS
#include <errno.h>
#include <math.h>
#include "umts/acquire.h"
#endif
#endif
#endif
#include "umts/rach_message.h"
#include "lab_shell.h"

#define P sdr_console_printf
enum { DL=2680, UL=2560, AMP=80, PSC=469, SIG=13, CODE=0 };
/* Keep the original stand-alone preamble at AMP. These lower digital
 * levels apply only to the paired preamble and CCCH lab request. */
enum { REQUEST_PREAMBLE_AMP=10, REQUEST_MESSAGE_AMP=12 };
#define REQUEST_PREAMBLE_HASH 0x7e22c69eu
#define REQUEST_SLICES_HASH   0x577fb4bcu
_Static_assert(RACH_SLICES==8 && RACH_SLICE_MAX==15200, "update timing and guard layout");
static struct prach_chip chips[PRACH_CHIPS];
static bool fired;
/* UART0 on the separate bridge survives loss of USB-JTAG. A retained
 * marker also helps diagnose soft resets when no UART is attached. */
static RTC_NOINIT_ATTR volatile uint32_t progress;
static void mark(unsigned step)
{
	progress=0x50520000u | step;
	uint8_t data[]={'P','R', (uint8_t)('0'+step),'\r','\n'};
	(void)uart_tx_chars(UART_NUM_0,(const char *)data,sizeof(data));
}
/* Direct FIFO write. Never wait for the serial port while the radio is locked. */
static bool measuring;
static uint32_t stages[10];
void s31_tx_setup_trace(char stage)
{
	if (measuring && stage>='A' && stage<='J') {
		stages[stage-'A']=sdr_cycles32();
		return;
	}
	(void)uart_tx_chars(UART_NUM_0,&stage,1);
}
static uint64_t last_rx;

static void emit_iq(const struct esp_sdr_rx_span *result)
{
	const struct esp_sdr_rx_span span=*result;
	P("IQ %" PRIu64 " %u %u\n",span.t0+sdr_us_to_cycles(15)/2,(unsigned)span.count,(unsigned)SDR_CYCLES_PER_US);
	static const char digits[]="0123456789abcdef";
	uint32_t hash=0;
	for (unsigned b=0; b<span.segs; b++) {
		const uint32_t *src=span.seg[b].words;
		for (unsigned j=0; j<span.seg[b].count; ) {
			char line[513];
			unsigned k=0;
			for (; j<span.seg[b].count && k<512; ++j) {
				uint8_t i=esp_sdr_rx_i(src[j])>>2, q=esp_sdr_rx_q(src[j])>>2;
				hash=(hash*131u+i)*131u+q;
				line[k++]=digits[i>>4]; line[k++]=digits[i&15];
				line[k++]=digits[q>>4]; line[k++]=digits[q&15];
			}
			line[k++]='\n';
			if (sdr_console_write(line,k)) return;
		}
	}
	P("END %08x\n",(unsigned)hash);
}

static void capture(void)
{
	struct esp_sdr_rx_span span;
	int rc = esp_sdr_rx_capture_span_at(ESP_SDR_RATE_16MSPS,46080,0,5000,NULL,NULL,&span);
	if (rc) { P("RXERR %d\n",rc); return; }
	last_rx = span.t0 + sdr_us_to_cycles(15)/2;
	emit_iq(&span);
}

/* The cell queues Setup on two FACH frames after receiving the request.
 * Use the existing timed capture API and keep DMA/ring ownership unchanged.
 * Calls may start late, so preserve measured times including each gap. */
enum { FACH_PAGES=152 };
enum uplink_step { REQUEST, COMPLETE, PACKET_FIRST, PACKET_LAST, PUBLIC_REPLY, SECURITY_COMPLETE, ATTACH_COMPLETE, PDP_REQUEST };
static const char *const step_label[]={"REQUEST","COMPLETE","PACKET0","PACKET1","PUBLIC_REPLY","SECURITY_COMPLETE","ATTACH_COMPLETE","PDP_REQUEST"};
static enum uplink_step step;
static int packet_hint;
static bool allow_complete,setup_valid,allow_packet,played;
#if CONFIG_UMTS_PUBLIC_LAB_SIM
static int access_ppb;
static bool allow_public,reply_ready,allow_security,security_ready,allow_attach,attach_ready,allow_pdp,pdp_ready,allow_dch,allow_train,allow_data,allow_echo,allow_series,allow_udp,allow_segments,allow_dns,allow_tcp,allow_stream,allow_http,allow_release,allow_relay;
static uint8_t attach_tb[RACH_TB_BYTES];
static struct umts_lab_security security;
static struct umts_lab_transfer public_reply;
static bool public_arm(const char *name) { return !strcmp(name,"arm-public-sim") || !strcmp(name,"arm-security") || !strcmp(name,"arm-attach") || !strcmp(name,"arm-pdp") || !strcmp(name,"arm-dch") || !strcmp(name,"arm-train") || !strcmp(name,"arm-data") || !strcmp(name,"arm-echo") || !strcmp(name,"arm-series") || !strcmp(name,"arm-udp") || !strcmp(name,"arm-segments") || !strcmp(name,"arm-dns") || !strcmp(name,"arm-tcp") || !strcmp(name,"arm-stream") || !strcmp(name,"arm-http") || !strcmp(name,"arm-release") || !strcmp(name,"arm-relay"); }
#else
static const bool allow_public=false,allow_security=false,allow_attach=false,allow_pdp=false;
static bool public_arm(const char *name) { (void)name; return false; }
#endif
static struct fach_setup received_setup;
static struct fach_work *decoder;
static struct fach_page pages[FACH_PAGES];
static uint32_t *fach;
static uint64_t fach_t0[FACH_PAGES];
static unsigned fach_pages;
static uint32_t checksum_bytes(const uint8_t *data,unsigned n)
{
	uint32_t hash=0;
	for (unsigned i=0;i<n;i++) hash=hash*131+data[i];
	return hash;
}
static int capture_until(uint64_t at,unsigned limit)
{
	if (limit>FACH_PAGES || limit<fach_pages) return -EINVAL;
	int rc=0;
	for (unsigned i=fach_pages;i<limit;i++,at+=sdr_us_to_cycles(1000)) {
		struct esp_sdr_rx_burst burst;
		rc=esp_sdr_rx_capture_into_at(ESP_SDR_RATE_16MSPS,FACH_WORDS,
			fach+i*FACH_WORDS,&burst,at,5000,&fach_t0[i]);
		if (rc) break;
		pages[i].words=fach+i*FACH_WORDS;
		pages[i].first=(unsigned)((fach_t0[i]-fach_t0[0]+SDR_CYCLES_PER_US/32)/(SDR_CYCLES_PER_US/16));
		fach_pages++;
	}
	return rc;
}

static int capture_pages(uint64_t at,unsigned limit)
{
	fach_pages=0;
	return capture_until(at,limit);
}

#if CONFIG_UMTS_PUBLIC_LAB_SIM
static uint8_t release_tb[48];
extern int s31_prach_restart_rx(void);

/* On this fixture good I/Q is near 4 counts RMS per axis. Several
 * excursions past 63 in a short capture accompanied poor CPICH lock.
 * Probe only the scratch bank and leave at least 3 ms for scheduling.
 * The real decode still uses the unmodified radio samples. */
static int relay_check_rx(uint64_t deadline)
{
	enum { N=2048 };
#if CONFIG_UMTS_WIRED_AUTONOMOUS
	/* Four noisy starts in a row can lose the entire Setup on reattach.
	 * Bound the extra warm starts by both count and the capture deadline. */
	const unsigned attempts=12;
#else
	const unsigned attempts=4;
#endif
	size_t room;
	uint32_t *scratch=esp_sdr_rx_capture_scratch(&room);
	if (!scratch || room<N) return -ENOMEM;
	for (unsigned i=0;i<attempts;i++) {
		if (sdr_cycles64()+sdr_us_to_cycles(3000)>=deadline) break;
		struct esp_sdr_rx_burst burst;
		int rc=esp_sdr_rx_capture_into_at(ESP_SDR_RATE_16MSPS,N,scratch,&burst,0,0,NULL);
		if (rc) return rc;
		unsigned spikes=0;
		for (unsigned j=0;j<N;j++) {
			int a=(int8_t)(scratch[j]>>12),b=(int8_t)(scratch[j]>>2);
			if (abs(a)>63 || abs(b)>63) spikes++;
		}
		P("RELAY_RX attempt=%u spikes=%u\n",i+1,spikes);
		if (spikes<4 || i+1==attempts) break;
		if (sdr_cycles64()+sdr_us_to_cycles(4000)>=deadline) break;
		rc=s31_prach_restart_rx();
		if (rc) return rc;
	}
	return 0;
}

static int receive_dch(uint64_t *origin,unsigned dl_code,struct lab_echo *echo,bool reply,bool release)
{
	/* Reuse the capture on the assigned code for both SRB3 and RB5. */
	/* The peer schedules the first response ten frames after the data
	 * frame. Begin in the preceding complete frame with the RX settled.
	 * *origin is now the CPICH boundary of the transmit sequence. */
	uint64_t start=*origin+sdr_us_to_cycles(122500);
	if (allow_relay) {
		int check=relay_check_rx(start);
		if (check) return check;
	}
	while (sdr_cycles64()+sdr_us_to_cycles(4000)<start) vTaskDelay(1);
	/* The SYN-ACK is complete by frame three on this peer. Shorten
	 * just this capture so even a two-block GET beats its SYN retry. */
	unsigned limit=allow_http && reply && !echo->sn ? 72 : FACH_PAGES;
	int rc=capture_pages(start,limit);
	if (rc || fach_pages!=limit) {
		P("DCH_RX capture=%d pages=%u\n",rc,fach_pages);
		return rc ? rc : -EIO;
	}
	const uint64_t period=sdr_us_to_cycles(10000);
	uint64_t elapsed=fach_t0[0]+sdr_us_to_cycles(15)/2 - *origin;
	unsigned nominal=((period-elapsed%period)%period)/(SDR_CYCLES_PER_US/16);
	struct fach_dch_frame *frames=heap_caps_calloc(16,sizeof(*frames),MALLOC_CAP_SPIRAM|MALLOC_CAP_8BIT);
	struct dch_decoder *work=heap_caps_malloc(sizeof(*work),MALLOC_CAP_SPIRAM|MALLOC_CAP_8BIT);
	if (!frames || !work) {
		heap_caps_free(frames);
		heap_caps_free(work);
		P("DCH_RX allocation failed\n");
		return -ENOMEM;
	}
	int count=fach_dch_demod(pages,fach_pages,nominal,decoder,dl_code,frames,16);
	if (count>0) {
		P("DCH_TIMING start_us=%u nominal=%u actual=%u idle=%u\n",
		  (unsigned)(elapsed/SDR_CYCLES_PER_US),nominal,frames[0].first,frames[0].tfci0);
	}
	for (int i=0;i<count && i<4;i++)
		P("DCH_LOCK frame=%d shift=%d cpich=%u tf1=%u tf0=%u\n",i,
		  (int)frames[i].first-(int)nominal-160000*i,frames[i].pilot_permille,frames[i].tfci1,frames[i].tfci0);
	#ifdef UMTS_WIRED_RELAY
	/* With a lost final UL segment the peer can stay idle instead of
	 * sending STATUS. Require an entire locked window, not just no CRC. */
	if (reply && allow_relay && count >= 12) {
		echo->idle_window=true;
		for (int i=0;i<count;i++) {
			if (frames[i].tfci0<100 || frames[i].tfci1>=70 ||
			    frames[i].pilot_permille<100) {
				echo->idle_window=false;
				break;
			}
		}
	}
#endif
	if (count>0) *origin=fach_t0[0]+(uint64_t)frames[count-1].first*(SDR_CYCLES_PER_US/16);
	uint8_t am[2][34]={{0}};
	unsigned seen=0,passed=0,candidates=0,peak=0;
	int result=-ENODATA;
	for (int i=0;i<count;i++) {
		struct fach_dch_frame *f=&frames[i];
		if (f->tfci1>peak) peak=f->tfci1;
		if (f->tfci1<70 || f->tfci1<=f->tfci0) continue;
		candidates++;
		uint8_t tb[35];
		int valid=dch_decode(work,f->soft,tb);
		if (valid==1) passed++;
		P("DCH_BLOCK frame=%d tf1=%u tf0=%u crc=%d rb=%d\n",i,f->tfci1,f->tfci0,valid,
		  valid==1 ? (tb[0]>>4)+1 : -1);
		if (valid!=1) continue;
		if (release) {
			if (tb[0]>>4!=1 || !(tb[0]&8)) continue;
			result=umts_lab_release_response(&security,tb,release_tb);
			P("RRC_RELEASE command=%d\n",result);
			break;
		}
		if (reply) {
			if (allow_udp) {
				if ((allow_http && tb[0]>>4==4 && !(tb[0]&8)) ||
				    (allow_relay && tb[0]==0x40)) echo->rb5_status=true;
				if (allow_tcp && tb[0]>>4==4 && (tb[0]&8))
					P("TCP_RB5 sn=%u expected=%u\n",((tb[0]&7)<<9)|(tb[1]<<1)|(tb[2]>>7),lab_tcp_next());
				result=allow_tcp ? lab_tcp_input(tb) : lab_udp_input(tb);
				if (result!=-ENODATA) break;
			} else if (lab_echo_reply(echo,tb)) { result=0; break; }
			continue;
		}
		if (tb[0]>>4!=2) continue;
		unsigned header=((tb[0]&15)<<12)|(tb[1]<<4)|(tb[2]>>4);
		unsigned sn=(header>>3)&4095;
		if (!(header&0x8000) || sn>1) continue;
		for (unsigned j=0;j<34;j++) am[sn][j]=(uint8_t)((tb[j]<<4)|(tb[j+1]>>4));
		seen|=1u<<sn;
		if (seen==3) {
			result=umts_lab_pdp_accept(&security,am[0],am[1],echo->local);
			if (!result) break;
		}
	}
	P("DCH_RX frames=%d candidates=%u peak=%u crc=%u srb3_mask=%u result=%d\n",
	  count,candidates,peak,passed,seen,result);
	if (result && !candidates) {
		struct fach_pilots check={0};
		if (!fach_dch_pilots(pages,fach_pages,nominal,decoder,dl_code,0,&check))
			P("DCH_RELOCK matched=%u control=%u compared=%u\n",
			  check.matched,check.control_matched,check.compared);
	}
	if (release) P("RRC_RELEASE verified=%d\n",!result);
	else if (reply && allow_tcp) P("TCP_RX next=%u result=%d\n",lab_tcp_next(),result);
	else if (reply && allow_dns) P("DNS_REPLY bytes=%u result=%d\n",lab_dns_bytes(true),result);
	else if (reply && allow_udp) P("UDP_RECV matched=%d result=%d\n",!result,result);
	else if (reply) P("ICMP_ECHO matched=%d result=%d\n",!result,result);
	else if (!result) P("PDP_ACCEPT verified=1 ipv4=%u.%u.%u.%u\n",
	                  echo->local[0],echo->local[1],echo->local[2],echo->local[3]);
	heap_caps_free(work);
	heap_caps_free(frames);
	return result;
}

/* Keep the source of each copy cache-line aligned. Both slot lengths are
 * prefixes of the same slot waveform, also when the length alternates across
 * a frame boundary. The original two-slot probe uses one contiguous block. */
static int render_dch_windows(const struct prach_chip *frame,uint32_t *out,bool train)
{
	if (!out) return -ENOMEM;
	const unsigned count=train ? DCH_LONG_WORDS : 21333;
	const unsigned slots=train ? 15 : 1;
	for (unsigned slot=0;slot<slots;slot++) {
		unsigned first=(32000*slot+1)/3;
		if (dpcch_render(frame,REQUEST_MESSAGE_AMP,first,out+slot*count,count)!=(int)count)
			return -EINVAL;
	}
	return 0;
}

/* Per-probe waveforms, valid only for the current scrambling code.
 * Prepare ACK(2) before the SYN so the handshake can beat the peer's
 * first retransmit. Select it only after two downlink PDUs arrive. */
static uint32_t *tcp_idle,*tcp_ack2;

enum dch_payload { BEARER_COMPLETE, ECHO_PACKET, TCP_ACK, FINAL_STATUS, RELEASE_REQUEST, RELEASE_COMPLETE };

#if CONFIG_UMTS_WIRED_AUTONOMOUS
/* A long burst leaves less time to refill the following short slot.
 * Warm the next PSRAM prefix while the current long slot still has slack.
 * Poll between small groups of cache lines. No samples or deadlines change. */
static inline void warm_short_slot(const uint32_t *next,uint32_t target)
{
	enum { words=1792, group=128, line=CONFIG_CACHE_L1_DCACHE_LINE_SIZE/sizeof(uint32_t) };
	_Static_assert((unsigned)words<=DCH_WIRED_SHORT_WORDS && words%group==0,"prefetch extends past short slot");
	const volatile uint32_t *p=next;
	for (unsigned k=0;k<words;k+=group) {
		if ((int32_t)(target-sdr_cycles32())<(int32_t)sdr_us_to_cycles(55)) break;
		for (unsigned j=0;j<group;j+=line) (void)p[k+j];
	}
}
#endif

static int exchange_dch(const struct umts_lab_dch *d,uint64_t *origin,struct lab_echo *echo,enum dch_payload payload)
{
	const bool ping=payload==ECHO_PACKET || payload==TCP_ACK;
	const bool ack_srb3=ping && (allow_series || allow_udp) && !echo->sn;
	const bool ack_rb5=ping && (allow_segments || allow_tcp || allow_relay) && echo->sn;
	const unsigned blocks=ping && allow_udp ? lab_udp_blocks() : 1;
	if (!blocks || blocks>LAB_UL_BLOCKS) return -EINVAL;
	/* The 250 MHz wired image can copy 672 additional samples into
	 * the short slot. Leave the control pilot and long slot unchanged. */
#ifdef UMTS_WIRED_RELAY
	const unsigned short_words=DCH_WIRED_SHORT_WORDS;
#else
	const unsigned short_words=DCH_SHORT_WORDS;
#endif
	const unsigned stride=allow_train ? DCH_LONG_WORDS : 21333;
	const unsigned words=allow_train ? 15*stride : stride;
	/* In echo mode listen 30 ms earlier to cover the initial SRB3 pair
	 * and the single packet reply, both scheduled shortly after frame 4. */
	/* After a receive gap the peer may need several pilot frames to
	 * reacquire. Keep the SYN exchange short and preserve frame parity,
	 * block order and the receive window relative to the payload. */
	const bool repeat=allow_http || allow_relay;
	const unsigned lead_frames=ping && ((allow_http && echo->sn>2) || (allow_relay && echo->sn)) ? 6 : 0;
	/* Repeat the same AM PDU before advancing SN in this bounded test.
	 * Each copy uses a long-slot-first frame. Align RX to the earliest
	 * possible final PDU, including the preceding copies. */
	const unsigned copies=repeat ? 2 : 1;
	const unsigned extra=2*(blocks-1)*(copies-1);
	const unsigned frames=lead_frames+(repeat ? (blocks==1 ? 9 : 3+4*blocks) :
	                                allow_echo ? (blocks==4 ? 11 : 9) : 12);
	const unsigned windows=allow_train ? 15*frames : 1;
	unsigned completed=0,max_copy_us=0;
	int min_lead_us=INT32_MAX;
	struct prach_chip *frame=heap_caps_malloc(DPCCH_CHIPS*sizeof *frame,MALLOC_CAP_SPIRAM|MALLOC_CAP_8BIT);
	bool reuse_idle=allow_tcp && ping && tcp_idle;
	uint32_t *wave=reuse_idle ? tcp_idle : heap_caps_aligned_alloc(128,words*sizeof *wave,MALLOC_CAP_SPIRAM|MALLOC_CAP_8BIT);
	uint32_t *data[LAB_UL_BLOCKS]={0};
	bool reuse_ack=allow_tcp && ack_rb5 && echo->sn==2 && tcp_ack2;
	uint32_t *ack=reuse_ack ? tcp_ack2 : (ack_srb3 || ack_rb5) ? heap_caps_aligned_alloc(128,words*sizeof *ack,MALLOC_CAP_SPIRAM|MALLOC_CAP_8BIT) : NULL;
	uint8_t control[15];
	for (unsigned j=0;j<15;j++) control[j]=j%2 ? 0 : 3;
	int rc=frame && wave ? 0 : -ENOMEM;
	if (!rc && !reuse_idle) {
		rc=dpcch_chips(d->ul_scrambling,control,frame,DPCCH_CHIPS);
		if (!rc) rc=render_dch_windows(frame,wave,allow_train);
		if (!rc && allow_tcp && ping) tcp_idle=wave;
	}
	if (!rc && allow_data) {
		uint8_t tb[48];
		for (unsigned i=0;!rc && i<blocks;i++) {
			data[i]=heap_caps_aligned_alloc(128,words*sizeof *data[i],MALLOC_CAP_SPIRAM|MALLOC_CAP_8BIT);
			if (!data[i]) rc=-ENOMEM;
			else if (ping && allow_udp) rc=lab_udp_packet(i,tb);
			else if (ping) lab_echo_request(echo,tb);
			else if (payload==RELEASE_REQUEST) rc=umts_lab_release_request(&security,tb);
			else if (payload==RELEASE_COMPLETE) memcpy(tb,release_tb,sizeof tb);
			else if (payload==FINAL_STATUS) lab_echo_status(false,echo->sn,tb);
			else rc=umts_lab_bearer_complete(&security,d->transaction,tb);
			if (!rc) rc=dpdch_chips(d->ul_scrambling,tb,frame,DPCCH_CHIPS);
			if (!rc) rc=render_dch_windows(frame,data[i],true);
		}
		/* The first request ACKs both protected PDP segments on SRB3.
		 * Later requests ACK all verified RB5 segments of the last reply. */
		if (!rc && allow_tcp && ack_srb3) {
			tcp_ack2=heap_caps_aligned_alloc(128,words*sizeof *tcp_ack2,MALLOC_CAP_SPIRAM|MALLOC_CAP_8BIT);
			lab_echo_status(false,2,tb);
			rc=tcp_ack2 ? dpdch_chips(d->ul_scrambling,tb,frame,DPCCH_CHIPS) : -ENOMEM;
			if (!rc) rc=render_dch_windows(frame,tcp_ack2,true);
		}
		if (!rc && !reuse_ack && (ack_srb3 || ack_rb5)) {
			lab_echo_status(ack_srb3,ack_srb3 ? 2 : echo->sn,tb);
			rc=dpdch_chips(d->ul_scrambling,tb,frame,DPCCH_CHIPS);
			if (!rc) rc=render_dch_windows(frame,ack,true);
		}
		memset(tb,0,sizeof tb);
	}
	heap_caps_free(frame);
#if CONFIG_UMTS_WIRED_AUTONOMOUS
	/* A refill can have only 35 us to spare. Keep the radio worker above
	 * the unpinned Ethernet RX task (priority 15) during the slot train.
	 * Leave IRQs and the scheduler running between playback windows. */
	const UBaseType_t saved_priority=uxTaskPriorityGet(NULL);
	const bool boost=!rc && saved_priority<16;
	if (boost) vTaskPrioritySet(NULL,16);
#endif
	if (rc) P("DCH_TX prepare=%d\n",rc);
	else rc=esp_sdr_tx_loop_begin_on(ESP_SDR_RATE_16MSPS,UL);
	int rx=-1;
	if (!rc) {
		size_t capacity=0;
		uint32_t *dst=esp_sdr_s31_tx_window(&capacity);
		if (!dst || capacity<stride) rc=-ENOSPC;
		else {
			memcpy(dst,wave,stride*sizeof *wave);
			const uint64_t period=sdr_us_to_cycles(10000);
			uint64_t offset=((uint64_t)(d->offset_chips+1024)*SDR_CYCLES_PER_US*25)/96;
			uint64_t at=*origin+offset;
			uint64_t future=sdr_cycles64()+sdr_us_to_cycles(1000);
			if (at<future) at+=((future-at+period-1)/period)*period;
			*origin=at-offset+(lead_frames+extra)*period;
			for (unsigned n=0;n<windows;n++) {
				unsigned slot=n%15,fn=n/15;
				unsigned first=(32000*slot+1)/3;
				unsigned count=n%2 ? short_words : stride;
				const uint32_t *source=wave;
				if (n) {
					uint32_t begin=sdr_cycles32();
					/* Fifteen slots per frame reverses the refill pattern on
					 * odd frames. Send every coded block long-slot first. */
					if (allow_data && !(fn&1) && fn>=lead_frames+4) {
						unsigned index=(fn-lead_frames-4)/(2*copies);
						if (index<blocks) source=data[index];
					}
					if (ack && fn==lead_frames+((ack_rb5 || allow_dns || allow_tcp || allow_relay) ? 2 : 6)) source=ack;
					memcpy(dst,source+slot*stride,count*sizeof *dst);
					unsigned us=(sdr_cycles32()-begin)/SDR_CYCLES_PER_US;
					if (us>max_copy_us) max_copy_us=us;
				}
				uint32_t target=(uint32_t)(at+fn*period+first*(SDR_CYCLES_PER_US/16));
#if CONFIG_UMTS_WIRED_AUTONOMOUS
				if (!(n&1) && n+1<windows) {
					/* Slot 14 of an even frame is followed by slot 0 of
					 * an odd frame. All data and ACK frames are even. */
					const uint32_t *next=slot==14 ? wave : source+(slot+1)*stride;
					warm_short_slot(next,target);
				}
#endif
				int lead=(int32_t)(target-sdr_cycles32())/(int)SDR_CYCLES_PER_US;
				if (lead<min_lead_us) min_lead_us=lead;
				rc=esp_sdr_s31_tx_fire_window(count,target);
				if (rc) break;
				completed++;
			}
		}
		rx=esp_sdr_tx_loop_end_on(DL);
	}
#if CONFIG_UMTS_WIRED_AUTONOMOUS
	if (boost) vTaskPrioritySet(NULL,saved_priority);
#endif
	if (!reuse_ack) heap_caps_free(ack);
	for (unsigned i=0;i<blocks;i++) heap_caps_free(data[i]);
	if (wave!=tcp_idle) heap_caps_free(wave);
	int result=rc ? rc : rx;
	if (!result && allow_data && payload!=FINAL_STATUS && payload!=TCP_ACK && payload!=RELEASE_COMPLETE && !d->offset_chips)
		result=receive_dch(origin,d->dl_code,echo,ping,payload==RELEASE_REQUEST);
	if (allow_train)
		P("DCH_TRAIN rc=%d rx=%d windows=%u planned=%u min_lead_us=%d max_copy_us=%u data=%d\n",
		  rc,rx,completed,windows,min_lead_us,max_copy_us,allow_data);
	else P("DCH_TX rc=%d rx=%d slots=2 words=%u\n",rc,rx,words);
	return result;
}

#ifndef UMTS_WIRED_RELAY
/* Interactive isolated relay. The radio Task polls USB only between radio
 * turns. Each R<turn><hex> request needs an explicit host write. An empty
 * request ends the session. Never reuse a previous turn on timeout. */
static int relay_read(unsigned turn,uint8_t *data)
{
	P("RELAY_WAIT %u\n",turn);
	sdr_console_sync();
	const uint64_t until=sdr_cycles64()+sdr_us_to_cycles(2000000);
	unsigned pos=0;
	while (sdr_cycles64()<until) {
		int ch=sdr_console_getc();
		if (ch<0) { vTaskDelay(1); continue; }
		if (ch=='\r') return pos>=2 && !(pos&1) ? (int)(pos-2)/2 : -EINVAL;
		if (!pos) {
			if (ch!='R') return -EINVAL;
		} else if (pos==1) {
			if (ch!='0'+(int)turn) return -EINVAL;
		} else {
			if (pos>=2+2*LAB_SENSOR_MAX) return -EMSGSIZE;
			int hex=ch>='0' && ch<='9' ? ch-'0' :
			        ch>='a' && ch<='f' ? ch-'a'+10 : -1;
			if (hex<0) return -EINVAL;
			unsigned index=(pos-2)/2;
			if (pos&1) data[index]|=hex;
			else data[index]=hex<<4;
		}
		pos++;
	}
	return -ETIMEDOUT;
}

#endif

#if CONFIG_UMTS_WIRED_REARM
/* Single radio task. Only the successful end of relay_session can set this. */
static bool relay_released;
#endif

static int release_dch(const struct umts_lab_dch *d,uint64_t *origin,struct lab_echo *echo)
{
	memset(release_tb,0,sizeof release_tb);
	int rc=exchange_dch(d,origin,echo,RELEASE_REQUEST);
	if (!rc) rc=exchange_dch(d,origin,echo,RELEASE_COMPLETE);
	memset(release_tb,0,sizeof release_tb);
	P("RRC_RELEASE result=%d\n",rc);
	return rc;
}

static void relay_session(const struct umts_lab_dch *d,uint64_t *origin,struct lab_echo *echo)
{
	uint8_t data[LAB_REPLY_MAX];
	unsigned done=0,retries=0;
	int rc=lab_udp_open(echo->local,0);
	bool idle=true;
	while (!rc && done<LAB_RELAY_TURNS) {
#ifdef UMTS_WIRED_RELAY
		int n=lab_wired_read(data,LAB_SENSOR_MAX);
#else
		int n=relay_read(done,data);
#endif
		if (n<=0) { rc=n; break; }
		rc=lab_udp_submit(data,(unsigned)n);
		if (rc) break;
		idle=false;
		echo->rb5_status=false;
#ifdef UMTS_WIRED_RELAY
		echo->idle_window=false;
#endif
		rc=exchange_dch(d,origin,echo,ECHO_PACKET);
		bool can_repeat=echo->rb5_status;
#ifdef UMTS_WIRED_RELAY
		can_repeat=can_repeat || echo->idle_window;
#endif
		/* STATUS with no data may mean the peer missed an uplink block.
		 * Repeat one frozen train per request, at most twice per session.
		 * Do not infer a positive ACK from the control block. */
		if (rc==-ENODATA && can_repeat && retries<2 &&
		    lab_udp_pending(echo->sn)) {
			retries++;
			P("RELAY_RETRY index=%u count=%u\n",done,retries);
			echo->rb5_status=false;
			rc=exchange_dch(d,origin,echo,ECHO_PACKET);
		}
		if (rc) break;
		int received=lab_udp_read(data,sizeof data);
		if (received<=0) { rc=received ? received : -EBADMSG; break; }
		echo->sn=lab_udp_ack();
		idle=true;
#ifdef UMTS_WIRED_RELAY
		rc=lab_wired_send(data,(unsigned)received);
		if (rc) break;
		P("WIRED_REPLY %u sent=%d received=%d\n",done,n,received);
#else
		P("RELAY_REPLY %u ",done);
		for (int i=0;i<received;i++) P("%02x",(unsigned)data[i]);
		P("\n");
		sdr_console_sync();
#endif
		done++;
	}
	if (!lab_udp_close() && !rc) rc=-EIO;
	P("RELAY_DONE matched=%u result=%d\n",done,rc);
	if (idle) {
		if (done && exchange_dch(d,origin,echo,FINAL_STATUS)) return;
		if (release_dch(d,origin,echo)) return;
#if CONFIG_UMTS_WIRED_REARM
		relay_released=done>0 && !rc;
#endif
	}
}

static void send_dch_probe(const struct umts_lab_dch *d,const struct fach_pilots *pilots)
{
	if (pilots->compared<240 || pilots->matched*10<7*pilots->compared ||
	    pilots->matched<pilots->control_matched+pilots->compared/8) return;
	uint64_t origin=fach_t0[0]+pilots->last_frame_sample*(SDR_CYCLES_PER_US/16);
	struct lab_echo echo={0};
	if (exchange_dch(d,&origin,&echo,BEARER_COMPLETE) || !allow_echo || d->offset_chips) return;
	/* Only the assigned lab pool, one new bearer and one outstanding request. */
	if (memcmp(echo.local,"\xc0\xa8\x63",3) || !echo.local[3] || echo.local[3]==255) return;
	if (allow_relay) { relay_session(d,&origin,&echo); return; }
	if (allow_tcp) {
		unsigned rounds=allow_http ? LAB_HTTP_ROUNDS : allow_stream ? LAB_TCP_ROUNDS : 1, total=0;
		int rc=allow_http ? lab_http_open(echo.local,sdr_cycles32()) :
		       allow_stream ? lab_tcp_stream_open(echo.local,sdr_cycles32()) :
		                      lab_tcp_open(echo.local,sdr_cycles32());
		P("TCP_SYN result=%d\n",rc);
		if (!rc) rc=exchange_dch(d,&origin,&echo,ECHO_PACKET);
		if (!rc) {
			echo.sn=lab_tcp_next();
			P("TCP_CONNECTED next_dl=%u\n",(unsigned)echo.sn);
		}
		unsigned retries=0;
		for (unsigned i=0;!rc && i<rounds;i++) {
			echo.rb5_status=false;
			rc=exchange_dch(d,&origin,&echo,ECHO_PACKET);
			/* One repeated AM train per stalled GET, two per connection.
			 * A decoded control block confirms downlink timing. Do not
			 * submit another GET or advance either AM sequence number. */
			if (allow_http && rc==-ENODATA && echo.rb5_status &&
			    retries<2 && lab_http_pending(echo.sn)) {
				retries++;
				P("DCH_RETRY turn=%u next_dl=%u count=%u\n",i+1,(unsigned)echo.sn,retries);
				rc=exchange_dch(d,&origin,&echo,ECHO_PACKET);
			}
			if (rc) break;
			echo.sn=lab_tcp_next();
			if (allow_http) {
				P("HTTP_GET index=%u status=200 body=20 verified=1\n",i+1);
				continue;
			}
			total+=lab_tcp_sizes[i];
			if (allow_stream) P("TCP_ROUND index=%u bytes=%u total=%u\n",i+1,lab_tcp_sizes[i],total);
		}
		if (!rc) {
			if (allow_http) P("HTTP_DONE requests=%u eof=1\n",rounds);
			else P("TCP_ECHO matched=%u eof=1\n",total);
			rc=exchange_dch(d,&origin,&echo,TCP_ACK);
			P("TCP_FINAL_ACK tx=%d\n",rc);
		}
		heap_caps_free(tcp_idle);
		heap_caps_free(tcp_ack2);
		tcp_idle=tcp_ack2=NULL;
		lab_udp_close();
		P("TCP_RESULT rc=%d\n",rc);
		if (allow_release && !rc) release_dch(d,&origin,&echo);
		return;
	}
	if (allow_dns) {
		int rc=lab_dns_open(echo.local);
		P("DNS_QUERY name=s31.test bytes=%u result=%d\n",lab_dns_bytes(false),rc);
		if (!rc) rc=exchange_dch(d,&origin,&echo,ECHO_PACKET);
		echo.sn=lab_udp_ack();
		lab_udp_close();
		if (!rc) {
			P("DNS_RESOLVED name=s31.test ipv4=192.0.2.2 blocks=%u\n",(unsigned)echo.sn);
			rc=exchange_dch(d,&origin,&echo,FINAL_STATUS);
			P("DNS_STATUS tx=%d\n",rc);
		}
		return;
	}
	if (allow_udp) {
		int rc=lab_udp_open(echo.local,(uint16_t)sdr_cycles32());
		static const unsigned sizes[]={12,32,64,128};
		unsigned count=allow_segments ? 4 : 1,matched=0;
		for (unsigned i=0;!rc && i<count;i++) {
			unsigned bytes=allow_segments ? sizes[i] : 2;
			rc=lab_udp_send(bytes);
			P("UDP_SEND bytes=%u peer=192.0.2.2 port=39031 result=%d\n",bytes,rc);
			if (!rc) rc=exchange_dch(d,&origin,&echo,ECHO_PACKET);
			if (!rc) {
				echo.sn=lab_udp_ack();
				matched++;
				P("UDP_PACKET bytes=%u blocks=%u next_dl=%u\n",bytes,lab_udp_blocks(),(unsigned)echo.sn);
			}
		}
		lab_udp_close();
		if (allow_segments) P("UDP_SERIES matched=%u planned=%u result=%d\n",matched,count,rc);
		if (!rc) {
			rc=exchange_dch(d,&origin,&echo,FINAL_STATUS);
			P("UDP_STATUS tx=%d\n",rc);
		}
		return;
	}
	const unsigned count=allow_series ? 10 : 1;
	const uint32_t id=sdr_cycles32()&0xffff0000u;
	for (;echo.sn<count;echo.sn++) {
		echo.token=id|(echo.sn+1u);
		P("ICMP_REQUEST rb=5 bytes=28 target=192.0.2.2 sn=%u\n",(unsigned)echo.sn);
		if (exchange_dch(d,&origin,&echo,ECHO_PACKET)) break;
	}
	if (allow_series) {
		/* Only a fresh verified reply supplies timing for the final ACK. */
		int rc=echo.sn==count ? exchange_dch(d,&origin,&echo,FINAL_STATUS) : -ENODATA;
		P("ICMP_SERIES matched=%u planned=%u final_status_tx=%d\n",(unsigned)echo.sn,count,rc);
	}
}
#endif

static void capture_fach(uint32_t start,unsigned slot)
{
	uint64_t now=sdr_cycles64();
	int32_t delta=(int32_t)(start-(uint32_t)now);
	if (delta<0 || delta>(int32_t)sdr_us_to_cycles(5000)) {
		P("FACH missed start\n");
		return;
	}
	uint64_t planned=now+delta;
	int rc;
#if CONFIG_UMTS_PUBLIC_LAB_SIM
	if (allow_relay) {
		/* A whole frame preserves the nominal first-chip alignment. */
		if (step!=PUBLIC_REPLY && step!=SECURITY_COMPLETE)
			planned+=sdr_us_to_cycles(10000);
		uint64_t first=planned;
		if (step==PUBLIC_REPLY || step==SECURITY_COMPLETE)
			first+=sdr_us_to_cycles(70000);
		if (relay_check_rx(first)) { P("RELAY_RX failed\n"); return; }
		while (sdr_cycles64()+sdr_us_to_cycles(4000)<planned) vTaskDelay(1);
	}
	if (((allow_http || allow_relay) && step==PUBLIC_REPLY) ||
	    (allow_attach && (!allow_pdp || allow_http || allow_relay) && step==SECURITY_COMPLETE)) {
		/* Peer ACK and first SRB2 or SRB3 block arrive around +100/+110 ms.
		 * Repeat around +320 ms. Reuse the same 152 pages, preserving
		 * measured times across the gap. Both shifts are whole frames
		 * so the initial nominal chip phase is unchanged. */
		planned+=sdr_us_to_cycles(70000);
		while (sdr_cycles64()+sdr_us_to_cycles(4000)<planned) vTaskDelay(1);
		rc=capture_pages(planned,92);
		if (!rc) {
			uint64_t again=planned+sdr_us_to_cycles(200000);
			while (sdr_cycles64()+sdr_us_to_cycles(4000)<again) vTaskDelay(1);
			rc=capture_until(again,FACH_PAGES);
		}
	} else
#endif
		rc=capture_pages(planned,FACH_PAGES);
	P("FACH rc=%d pages=%u\n",rc,fach_pages);
	if (!fach_pages) return;
	/* Align the nominal first frame using message slot, 36 chips of
	 * trigger offset and the measured time of the first recorded sample. */
	uint32_t late=(uint32_t)(fach_t0[0]+sdr_us_to_cycles(15)/2-planned)/(SDR_CYCLES_PER_US/16);
	uint32_t elapsed=(slot*32000+1)/3+150+13000*16+late;
	unsigned nominal=(160000-elapsed%160000)%160000;
	uint64_t begin=sdr_cycles64();
#if CONFIG_UMTS_PUBLIC_LAB_SIM
	if (step==PDP_REQUEST) {
		static struct fach_bearer rab;
		int found=fach_bearer_setup(pages,fach_pages,nominal,decoder,received_setup.c_rnti,&rab);
		int verified=-1;
		if (found==1 && !rc)
			verified=umts_lab_verify_rab(&security,rab.sdu,rab.bytes);
		P("POST_PDP ack=%u crc_count=%u srb3=%u segments=%u bytes=%u complete=%u invalid=%u verified=%d result=%d\n",
		  rab.ack,rab.crc_count,rab.srb3,rab.segments,rab.bytes,rab.complete,rab.invalid,verified==0,verified);
		if (verified==0) P("RAB_HEADER state=CELL_DCH transaction=%u\n",(rab.sdu[8]>>2)&3);
		struct umts_lab_dch dch;
		if (!verified && !umts_lab_read_dch(&security,rab.sdu,rab.bytes,&dch)) {
			P("DCH_CONFIG dl_sf=64 dl_code=%u ul_sf=32 ul_scrambling=%u psc=%u offset_chips=%u\n",
			  dch.dl_code,dch.ul_scrambling,dch.psc,dch.offset_chips);
			struct fach_pilots pilots={0};
			if (!fach_dch_pilots(pages,fach_pages,nominal,decoder,dch.dl_code,dch.offset_chips,&pilots))
				P("DCH_PILOTS frames=%u compared=%u matched=%u control=%u\n",
				  pilots.frames,pilots.compared,pilots.matched,pilots.control_matched);
			if (allow_dch && pilots.frames) send_dch_probe(&dch,&pilots);
		}
		memset(&rab,0,sizeof rab);
		umts_lab_security_clear(&security);
		return;
	}
	if (step==ATTACH_COMPLETE) {
		struct fach_status seen={0};
		int ack=fach_attach_ack(pages,fach_pages,nominal,decoder,received_setup.c_rnti,&seen);
		pdp_ready=allow_pdp && !rc && ack==1 && !seen.other && !seen.data;
		P("POST_ATTACH ack=%d crc_count=%u directed=%u data=%u\n",
		  ack,seen.crc_count,seen.directed,seen.data);
		return;
	}
	if (step==SECURITY_COMPLETE) {
		struct fach_after_complete seen={0};
		if (allow_attach) {
			struct fach_pair pair;
			int found=fach_attach_pair(pages,fach_pages,nominal,decoder,
			                           received_setup.c_rnti,&seen,&pair);
			int verified=-1;
			if (found==1 && !rc)
				verified=umts_lab_attach_complete(&security,received_setup.c_rnti,
				                                  pair.tb,sizeof pair.tb,attach_tb);
			if (!allow_pdp || verified) umts_lab_security_clear(&security);
			attach_ready=verified==0;
			P("ACCEPT_RX crc=%u pages=%u rc=%d span_us=%u\n",seen.crc_count,
			  fach_pages,rc,(unsigned)(pages[fach_pages-1].first/16));
			P("ATTACH_CHECK pair=%d ack=%u srb3=%u verified=%d result=%d\n",
			  found,seen.ack,seen.srb3,attach_ready,verified);
			return;
		}
		int result=fach_observe_after_complete(pages,fach_pages,nominal,decoder,
		                                       received_setup.c_rnti,&seen);
		P("POST_SECURITY rc=%d crc_count=%u ack=%u srb3=%u\n",result,seen.crc_count,seen.ack,seen.srb3);
		return;
	}
	if (step==PUBLIC_REPLY) {
		struct fach_after_reply seen={0};
		if (allow_security) {
			struct fach_pair pair;
			int found=fach_security_pair(pages,fach_pages,nominal,decoder,
			                             received_setup.c_rnti,&seen,&pair);
			int verified=-1;
			if (!rc && found==1)
				verified=umts_lab_security_complete(public_reply.kc,received_setup.c_rnti,
				                                    pair.tb,sizeof pair.tb,&security);
			umts_lab_transfer_clear(&public_reply);
			security_ready=verified==0;
			if (allow_http) P("FACH_REPEAT crc=%u srb2=%u pages=%u\n",
			                 seen.crc_count,seen.srb2,fach_pages);
			P("SECURITY_CHECK pair=%d ack=%u candidates=%u verified=%d result=%d\n",
			  found,seen.reply_ack,seen.candidates,security_ready,verified);
			return;
		}
		int result=fach_observe_after_reply(pages,fach_pages,nominal,decoder,
		                                    received_setup.c_rnti,&seen);
		P("POST_REPLY rc=%d crc_count=%u ack3=%u srb2=%u smc_candidate=%u\n",
		  result,seen.crc_count,seen.reply_ack,seen.srb2,seen.candidates);
		return;
	}
#endif
	if (step==PACKET_LAST) {
		struct fach_status stats={0};
#if CONFIG_UMTS_PUBLIC_LAB_SIM
		if (allow_public) {
			struct fach_pair pair;
			int found=fach_packet_pair(pages,fach_pages,nominal,decoder,
			                           received_setup.c_rnti,&pair,&stats);
			reply_ready=false;
			if (found==1 && !rc) {
				/* Same public test fixture as the radio-off board test.
				 * The shell has no profile-loading interface. */
				struct umts_lab_sim sim={.algorithm=UMTS_LAB_COMP128V1};
				for (unsigned i=0;i<16;i++) sim.key[i]=(uint8_t)(260+19*i);
				reply_ready=!umts_lab_sim_transfer(&sim,received_setup.c_rnti,
				                                  pair.tb,sizeof pair.tb,&public_reply);
				umts_lab_sim_clear(&sim);
			}
			P("SRB3 ack=%d crc_count=%u directed=%u data=%u other=%u pair=%d reply=%d\n",
			  stats.ack!=0,stats.crc_count,stats.directed,stats.data,stats.other,found,reply_ready);
			return;
		}
#endif
		int ack=fach_packet_status(pages,fach_pages,nominal,decoder,received_setup.c_rnti,&stats);
		P("SRB3 ack=%d crc_count=%u directed=%u data=%u other=%u\n",
		  ack,stats.crc_count,stats.directed,stats.data,stats.other);
		return;
	}
	struct fach_setup setup={0};
	int found=fach_receive(pages,fach_pages,nominal,decoder,&setup);
	uint32_t elapsed_us=sdr_cycles_to_us(sdr_cycles64()-begin);
	P("SETUP found=%d crc_count=%u first=%u nominal=%u decode_us=%u\n",
	  found,setup.crc_count,setup.frame,nominal,(unsigned)elapsed_us);
	if (found==1) {
		received_setup=setup;
		setup_valid=true;
		P("SETUP matched CELL_FACH transaction=%u bytes=%u hash=%08x\n",
		  setup.transaction,FACH_SETUP_BYTES,(unsigned)checksum_bytes(setup.pdu,FACH_SETUP_BYTES));
	}
}

static uint32_t checksum(const uint32_t *p, size_t len)
{
	uint32_t h=0;
	for (size_t k=0;k<len;k++) h=h*131u+p[k];
	return h;
}

/* The fixed lab preamble is rendered in RAM first, with the RF front end
 * staying in RX until an explicit, time-limited one-shot request. */
static uint32_t ready_hash;
static int render(uint32_t *dst,size_t room,bool registration)
{
	int rc=prach_render(chips,registration ? REQUEST_PREAMBLE_AMP : AMP,dst,room);
	if (rc!=PRACH_WORDS) return -1;
	return checksum(dst,PRACH_WORDS)==(registration ? REQUEST_PREAMBLE_HASH : ready_hash) ? 0 : -2;
}

/* The lab's AICH is delayed in steps of 24 slots. The 149 and 173 slot
 * responses were both observed. Sample both without a USB round trip. */
static struct aich_code aich_ref;
/* Diagnostic only. The PHY calibration emits a brief tone. Take all
 * timestamps before printing and release the TX session without playing
 * any samples. There is no retry, including after a failed warm-up. */
static void measure_turn(uint64_t boundary)
{
	measuring=true;
	uint32_t start=sdr_cycles32();
	int rc=esp_sdr_tx_loop_begin_on(ESP_SDR_RATE_16MSPS,UL);
	uint32_t finish=sdr_cycles32();
	measuring=false;
	int rx=rc ? -1 : esp_sdr_tx_loop_end_on(DL);
	int left=(int32_t)((uint32_t)boundary+sdr_us_to_cycles(2000)-finish)/(int)SDR_CYCLES_PER_US;
	P("TURN begin=%d rx=%d warm_us=%u remaining_us=%d msg_fired=0\n",
	  rc,rx,(unsigned)sdr_cycles_to_us(finish-start),left);
	for (unsigned j=0;j<10;j++) {
		if (!stages[j]) break;
		P("TURN stage=%c cycles=%u\n",'A'+(int)j,(unsigned)(stages[j]-start));
	}
}

/* One synthetic registration request. All slow work precedes the
 * timing fit. The early AICH is captured in scratch, outside bank 0. */
extern int s31_prach_resume(void);
extern volatile uint32_t s31_trace_play_cycles;
static uint32_t *slices[RACH_SLICES];
static struct rach_slice plan[RACH_SLICES];
static bool prepared;
static int prepare_request(void)
{
	if (fired || prepared) return -1;
	char digits[15];
	uint8_t tb[RACH_TB_BYTES];
	for (unsigned j=0;j<15;j++) digits[j]='0'+j%10;
	if (umts_ccch_registration(digits,15,tb,sizeof tb)!=80) return -2;
	uint8_t *phase=heap_caps_malloc(RACH_PHASE_BYTES,MALLOC_CAP_SPIRAM|MALLOC_CAP_8BIT);
	if (!phase) return -3;
	int rc=rach_message(PSC,CODE,SIG,tb,sizeof tb,phase,RACH_PHASE_BYTES);
	uint32_t hash=0;
	for (unsigned j=0;!rc && j<RACH_SLICES;j++) {
		if (rach_slice_plan(j,&plan[j]) || !plan[j].count || plan[j].count>RACH_SLICE_MAX ||
		    (!j && (plan[j].first || plan[j].count!=RACH_SLICE_MAX))) { rc=-4; break; }
		size_t n=plan[j].count;
		slices[j]=heap_caps_aligned_alloc(128,n*4,MALLOC_CAP_SPIRAM|MALLOC_CAP_8BIT);
		if (!slices[j]) { rc=-5; break; }
		if (rach_render_slice(phase,REQUEST_MESSAGE_AMP,plan[j].first,slices[j],n)!=(int)n) { rc=-6; break; }
		for (unsigned k=0;k<n;k++) hash=hash*131+slices[j][k];
	}
	heap_caps_free(phase);
	if (!rc && hash!=REQUEST_SLICES_HASH) rc=-7;
	if (rc) {
		for (unsigned j=0;j<RACH_SLICES;j++) {
			heap_caps_free(slices[j]);
			slices[j]=NULL;
		}
	} else prepared=true;
	return rc;
}

/* Reuse the eight allocated buffers only after request playback and
 * independent Setup validation. No fixed waveform hash exists for the
 * variable C-RNTI and transaction. Verify every copied slice in PSRAM. */
static int prepare_followup(enum uplink_step next)
{
	if (!fired || prepared || !played || !setup_valid || next!=step+1) return -1;
	uint8_t tb[RACH_TB_BYTES];
	if (next==COMPLETE) {
		if (!allow_complete) return -1;
		allow_complete=false;
		if (umts_setup_complete(received_setup.c_rnti,received_setup.transaction,tb,sizeof tb)!=111)
			return -2;
#if CONFIG_UMTS_PUBLIC_LAB_SIM
	} else if (next==PUBLIC_REPLY) {
		if (!allow_public || !reply_ready) return -1;
		memcpy(tb,public_reply.tb,sizeof tb);
		if (!allow_security) umts_lab_transfer_clear(&public_reply);
		reply_ready=false;
	} else if (next==SECURITY_COMPLETE) {
		if (!allow_security || !security_ready) return -1;
		memcpy(tb,security.tb,sizeof tb);
		if (!allow_attach) umts_lab_security_clear(&security);
		security_ready=false;
	} else if (next==ATTACH_COMPLETE) {
		if (!allow_attach || !attach_ready) return -1;
		memcpy(tb,attach_tb,sizeof tb);
		memset(attach_tb,0,sizeof attach_tb);
		attach_ready=false;
	} else if (next==PDP_REQUEST) {
		if (!allow_pdp || !pdp_ready) return -1;
		pdp_ready=false;
		if (umts_lab_pdp_request(&security,received_setup.c_rnti,tb)) return -2;
#endif
	} else {
		if (!allow_packet || next>PACKET_LAST) return -1;
		if (umts_lab_packet_request(received_setup.c_rnti,next-PACKET_FIRST,tb,sizeof tb))
			return -2;
	}
	uint8_t *phase=heap_caps_malloc(RACH_PHASE_BYTES,MALLOC_CAP_SPIRAM|MALLOC_CAP_8BIT);
	if (!phase) return -3;
	int rc=rach_message(PSC,CODE,SIG,tb,sizeof tb,phase,RACH_PHASE_BYTES);
	size_t capacity=0;
	uint32_t *scratch=esp_sdr_rx_capture_scratch(&capacity);
	if (!scratch || capacity<RACH_SLICE_MAX) rc=-4;
	for (unsigned j=0;!rc && j<RACH_SLICES;j++) {
		unsigned n=plan[j].count;
		if (rach_render_slice(phase,REQUEST_MESSAGE_AMP,plan[j].first,scratch,n)!=(int)n) {
			rc=-5;
			break;
		}
		memcpy(slices[j],scratch,n*4);
		if (memcmp(slices[j],scratch,n*4)) rc=-6;
	}
	heap_caps_free(phase);
	if (!rc) { prepared=true; step=next; }
	return rc;
}

static uint32_t guards[4];
static const unsigned probes[4]={0,1,7600,15199};
static void request_once(uint64_t preamble,uint32_t offset,unsigned slot)
{
	if (!prepared || !fired) return;
	prepared=false;
	/* The first chip center is six chips from the start for both
	 * waveforms. Keep the preamble's measured arrival offset. */
	uint32_t first=(uint32_t)(preamble+((uint64_t)(offset+3)*SDR_CYCLES_PER_US*2000+1)/3);
#if CONFIG_UMTS_PUBLIC_LAB_SIM
	/* In the isolated HTTP trial shift the message by two DAC samples
	 * to test the peer's integer-chip timing decision. */
	if (allow_http || allow_relay) first+=2*(SDR_CYCLES_PER_US/16);
#endif
	int margins[RACH_SLICES]={0};
	unsigned issue[RACH_SLICES]={0};
	unsigned sent=0;
	measuring=true;
	uint32_t start=sdr_cycles32();
	int rc=s31_prach_resume();
	uint32_t finish=sdr_cycles32();
	measuring=false;
	int rx=-1;
	if (!rc) {
		size_t cap=0;
		uint32_t *dst=esp_sdr_s31_tx_window(&cap);
		if (!dst || cap<RACH_SLICE_MAX || dst!=esp_sdr_rx_burst_words()) rc=-8;
		for (unsigned i=0;!rc && i<4;i++) if (dst[probes[i]]!=guards[i]) rc=-9;
		for (unsigned j=0;!rc && j<RACH_SLICES;j++) {
			uint32_t at=first+plan[j].first*(SDR_CYCLES_PER_US/16);
			if (j) memcpy(dst,slices[j],plan[j].count*4);
			margins[j]=(int32_t)(at-sdr_cycles32())/(int)SDR_CYCLES_PER_US;
			if (margins[j]<5) { rc=-10; break; }
			rc=esp_sdr_s31_tx_fire_window(plan[j].count,at);
			if (!rc) issue[sent++]=s31_trace_play_cycles;
		}
		rx=esp_sdr_tx_loop_end_on(DL);
		played=!rx && !rc && sent==RACH_SLICES;
		if (fach && (step==REQUEST || step==PACKET_LAST || step==PUBLIC_REPLY || step==SECURITY_COMPLETE || step==ATTACH_COMPLETE || step==PDP_REQUEST) && played)
			capture_fach(first+sdr_us_to_cycles(13000),slot);
	}
	if (sent==RACH_SLICES)
		P("PLAY_TRACE step=%s cycles=%u,%u,%u,%u,%u,%u,%u,%u\n",step_label[step],
		  issue[0],issue[1],issue[2],issue[3],issue[4],issue[5],issue[6],issue[7]);
	P("%s rc=%d rx=%d setup_us=%u tune_us=%u sent=%u margins_us=%d,%d,%d,%d,%d,%d,%d,%d\n",
	  step_label[step],rc,rx,(unsigned)sdr_cycles_to_us(finish-start),(unsigned)sdr_cycles_to_us(stages[0]-start),
	  sent,margins[0],margins[1],margins[2],margins[3],margins[4],margins[5],margins[6],margins[7]);
}

enum listen_mode { FULL, EARLY, TURN, MESSAGE };
static void listen(uint64_t ref, unsigned slot_index, unsigned count, enum listen_mode mode)
{
	/* ref is the standard unshifted preamble target, 42-6 chips after
	 * the slot boundary. The two clocks run at 320 MHz and 3.84 MHz. */
	uint64_t origin=ref-((uint64_t)36*SDR_CYCLES_PER_US*100+192)/384;
	/* The fast search covers +/-30 samples. Over eight accesses the
	 * drift can exceed that, so retain the preceding positive lock. */
	int hint=allow_packet && mode==MESSAGE ? packet_hint : 0;
	for (unsigned k=0;k<count;k++) {
		unsigned offset=149+24*k;
		unsigned pos=(slot_index+offset)%(4096*15);
		uint64_t at=origin+((uint64_t)offset*SDR_CYCLES_PER_US*2000+1)/3
		            -(uint64_t)AICH_LEAD*SDR_CYCLES_PER_US/16;
		if (mode!=FULL) {
			size_t room;
			uint32_t *scratch=esp_sdr_rx_capture_scratch(&room);
			if (!scratch || room<AICH_EARLY_WORDS) { P("No capture scratch\n"); return; }
			int err=aich_prepare(&aich_ref,PSC,pos%15);
			while (sdr_cycles64()+sdr_us_to_cycles(2800)<at) vTaskDelay(1);
			struct esp_sdr_rx_burst burst;
			uint64_t trigger;
			if (!err) err=esp_sdr_rx_capture_into_at(ESP_SDR_RATE_16MSPS,AICH_EARLY_WORDS,
			                                          scratch,&burst,at,5000,&trigger);
			uint64_t before=sdr_cycles64();
			if (!err && trigger+sdr_us_to_cycles(15)/2>at+sdr_us_to_cycles(2)) err=-2;
			struct aich_result r={.signature=-1};
			if (!err) err=aich_early(burst.words,burst.count,&aich_ref,hint,&r);
			uint64_t finish=sdr_cycles64();
			if (!err && r.pilot>=.07f && r.offset_samples>=-192 && r.offset_samples<=192)
				hint=r.offset_samples;
			uint64_t boundary=at+(uint64_t)AICH_LEAD*SDR_CYCLES_PER_US/16;
			int us=(int)((finish-before)/SDR_CYCLES_PER_US);
			int total=(int)((int64_t)(finish-boundary)/(int)SDR_CYCLES_PER_US);
			bool matched=(mode==TURN || mode==MESSAGE) && !err && r.indication==1 && r.signature==SIG;
			if (matched && total>=0 && total<2000) {
				if (allow_packet && mode==MESSAGE) packet_hint=hint;
				if (mode==TURN) measure_turn(boundary);
				else request_once(ref,offset,(pos+3)%15);
			}
			P("AICH tnfn=%u:%u offset=%u err=%d sig=%d ai=%d sample=%d pilot=%d amp=%d coh=%d us=%d total=%d margin=%d\n",
			  pos%15,pos/15,offset,err,r.signature,r.indication,r.offset_samples,
			  (int)(1000*r.pilot),(int)(1000*r.amplitude),(int)(1000*r.coherence),us,total,2000-total);
			if (matched) return;
			continue;
		}
		while (sdr_cycles64()+sdr_us_to_cycles(2800)<at) vTaskDelay(1);
		struct esp_sdr_rx_span span;
		int err=esp_sdr_rx_capture_span_at(ESP_SDR_RATE_16MSPS,AICH_WORDS,at,5000,NULL,NULL,&span);
		struct aich_result r={.signature=-1};
		uint64_t before=sdr_cycles64();
		if (!err && (span.segs!=2 || span.count!=AICH_WORDS)) err=-1;
		if (!err && span.t0+sdr_us_to_cycles(15)/2>at+sdr_us_to_cycles(4)) err=-2;
		if (!err) err=aich_decode(span.seg[0].words,span.seg[0].count,
		                           span.seg[1].words,span.seg[1].count,
		                           PSC,pos%15,&aich_ref,&r);
		int us=(int)((sdr_cycles64()-before)/SDR_CYCLES_PER_US);
		P("AICH tnfn=%u:%u offset=%u err=%d sig=%d ai=%d sample=%d pilot=%d amp=%d coh=%d us=%d\n",
		  pos%15,pos/15,offset,err,r.signature,r.indication,r.offset_samples,
		  (int)(1000*r.pilot),(int)(1000*r.amplitude),(int)(1000*r.coherence),us);
	}
}

#if CONFIG_UMTS_PUBLIC_LAB_SIM


/* Measure CPICH in earlier slots on the same frame clock. A preflight
 * measurement cannot acknowledge a request or alter its timing estimate. */
static int relay_pilot_check(uint64_t target,unsigned slot)
{
	uint64_t origin=target-((uint64_t)36*SDR_CYCLES_PER_US*100+192)/384;
	/* The last wired probe is slot 125, still 16 ms before slot 149. */
#ifdef UMTS_WIRED_RELAY
	const unsigned attempts=5;
#else
	const unsigned attempts=3;
#endif
	for (unsigned i=0;i<attempts;i++) {
		unsigned offset=29+24*i;
		uint64_t at=origin+((uint64_t)offset*SDR_CYCLES_PER_US*2000+1)/3
		            -(uint64_t)AICH_LEAD*SDR_CYCLES_PER_US/16;
		size_t room;
		uint32_t *scratch=esp_sdr_rx_capture_scratch(&room);
		if (!scratch || room<AICH_EARLY_WORDS) return -ENOMEM;
		if (aich_prepare(&aich_ref,PSC,(slot+offset)%15)) return -EINVAL;
		if (sdr_cycles64()>=at) continue;
		while (sdr_cycles64()+sdr_us_to_cycles(2800)<at) vTaskDelay(1);
		struct esp_sdr_rx_burst burst;
		uint64_t trigger;
		int rc=esp_sdr_rx_capture_into_at(ESP_SDR_RATE_16MSPS,AICH_EARLY_WORDS,
		                                 scratch,&burst,at,5000,&trigger);
		if (rc) return rc;
		struct aich_result r={0};
		rc=aich_early(burst.words,burst.count,&aich_ref,packet_hint,&r);
		if (rc) return rc;
		unsigned outliers=0,energy=0;
		for (unsigned j=0;j<4096;j++) {
			int a=(int8_t)(scratch[j]>>12), b=(int8_t)(scratch[j]>>2);
			energy+=a*a+b*b;
			if (abs(a)>63 || abs(b)>63) outliers++;
		}
		P("RELAY_PILOT attempt=%u score=%d offset=%d power=%u spikes=%u\n",
		  i+1,(int)(1000*r.pilot),r.offset_samples,energy/4096,outliers);
		if (r.pilot>=.35f || i+1==attempts) break;
		rc=s31_prach_restart_rx();
		if (rc) return rc;
	}
	return 0;
}
#endif

static void access_burst(uint64_t target,bool short_test,int response_slot,enum listen_mode mode)
{
	mark(1);
	played=false;
	while (target > sdr_cycles64()+sdr_us_to_cycles(55000)) vTaskDelay(1);
	mark(2);
	int rc=esp_sdr_tx_loop_begin_on(ESP_SDR_RATE_16MSPS,UL);
	if (rc) { P("TX begin failed %d\n",rc); return; }
	mark(3);
	size_t cap=0;
	uint32_t *dst=esp_sdr_s31_tx_window(&cap);
	rc=render(dst,cap,mode==MESSAGE);
	/* The shorter diagnostic covers the detector at chips 256..1279.
	 * Fade the last 128 samples to silence. Full mode is unchanged. */
	const unsigned words=short_test ? 8192 : PRACH_WORDS;
	if (!rc && short_test) {
		for (int n=0;n<128;n++) {
			uint32_t w=dst[words-1-n];
			int i=(int32_t)(w<<22)>>22;
			int q=(int32_t)(w<<12)>>22;
			dst[words-1-n]=esp_sdr_tx_word(i*n/128,q*n/128);
		}
	}
	mark(4);
	int32_t lead=(int32_t)(target-sdr_cycles64());
	if (!rc) rc=esp_sdr_s31_tx_fire_window(words,(uint32_t)target);
	uint64_t end=sdr_cycles64();
	mark(5);
	int rx=esp_sdr_tx_loop_end_on(DL);
	mark(6);
	P("ONE rc=%d rx=%d lead=%ld elapsed=%ld words=%u hash=%08x\n",
	  rc,rx,(long)lead,(long)(int32_t)(end-target),words,(unsigned)(mode==MESSAGE ? REQUEST_PREAMBLE_HASH : ready_hash));
	if (!rc && !rx && mode==MESSAGE) {
#if CONFIG_UMTS_PUBLIC_LAB_SIM
		if (allow_relay && relay_pilot_check(target,(unsigned)response_slot)) {
			P("RELAY_PILOT failed\n");
			return;
		}
#endif
		uint32_t *bank=esp_sdr_rx_burst_words();
		if (!bank) { P("No stage buffer\n"); return; }
		memcpy(bank,slices[0],plan[0].count*4);
		if (memcmp(bank,slices[0],plan[0].count*4)) { P("Stage failed\n"); return; }
		for (unsigned i=0;i<4;i++) guards[i]=bank[probes[i]];
	}
	if (!rc && !rx && response_slot>=0) listen(target,(unsigned)response_slot,2,mode);
}

static void once(uint64_t target, bool short_test, int response_slot, enum listen_mode mode)
{
	uint64_t now=sdr_cycles64();
	if (fired || !ready_hash || !last_rx || now-last_rx > sdr_us_to_cycles(2000000) ||
	    target < now+sdr_us_to_cycles(60000) || target > now+sdr_us_to_cycles(600000)) {
		P("Refused stale, duplicate or invalid target\n"); return;
	}
	fired=true;
	access_burst(target,short_test,response_slot,mode);
	if (mode!=MESSAGE || !setup_valid || !allow_complete) return;
	/* The synthetic packet test adds two distinct SRB3 PDUs. Each
	 * access needs its own AICH. Playback success is not an RLC ACK. */
	const unsigned last=allow_pdp ? PDP_REQUEST : allow_attach ? ATTACH_COMPLETE : allow_security ? SECURITY_COMPLETE : allow_public ? PUBLIC_REPLY : allow_packet ? PACKET_LAST : COMPLETE;
	for (unsigned next=COMPLETE;next<=last;next++) {
#if CONFIG_UMTS_PUBLIC_LAB_SIM
		if (next==PUBLIC_REPLY && !reply_ready) return;
		if (next==SECURITY_COMPLETE && !security_ready) return;
		if (next==ATTACH_COMPLETE && !attach_ready) return;
		if (next==PDP_REQUEST && !pdp_ready) return;
#endif
		int rc=prepare_followup((enum uplink_step)next);
		if (rc) { P("FOLLOWUP prepare failed %d\n",rc); return; }
		now=sdr_cycles64();
		uint64_t period=sdr_us_to_cycles(16000);
		unsigned deadline_us=allow_packet ? 2050000 : 1400000;
		if (next==PUBLIC_REPLY) deadline_us=3150000;
		if (next==SECURITY_COMPLETE) deadline_us=3950000;
		if (next==ATTACH_COMPLETE) deadline_us=4800000;
		if (next==PDP_REQUEST) deadline_us=5700000;
		if (now<target || now-target>sdr_us_to_cycles(deadline_us)) {
			P("FOLLOWUP timing expired\n"); return;
		}
		unsigned periods=1+(unsigned)((now-target+sdr_us_to_cycles(85000))/period);
		uint64_t at=target+periods*period;
#if CONFIG_UMTS_PUBLIC_LAB_SIM
		/* The CPU and RF clocks share the crystal. Advance from the
		 * original acquisition using the measured frequency correction
		 * so the eight access attempts keep one chip phase. */
		if (allow_http || allow_relay)
			at+=(int64_t)(periods*period)*access_ppb/1000000000LL;
#endif
		unsigned pos=((unsigned)response_slot+24*periods)%61440;
		P("%s target=%u:%u transaction=%u\n",step_label[step],pos%15,pos/15,received_setup.transaction);
		access_burst(at,false,(int)pos,MESSAGE);
		if (!played) { P("FOLLOWUP stopped\n"); return; }
	}
}

static void run_request(uint64_t target,unsigned pos)
{
	once(target,false,(int)pos,MESSAGE);
#if defined(UMTS_WIRED_RELAY) && !CONFIG_UMTS_WIRED_REARM
	lab_wired_close();
#endif
#if CONFIG_UMTS_PUBLIC_LAB_SIM
	/* Includes all early returns from the access sequence. */
	umts_lab_transfer_clear(&public_reply);
	umts_lab_security_clear(&security);
	memset(attach_tb,0,sizeof attach_tb);
	reply_ready=security_ready=attach_ready=pdp_ready=false;
#endif
}

static bool command(char **w,int n)
{
	if (n==1 && !strcmp(w[0],"trace")) { mark(0); P("TRACE ready\n"); }
	else if (n==1 && (!strcmp(w[0],"arm-fach") || !strcmp(w[0],"arm-complete") || !strcmp(w[0],"arm-packet") || public_arm(w[0]))) {
		if (fired || prepared || fach) return false;
#ifdef UMTS_WIRED_RELAY
		if (strcmp(w[0],"arm-relay") || lab_wired_arm()) return false;
#endif
		fach=heap_caps_aligned_alloc(128,FACH_PAGES*FACH_WORDS*sizeof(*fach),
			MALLOC_CAP_SPIRAM|MALLOC_CAP_8BIT);
		if (fach) decoder=heap_caps_malloc(sizeof(*decoder),MALLOC_CAP_SPIRAM|MALLOC_CAP_8BIT);
		if (!decoder) { heap_caps_free(fach); fach=NULL; }
#if CONFIG_UMTS_PUBLIC_LAB_SIM
		allow_public=fach && public_arm(w[0]);
		allow_series=allow_public && !strcmp(w[0],"arm-series");
		allow_segments=allow_public && !strcmp(w[0],"arm-segments");
		allow_dns=allow_public && !strcmp(w[0],"arm-dns");
		allow_stream=allow_public && !strcmp(w[0],"arm-stream");
		allow_relay=allow_public && !strcmp(w[0],"arm-relay");
		allow_release=allow_public && !strcmp(w[0],"arm-release");
		allow_http=allow_release || (allow_public && !strcmp(w[0],"arm-http"));
		allow_tcp=allow_http || allow_stream || (allow_public && !strcmp(w[0],"arm-tcp"));
		allow_udp=allow_relay || allow_tcp || allow_dns || allow_segments || (allow_public && !strcmp(w[0],"arm-udp"));
		allow_echo=allow_udp || allow_series || (allow_public && !strcmp(w[0],"arm-echo"));
		allow_data=allow_echo || (allow_public && !strcmp(w[0],"arm-data"));
		allow_train=allow_data || (allow_public && !strcmp(w[0],"arm-train"));
		allow_dch=allow_train || (allow_public && !strcmp(w[0],"arm-dch"));
		allow_pdp=allow_dch || (allow_public && !strcmp(w[0],"arm-pdp"));
		allow_attach=allow_pdp || (allow_public && !strcmp(w[0],"arm-attach"));
		allow_security=allow_attach || (allow_public && !strcmp(w[0],"arm-security"));
#endif
		allow_packet=allow_public || (fach && !strcmp(w[0],"arm-packet"));
		allow_complete=allow_packet || (fach && !strcmp(w[0],"arm-complete"));
#if CONFIG_UMTS_PUBLIC_LAB_SIM
#ifdef UMTS_WIRED_RELAY
		if (!allow_relay) lab_wired_close();
		if (allow_relay) {
			P("FACH armed=1 wired=1 max=52 turns=8 release=1\n");
			return true;
		}
#else
		if (allow_relay) { P("FACH armed=1 relay=1 max=52 turns=8 release=1\n"); return true; }
#endif
		if (allow_release) { P("FACH armed=1 complete=1 packet=1 public=1 security=1 attach=1 pdp=1 dch=1 train=1 data=1 http=1 rounds=16 release=1\n"); return true; }
		if (allow_http) { P("FACH armed=1 complete=1 packet=1 public=1 security=1 attach=1 pdp=1 dch=1 train=1 data=1 http=1 rounds=16\n"); return true; }
		if (allow_stream) { P("FACH armed=1 complete=1 packet=1 public=1 security=1 attach=1 pdp=1 dch=1 train=1 data=1 tcp=1 rounds=6\n"); return true; }
		if (allow_tcp) { P("FACH armed=1 complete=1 packet=1 public=1 security=1 attach=1 pdp=1 dch=1 train=1 data=1 tcp=1\n"); return true; }
		if (allow_dns) { P("FACH armed=1 complete=1 packet=1 public=1 security=1 attach=1 pdp=1 dch=1 train=1 data=1 dns=1\n"); return true; }
		if (allow_segments) { P("FACH armed=1 complete=1 packet=1 public=1 security=1 attach=1 pdp=1 dch=1 train=1 data=1 udp=1 segments=4\n"); return true; }
		if (allow_udp) { P("FACH armed=1 complete=1 packet=1 public=1 security=1 attach=1 pdp=1 dch=1 train=1 data=1 udp=1\n"); return true; }
		if (allow_series) { P("FACH armed=1 complete=1 packet=1 public=1 security=1 attach=1 pdp=1 dch=1 train=1 data=1 echo=1 series=10\n"); return true; }
		if (allow_echo) { P("FACH armed=1 complete=1 packet=1 public=1 security=1 attach=1 pdp=1 dch=1 train=1 data=1 echo=1\n"); return true; }
		if (allow_data) { P("FACH armed=1 complete=1 packet=1 public=1 security=1 attach=1 pdp=1 dch=1 train=1 data=1\n"); return true; }
		if (allow_train) { P("FACH armed=1 complete=1 packet=1 public=1 security=1 attach=1 pdp=1 dch=1 train=1\n"); return true; }
		if (allow_dch) { P("FACH armed=1 complete=1 packet=1 public=1 security=1 attach=1 pdp=1 dch=1\n"); return true; }
#endif
		if (allow_pdp) { P("FACH armed=1 complete=1 packet=1 public=1 security=1 attach=1 pdp=1\n"); return true; }
		if (allow_attach) { P("FACH armed=1 complete=1 packet=1 public=1 security=1 attach=1\n"); return true; }
		if (allow_security) { P("FACH armed=1 complete=1 packet=1 public=1 security=1\n"); return true; }
		if (allow_public) { P("FACH armed=1 complete=1 packet=1 public=1\n"); return true; }
		if (allow_packet) { P("FACH armed=1 complete=1 packet=1\n"); return true; }
		P("FACH armed=%d complete=%d\n",fach!=NULL,allow_complete);
	} else if (n==2 && !strcmp(w[0],"fach")) {
		char *end;
		unsigned long page=strtoul(w[1],&end,10);
		if (*end || !fach || allow_packet || page>=fach_pages) return false;
		struct esp_sdr_rx_span span={.t0=fach_t0[page],.count=FACH_WORDS,.segs=1};
		span.seg[0].words=fach+page*FACH_WORDS;
		span.seg[0].count=FACH_WORDS;
		emit_iq(&span);
	} else if (n==1 && !strcmp(w[0],"prepare-request")) {
		int rc=prepare_request();
		P("PREPARE rc=%d ready=%d preamble_amp=%d message_amp=%d\n",
		  rc,prepared,REQUEST_PREAMBLE_AMP,REQUEST_MESSAGE_AMP);
	}
	else if (n==1 && !strcmp(w[0],"iq")) capture();
	else if (n==1 && !strcmp(w[0],"stat")) {
		P("STAT freq=%u tick=%" PRIu64 " rate=%u fired=%d hash=%08x free=%u\n",
		  (unsigned)esp_sdr_get_freq(),sdr_cycles64(),(unsigned)SDR_CYCLES_PER_US,
		  fired,(unsigned)ready_hash,(unsigned)xPortGetFreeHeapSize());
	} else if (n==2 && !strcmp(w[0],"ppb")) {
		char *end;
		long corr=strtol(w[1],&end,10);
		if (*end || corr < -15000 || corr > 15000) return false;
		last_rx=0;
		int rc=esp_sdr_set_freq_corr_ppb(corr);
#if CONFIG_UMTS_PUBLIC_LAB_SIM
		if (!rc) access_ppb=(int)corr;
#endif
		P("PPB rc=%d\n",rc);
	} else if (n==2 && (!strcmp(w[0],"once2560") || !strcmp(w[0],"short2560"))) {
		char *end;
		uint64_t target=strtoull(w[1],&end,10);
		if (*end) return false;
		once(target,!strcmp(w[0],"short2560"),-1,FULL);
	} else if (n==3 && (!strcmp(w[0],"listen") || !strcmp(w[0],"reply2560") || !strcmp(w[0],"turn2560") || !strcmp(w[0],"request2560"))) {
		char *end;
		uint64_t target=strtoull(w[1],&end,10);
		if (*end) return false;
		unsigned long pos=strtoul(w[2],&end,10);
		uint64_t now=sdr_cycles64();
		if (*end || pos>=61440 || pos%24!=21 || !last_rx ||
		    now-last_rx>sdr_us_to_cycles(2000000) || target<now+sdr_us_to_cycles(60000) ||
		    target>now+sdr_us_to_cycles(600000)) return false;
		if (!strcmp(w[0],"listen")) listen(target,(unsigned)pos,256,EARLY);
		else if (!strcmp(w[0],"request2560")) {
			if (!prepared) return false;
			run_request(target,(unsigned)pos);
		}
		else once(target,false,(int)pos,!strcmp(w[0],"turn2560") ? TURN : FULL);
	} else return false;
	return true;
}

#if CONFIG_UMTS_WIRED_AUTONOMOUS
/* Same 7.5 us timestamp correction and quantisation as emit_iq(), without
 * transporting any samples or clock decisions across the USB console. */
static int acquire_once(struct acq *a,int8_t *iq,struct acq_lock *lock)
{
	struct esp_sdr_rx_span span;
	int rc=esp_sdr_rx_capture_span_at(ESP_SDR_RATE_16MSPS,ACQ_SAMPLES,0,5000,NULL,NULL,&span);
	if (rc) return rc;
	if (span.count!=ACQ_SAMPLES) return -EIO;
	unsigned n=0;
	for (unsigned b=0;b<span.segs;b++) {
		const uint32_t *src=span.seg[b].words;
		if (span.seg[b].count>ACQ_SAMPLES-n) return -EIO;
		for (unsigned j=0;j<span.seg[b].count;j++,n++) {
			iq[2*n]=esp_sdr_rx_i(src[j])>>2;
			iq[2*n+1]=esp_sdr_rx_q(src[j])>>2;
		}
	}
	last_rx=span.t0+sdr_us_to_cycles(15)/2;
	return acq_push(a,iq,n,last_rx,lock);
}

static int acquire_lab(struct acq_target *target)
{
	access_ppb=-700;
	int rc=esp_sdr_set_freq_corr_ppb(access_ppb);
	if (rc) return rc;
	size_t bytes=acq_bytes();
	/* Ordinary S31 PSRAM allocations may be only four-byte aligned. */
	uint8_t *mem=heap_caps_aligned_alloc(ACQ_ALIGN,bytes+2*ACQ_SAMPLES,MALLOC_CAP_SPIRAM|MALLOC_CAP_8BIT);
	if (!mem) return -ENOMEM;
	struct acq *a=acq_init(mem,bytes,SDR_CYCLES_PER_US);
	unsigned locks=0,miss=0;
	rc=-EINVAL;
	for (unsigned i=0;a && i<ACQ_LIMIT;i++) {
		/* Vary sample phase within the 10 ms frame despite the RTOS tick. */
		vTaskDelay(1);
		sdr_sleep_us((i*7919u)%9539u);
		struct acq_lock l;
		rc=acquire_once(a,(int8_t *)(mem+bytes),&l);
		if (rc==-ENODATA) {
			if (++miss<3) continue;
			break;
		}
		if (rc) break;
		miss=0;
		locks++;
		rc=-ENODATA;
		if (locks==1 || locks%8==0)
			P("AUTO_LOCK n=%u frame=%u hz=%d peak=%d ppb=%d\n",
			  locks,l.frame,(int)l.hz,(int)l.peak,access_ppb);
		if ((locks==5 || (locks>1 && locks%24==1)) && fabsf(l.hz)>100) {
			int ppb=access_ppb-(int)lroundf(l.hz/2.68f);
			if (abs(ppb)>5000) { rc=-ERANGE; break; }
			last_rx=0;
			int tune=esp_sdr_set_freq_corr_ppb(ppb);
			if (tune) { rc=tune; break; }
			access_ppb=ppb;
			continue;
		}
		if (locks<32 || locks%8) continue;
		rc=acq_verify(a);
		if (rc==-ENODATA) continue;
		if (rc) break;
		rc=acq_predict(a,sdr_cycles64(),target);
		if (rc!=-ERANGE && rc!=-ENODATA) break;
	}
	heap_caps_free(mem);
	return rc;
}

#if CONFIG_UMTS_WIRED_REARM
/* The FACH allocation and bound Ethernet socket live for the whole boot.
 * Invalidate the capture metadata and every per-access decision. The next
 * datagram must start at Msg1 with a fresh timing fit and setup. */
static void reset_wired_access(void)
{
	relay_released=false;
	last_rx=0;
	fired=played=setup_valid=prepared=false;
	/* prepare_followup consumes this permission once per connection.
	 * Only a cleanly released wired relay can arm the next Setup Complete. */
	allow_complete=allow_relay && allow_packet;
	step=REQUEST;
	packet_hint=0;
	fach_pages=0;
	memset(&received_setup,0,sizeof received_setup);
	memset(pages,0,sizeof pages);
	memset(fach_t0,0,sizeof fach_t0);
	memset(decoder,0,sizeof *decoder);
	for (unsigned j=0;j<RACH_SLICES;j++) {
		heap_caps_free(slices[j]);
		slices[j]=NULL;
	}
}
#endif

static void wired_startup(void)
{
	if (ready_hash!=0x165ef720u) { P("AUTO_STOP hash\n"); return; }
	char *arm[]={"arm-relay"};
	if (!command(arm,1) || !allow_relay) { P("AUTO_STOP arm\n"); return; }
	for (;;) {
		P("AUTO_READY waiting for Ethernet\n");
		int n;
		do { n=lab_wired_prime(); } while (!n);
		if (n<0) { P("AUTO_STOP socket=%d\n",n); return; }
		P("AUTO_TRIGGER bytes=%d\n",n);
		int rc=prepare_request();
		struct acq_target target={0};
		if (!rc) rc=acquire_lab(&target);
		if (rc || target.slot>=61440 || target.slot%24!=21) {
			P("AUTO_STOP acquisition=%d\n",rc);
			return;
		}
		P("AUTO_VERIFIED origin=%u slot=%u stack=%u\n",target.origin,target.slot,
		  (unsigned)uxTaskGetStackHighWaterMark(NULL));
		run_request(target.tick,target.slot);
#if CONFIG_UMTS_WIRED_REARM
		if (!relay_released) break;
		reset_wired_access();
		P("AUTO_REARM internal=%u psram=%u stack=%u\n",
		  (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL|MALLOC_CAP_8BIT),
		  (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM),
		  (unsigned)uxTaskGetStackHighWaterMark(NULL));
#else
		break;
#endif
	}
	P("AUTO_STOP fired=%d stack=%u\n",fired,(unsigned)uxTaskGetStackHighWaterMark(NULL));
}
#endif

static int no_sim(const char *s,size_t len) { (void)s; (void)len; return -1; }
static bool empty(void) { return false; }
static const char *clear(void) { return "no SIM"; }
static void worker(void *arg)
{
	(void)arg;
	P("Reset reason %u previous PR stage %08x\n",(unsigned)esp_reset_reason(),(unsigned)progress);
	progress=0;
	/* Dry generation before radio allocation. Free the whole temporary
	 * buffer before bringing up the DMA ring. */
	uint32_t *scratch=malloc(PRACH_WORDS*sizeof(*scratch));
	if (scratch && !prach_chips(PSC,CODE,SIG,chips) &&
	    prach_render(chips,AMP,scratch,PRACH_WORDS)==PRACH_WORDS)
		ready_hash=checksum(scratch,PRACH_WORDS);
	free(scratch);
	int rc=esp_sdr_init();
	if (!rc) rc=esp_sdr_set_freq(DL);
	if (!rc) rc=esp_sdr_rx_set_lpf(0);
	if (!rc) rc=esp_sdr_rx_set_gain(10);
	if (!rc) rc=esp_sdr_tx_set_gain(0);
#ifdef UMTS_WIRED_RELAY
	if (!rc) rc=lab_wired_start();
#endif
	P("S31 PRACH RX init=%d hash=%08x\n",rc,(unsigned)ready_hash);
	if (rc) { vTaskDelete(NULL); return; }
#if CONFIG_UMTS_WIRED_AUTONOMOUS
	wired_startup();
	lab_wired_close();
	vTaskDelete(NULL);
	return;
#endif
	static const struct lab_shell shell={"S31 PRACH 1",no_sim,empty,clear,command};
	lab_shell_run(&shell);
}
void app_main(void)
{
	const uart_config_t config = {
		.baud_rate=115200, .data_bits=UART_DATA_8_BITS, .parity=UART_PARITY_DISABLE,
		.stop_bits=UART_STOP_BITS_1, .flow_ctrl=UART_HW_FLOWCTRL_DISABLE,
		.source_clk=UART_SCLK_DEFAULT
	};
	ESP_ERROR_CHECK(uart_driver_install(UART_NUM_0,256,0,0,NULL,0));
	ESP_ERROR_CHECK(uart_param_config(UART_NUM_0,&config));
	ESP_ERROR_CHECK(uart_set_pin(UART_NUM_0,U0TXD_GPIO_NUM,U0RXD_GPIO_NUM,-1,-1));
#if CONFIG_UMTS_WIRED_AUTONOMOUS
	/* SI reassembly and the BCH Viterbi decoder share this task stack. */
	const unsigned stack=16384;
#else
	const unsigned stack=6144;
#endif
	xTaskCreatePinnedToCore(worker,"prach",stack,NULL,5,NULL,1);
}
