/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * ESP32-S31 receive: a continuous 8-bit I/Q ring, and the S3 capture API (bursts, spans) on top of it.
 *
 * The modem diagnostic bus carries the receiver's 80 MS/s samples. Its I[9:2] and Q[9:2] lines leave on 16 pads
 * (output only, nothing external) and come back through the GPIO matrix into PARLIO RX, which samples them at
 * 16 or 40 MHz (PLL_F160M / 10 or / 4: every 5th or 2nd bus sample, no filter, as the S3's dump engine at those
 * rates) into a DMA ring of 16-bit words: Q[9:2] low byte, I[9:2] high byte. Read as I = low byte, Q = high byte
 * that is the spectrum the right way round (the bus is spectrally inverted). The sampling clock starts in one of
 * two phases against the bus; a start is kept only when the ring matches a dump-engine shot bit for bit.
 *
 * Timing: the CPU clock and the sampling clock come from the same crystal (20 CPU cycles a sample at 16 MS/s and
 * 320 MHz), so a sample's index is a linear function of the cycle counter. The offset is taken per core from the
 * moment a DMA node completes (polled with interrupts off) and checked against the DMA at every capture.
 * A capture is a copy out of the ring into the bank, chasing the DMA, in the S3's word format (I 19:10, Q 9:0).
 */

#include <errno.h>
#include <stdlib.h>
#include <string.h>

#include "driver/gpio.h"
#include "driver/parlio_rx.h"
#include "esp_heap_caps.h"
#include "esp_rom_gpio.h"
#include "soc/ahb_dma_struct.h"
#include "soc/axi_dma_struct.h"

#include "sdkconfig.h"
#include "s31_priv.h"

/* DMA nodes: the largest 4-byte multiple the driver uses; EOF on every node, so the ring is whole nodes. */
#define NODE_BYTES    4092U
#define RING_NODES    16U
#define RING_BYTES    (NODE_BYTES * RING_NODES)
#define RING_SAMPLES  (RING_BYTES / 2U)
#define NODE_SAMPLES  (NODE_BYTES / 2U)
/* Samples a capture stays behind the computed DMA head (burst and FIFO delay). */
#define HEAD_MARGIN   32U
/* A sample older than this behind the head may be overwritten while it is copied. */
#define RING_SAFE     (RING_SAMPLES - 2U * NODE_SAMPLES)

/* Calibration: one dump shot of DUMP_N bus samples, compared with the ring at the capture stride. */
#define DUMP_N        511U
#define CAL_WINDOW    8192U
#define CAL_STARTS    40

/* Pads and diag lines of the 16 lanes: lanes 0-7 = Q[9:2] (diag 12-19), lanes 8-15 = I[9:2] (diag 2-9). */
static const uint8_t lane_diag[16] = {12, 13, 14, 15, 16, 17, 18, 19, 2, 3, 4, 5, 6, 7, 8, 9};
static int lane_pad[16];

/* CONFIG_ESP_SDR_S31_PADS: 16 comma-separated output-capable GPIOs. */
static int pads_parse(void)
{
	const char *p = CONFIG_ESP_SDR_S31_PADS;

	for (int k = 0; k < 16; k++) {
		char *end;
		const long v = strtol(p, &end, 10);

		if (end == p || !GPIO_IS_VALID_OUTPUT_GPIO(v)) return -EINVAL;
		lane_pad[k] = (int)v;
		p = end;
		while (*p == ' ' || *p == ',') p++;
	}
	return *p == '\0' ? 0 : -EINVAL;
}

static int diag_signal(unsigned int line)
{
	/* hp_probe_out 0-7 = 118.., 8-15 = 204..; lcd_data_out 0-15 = 154.. (GPIO matrix output signals) */
	return line < 8U ? 118 + (int)line : line < 16U ? 204 + (int)(line - 8U) : 154 + (int)(line - 16U);
}

static uint16_t *ring;
static parlio_rx_unit_handle_t unit;
static parlio_rx_delimiter_handle_t delimiter;
static uint32_t unit_hz; /* the sample rate the unit was made for */
static bool unit_enabled;
static uint32_t scratch_epoch; /* ring_matches writes into the capture scratch */
static enum esp_sdr_rate ring_rate = (enum esp_sdr_rate)-1;
static enum esp_sdr_rate calibrated_rate = (enum esp_sdr_rate)-1;
static uint32_t cyc_per_sample;
static volatile uint32_t *eof_reg;

/* Per core: the sample index at cycle c is s0 + (c - c0) / cyc_per_sample. */
static struct {
	uint64_t c0, s0;
	bool valid;
} timing[CONFIG_FREERTOS_NUMBER_OF_CORES];

uint32_t esp_sdr_rx_rate_hz(enum esp_sdr_rate rate)
{
	switch (rate) {
	case ESP_SDR_RATE_40MSPS:
		return 40000000U;
	case ESP_SDR_RATE_16MSPS:
		return 16000000U;
	default:
		return 0U; /* 80 MS/s: beyond PARLIO's 16-lane rate */
	}
}

static bool in_sram(uint32_t a)
{
	return a >= SOC_DRAM_LOW && a < SOC_DRAM_HIGH;
}

/* The DMA channel filling the ring: the one whose last completed descriptor points into it (5 AHB, 3 AXI). */
static volatile uint32_t *find_eof_reg(void)
{
	for (int k = 0; k < 8; k++) {
		volatile uint32_t *r = k < 5 ? &AHB_DMA.channel[k].in.in_suc_eof_des_addr.val
					     : &AXI_DMA.in[k - 5].conf.in_suc_eof_des_addr.val;
		const uint32_t d = *r;

		if (!in_sram(d)) continue;
		const uint32_t buf = ((volatile uint32_t *)d)[1];

		if (buf >= (uint32_t)(uintptr_t)ring && buf < (uint32_t)(uintptr_t)ring + RING_BYTES) return r;
	}
	return NULL;
}

/* End of the last completed node, in samples from the ring start (0 when unknown). */
static uint32_t eof_end_sample(void)
{
	const uint32_t d = *eof_reg;

	if (!in_sram(d)) return 0;
	const uint32_t buf = ((volatile uint32_t *)d)[1];
	const uint32_t len = (((volatile uint32_t *)d)[0] >> 12) & 0xfffU;

	return (buf - (uint32_t)(uintptr_t)ring + len) / 2U % RING_SAMPLES;
}

/* Per-core timing from the next node completion: poll with interrupts off (at most one node, 128 us at 16 MS/s). */
static int timing_take(void)
{
	const int core = esp_cpu_get_core_id();
	sdr_irq_state_t irq;
	uint32_t d0;
	uint64_t c, limit;

	if (eof_reg == NULL) eof_reg = find_eof_reg();
	if (eof_reg == NULL) return -EIO;
	irq = sdr_irq_mask();
	d0 = *eof_reg;
	limit = sdr_cycles64() + 3ULL * NODE_SAMPLES * cyc_per_sample;
	do {
		c = sdr_cycles64();
	} while (*eof_reg == d0 && c < limit);
	sdr_irq_restore(irq);
	if (c >= limit) return -ETIMEDOUT;
	timing[core].c0 = c;
	timing[core].s0 = eof_end_sample();
	timing[core].valid = true;
	return 0;
}

static uint64_t index_at(int core, uint64_t cycle)
{
	return timing[core].s0 + (cycle - timing[core].c0) / cyc_per_sample;
}

static uint64_t cycle_of(int core, uint64_t index)
{
	return timing[core].c0 + (index - timing[core].s0) * cyc_per_sample;
}

/* Samples the head computed from this core's timing is past the end of the DMA's last completed node, in
 * (-RING_SAMPLES / 2, RING_SAMPLES / 2]. */
static int32_t head_lead(int core)
{
	const uint64_t head = index_at(core, sdr_cycles64());
	const uint32_t end = eof_end_sample();
	int32_t d = (int32_t)((head % RING_SAMPLES + RING_SAMPLES - end) % RING_SAMPLES);

	return d > (int32_t)(RING_SAMPLES / 2U) ? d - (int32_t)RING_SAMPLES : d;
}

/* The DMA agrees with this core's timing: its last node ended at most a node before the computed head. The timing
 * is taken a little after a node ends (poll latency), so the head may also be a few samples short of it. */
static bool timing_holds(int core, int32_t *lead)
{
	*lead = head_lead(core);
	return *lead >= -(int32_t)HEAD_MARGIN && *lead <= (int32_t)(NODE_SAMPLES + HEAD_MARGIN);
}

static int timing_ready(int *core)
{
	int32_t lead;

	*core = esp_cpu_get_core_id();
	if (timing[*core].valid && timing_holds(*core, &lead)) return 0;
	if (timing[*core].valid) {
		SDR_LOGE("receive timing lost on core %d (head %ld samples past the DMA): taken again", *core,
			 (long)lead);
	}
	return timing_take();
}

/* Ring word -> receive word: I = low byte, Q = high byte, as 10-bit fields (I 19:10, Q 9:0). */
static ALWAYS_INLINE uint32_t rx_word(uint16_t v)
{
	return ((uint32_t)(v & 0xffU) << 12) | ((uint32_t)(v >> 8) << 2);
}

static void convert(uint32_t *dst, uint32_t pos, uint32_t n)
{
	while (n != 0U) {
		const uint32_t run = MIN(n, RING_SAMPLES - pos);
		const uint16_t *src = ring + pos;

		for (uint32_t j = 0; j < run; j++) dst[j] = rx_word(src[j]);
		dst += run;
		n -= run;
		pos = (pos + run) % RING_SAMPLES;
	}
}

/* Copy samples [first, first + n) into dst as they arrive; -EIO if the DMA overtook the copy. */
static int chase(int core, uint64_t first, uint32_t n, uint32_t *dst)
{
	const uint64_t deadline = cycle_of(core, first + n + 4U * NODE_SAMPLES);
	uint32_t done = 0;

	while (done < n) {
		const uint64_t now = sdr_cycles64();
		const uint64_t head = index_at(core, now) - HEAD_MARGIN;

		if (head <= first + done) {
			if (now > deadline) return -ETIMEDOUT;
			continue;
		}
		if (head - (first + done) > RING_SAFE) return -EIO;
		const uint32_t k = (uint32_t)MIN(head - (first + done), (uint64_t)(n - done));

		convert(dst + done, (uint32_t)((first + done) % RING_SAMPLES), k);
		done += k;
	}
	/* The last run was read while the DMA moved on: it must not have come round to it. */
	return index_at(core, sdr_cycles64()) - first > RING_SAFE + n ? -EIO : 0;
}

/* The first sample at or after at_cycle; a past or zero at_cycle starts at the head. */
static uint64_t first_index(int core, uint64_t at_cycle)
{
	const uint64_t now = sdr_cycles64();
	const uint64_t head = index_at(core, now);

	if (at_cycle <= now) return head;
	return index_at(core, at_cycle + cyc_per_sample - 1U);
}

/* t0 as the S3 reports it: ESP_SDR_RX_LAG's trigger latency before the first sample. */
static uint64_t t0_of(int core, uint64_t first)
{
	return cycle_of(core, first) - (uint64_t)7500U * SDR_CYCLES_PER_US / 1000U;
}

static int rate_ready(enum esp_sdr_rate rate)
{
	if (esp_sdr_rx_rate_hz(rate) == 0U) return -EINVAL;
	return rate == ring_rate ? 0 : s31_ring_start(rate);
}

int esp_sdr_rx_capture_into_at(enum esp_sdr_rate rate, size_t count, uint32_t *dst,
			       struct esp_sdr_rx_burst *burst, uint64_t at_cycle, uint32_t max_wait_us,
			       uint64_t *t0_out)
{
	int core, ret;
	uint64_t first;
	const uint64_t now = sdr_cycles64();
	uint32_t *into = dst != NULL ? dst : S31_BANK0;

	if (esp_sdr_rx_rate_hz(rate) == 0U || count < ESP_SDR_SAMPLES_MIN || count > ESP_SDR_SAMPLES_MAX) {
		return -EINVAL;
	}
	if (at_cycle > now && at_cycle - now > (uint64_t)max_wait_us * SDR_CYCLES_PER_US) return -EINVAL;
	sdr_mutex_lock(&s31_lock);
	if (!esp_sdr_ready) {
		ret = -EAGAIN;
		goto out;
	}
	ret = rate_ready(rate);
	if (ret == 0) ret = timing_ready(&core);
	if (ret != 0) goto out;
	first = first_index(core, at_cycle);
	ret = chase(core, first, (uint32_t)count, into);
	if (ret == 0) {
		burst->words = into;
		burst->count = count;
		if (t0_out != NULL) *t0_out = t0_of(core, first);
	}
out:
	sdr_mutex_unlock(&s31_lock);
	return ret;
}

int esp_sdr_rx_capture_at(enum esp_sdr_rate rate, size_t count, struct esp_sdr_rx_burst *burst,
			  uint64_t at_cycle, uint32_t max_wait_us, uint64_t *t0_out)
{
	return esp_sdr_rx_capture_into_at(rate, count, NULL, burst, at_cycle, max_wait_us, t0_out);
}

uint32_t *esp_sdr_rx_burst_words(void)
{
	return S31_BANK0;
}

/* The third span bank (s31_bank2, .bss) doubles as the grant-capture scratch: a grant captured here leaves the
 * staged uplink in the TX window untouched. Free whenever no full-subframe span capture is in flight. */
uint32_t *esp_sdr_rx_capture_scratch(size_t *words)
{
	if (words != NULL) *words = S31_BANK_WORDS;
	return S31_BANK2;
}

uint32_t esp_sdr_rx_capture_scratch_epoch(void)
{
	return scratch_epoch;
}

int esp_sdr_rx_capture_span_at(enum esp_sdr_rate rate, size_t count, uint64_t at_cycle,
			       uint32_t max_wait_us, esp_sdr_rx_span_fn_t fn, void *user,
			       struct esp_sdr_rx_span *span)
{
	static uint32_t *const bank[ESP_SDR_RX_SPAN_BANKS] = {S31_BANK0, S31_BANK1, S31_BANK2};
	const uint64_t now = sdr_cycles64();
	int core, ret;
	uint64_t first;

	if (esp_sdr_rx_rate_hz(rate) == 0U || count < ESP_SDR_SAMPLES_MIN || count > ESP_SDR_RX_SPAN_MAX) {
		return -EINVAL;
	}
	if (at_cycle > now && at_cycle - now > (uint64_t)max_wait_us * SDR_CYCLES_PER_US) return -EINVAL;
	sdr_mutex_lock(&s31_lock);
	if (!esp_sdr_ready) {
		ret = -EAGAIN;
		goto out;
	}
	ret = rate_ready(rate);
	if (ret == 0) ret = timing_ready(&core);
	if (ret != 0) goto out;
	first = first_index(core, at_cycle);
	span->segs = 0;
	span->count = 0;
	span->late = 0;
	span->t0 = t0_of(core, first);
	for (unsigned int k = 0; k < ESP_SDR_RX_SPAN_BANKS && span->count < count; k++) {
		const uint32_t n = (uint32_t)MIN((size_t)S31_BANK_WORDS, count - span->count);

		ret = chase(core, first + span->count, n, bank[k]);
		if (ret != 0) break;
		span->seg[span->segs].words = bank[k];
		span->seg[span->segs].count = n;
		span->segs++;
		span->count += n;
		if (fn != NULL && span->count < count) fn(user, k);
	}
out:
	sdr_mutex_unlock(&s31_lock);
	return ret;
}

void esp_sdr_rx_span_copy(const struct esp_sdr_rx_span *span, size_t from, size_t count, uint32_t *out)
{
	for (unsigned int s = 0; s < span->segs && count != 0U; s++) {
		size_t n = span->seg[s].count;

		if (from >= n) {
			from -= n;
			continue;
		}
		n = MIN(n - from, count);
		memcpy(out, span->seg[s].words + from, n * sizeof(*out));
		out += n;
		count -= n;
		from = 0;
	}
}

/* Ring start and calibration */

/* The dump word's Q[9:2] | I[9:2] << 8, as the ring holds it. */
static uint16_t dump_ring_word(uint32_t d)
{
	return (uint16_t)(((d >> 12) & 0xffU) | (((d >> 2) & 0xffU) << 8));
}

/* Bus samples per ring sample. */
static unsigned int stride(enum esp_sdr_rate rate)
{
	return rate == ESP_SDR_RATE_40MSPS ? 2U : 5U;
}

/* A shot of the live signal, then the window of the ring that holds it (taken three nodes later, when the DMA
 * has surely written it). Check every decimation phase for a full bit-exact match. A prefix table keeps the
 * search linear even when many consecutive samples have the same value. */
static unsigned int ring_matches(enum esp_sdr_rate rate)
{
	const unsigned int step = stride(rate), cmp = (DUMP_N - step) / step;
	const uint32_t node_us = NODE_SAMPLES * 1000000U / esp_sdr_rx_rate_hz(rate);
	/* No heap here: once LTE has claimed its workspace the DRAM heap is too thin for a 16 KB scratch.
	 * The dump engine leaves the reference shot in S31_BANK0, and the
	 * ring snapshot goes in the top of the grant-capture scratch bank, which holds no span capture during
	 * calibration (the top CAL_WINDOW/2 words, clear of the grant region at the bank's base). */
	const uint32_t *shot = S31_BANK0;
	uint16_t *window = (uint16_t *)(S31_BANK2 + (S31_BANK_WORDS - CAL_WINDOW / 2U));
	uint16_t reference[DUMP_N / 2U];
	uint16_t prefix[DUMP_N / 2U];
	unsigned int best = 0;
	uint32_t end;

	scratch_epoch++;
	s31_dump_shot(DUMP_N);
	sdr_sleep_us(3U * node_us);
	end = eof_end_sample();
	for (unsigned int j = 0; j < CAL_WINDOW; j++) {
		window[j] = ring[(end + RING_SAMPLES - CAL_WINDOW + j) % RING_SAMPLES];
	}
	for (unsigned int p = 0; p < step; p++) {
		for (unsigned int j = 0; j < cmp; j++) {
			reference[j] = dump_ring_word(shot[p + step * j]);
		}
		prefix[0] = 0;
		for (unsigned int j = 1, n = 0; j < cmp; j++) {
			while (n != 0U && reference[j] != reference[n]) n = prefix[n - 1];
			if (reference[j] == reference[n]) n++;
			prefix[j] = (uint16_t)n;
		}
		for (unsigned int j = 0, n = 0; j < CAL_WINDOW; j++) {
			while (n != 0U && window[j] != reference[n]) n = prefix[n - 1];
			if (window[j] == reference[n]) n++;
			if (n == cmp) return cmp;
			if (n > best) best = n;
		}
	}
	return best;
}

/* Stop the ring but keep the unit, so a later warm restart allocates nothing: once the network stack is up, the
 * internal heap may not hold even the driver's small stash buffers. */
void s31_ring_pause(void)
{
	if (unit != NULL && unit_enabled) {
		(void)parlio_rx_soft_delimiter_start_stop(unit, delimiter, false);
		(void)parlio_rx_unit_disable(unit);
		unit_enabled = false;
	}
	eof_reg = NULL;
	ring_rate = (enum esp_sdr_rate)-1;
	memset(timing, 0, sizeof(timing));
}

void s31_ring_stop(void)
{
	if (unit == NULL) return;
	s31_ring_pause();
	(void)parlio_del_rx_delimiter(delimiter);
	(void)parlio_del_rx_unit(unit);
	unit = NULL;
	delimiter = NULL;
}

static int ring_start(enum esp_sdr_rate rate, bool warm)
{
	const uint32_t hz = esp_sdr_rx_rate_hz(rate);
	const unsigned int cmp = (DUMP_N - stride(rate)) / stride(rate);
	int ret;

	if (hz == 0U || (SDR_CYCLES_PER_US * 1000000U) % hz != 0U) return -EINVAL;
	if (pads_parse() != 0) {
		SDR_LOGE("CONFIG_ESP_SDR_S31_PADS: 16 output GPIOs expected");
		return -EINVAL;
	}
	const bool reuse = warm && unit != NULL && unit_hz == hz;
	if (reuse) s31_ring_pause();
	else s31_ring_stop();
	if (ring == NULL) {
		ring = heap_caps_aligned_alloc(64, RING_BYTES, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
		if (ring == NULL) return -ENOMEM;
	}
	/* 40 MS/s takes the 40 MHz filter; 16 MS/s keeps 20 MHz. */
	ret = s31_set_width(rate == ESP_SDR_RATE_40MSPS ? 40U : 20U);
	if (ret != 0) return ret;

	parlio_rx_unit_config_t ucfg = {
		.trans_queue_depth = 1,
		.max_recv_size = RING_BYTES,
		.dma_burst_size = 16,
		.data_width = 16,
		.clk_src = PARLIO_CLK_SRC_PLL_F160M,
		.exp_clk_freq_hz = hz,
		.clk_in_gpio_num = -1,
		.clk_out_gpio_num = -1,
		.valid_gpio_num = -1,
		.flags.free_clk = 1,
	};
	for (int k = 0; k < 16; k++) ucfg.data_gpio_nums[k] = lane_pad[k];
	parlio_rx_soft_delimiter_config_t dcfg = {
		.sample_edge = PARLIO_SAMPLE_EDGE_POS,
		.bit_pack_order = PARLIO_BIT_PACK_ORDER_LSB,
		.eof_data_len = NODE_BYTES,
		.timeout_ticks = 0,
	};
	if (!reuse) {
		if (parlio_new_rx_unit(&ucfg, &unit) != ESP_OK) return -EIO;
		if (parlio_new_rx_soft_delimiter(&dcfg, &delimiter) != ESP_OK) {
			(void)parlio_del_rx_unit(unit);
			unit = NULL;
			return -EIO;
		}
		unit_hz = hz;
	}
	REG_WRITE(S31_DIAG_EN, S31_DIAG_EN_IQ8);
	cyc_per_sample = SDR_CYCLES_PER_US * 1000000U / hz;

	unsigned int exact = 0;
	int starts = 0;

	while (exact != cmp && starts < CAL_STARTS) {
		starts++;
		s31_ring_pause();
		if (parlio_rx_unit_enable(unit, true) != ESP_OK) break;
		unit_enabled = true;
		for (int k = 0; k < 16; k++) {
			esp_rom_gpio_connect_out_signal(lane_pad[k], diag_signal(lane_diag[k]), false, false);
			(void)gpio_set_drive_capability(lane_pad[k], GPIO_DRIVE_CAP_3);
		}
		parlio_receive_config_t rcfg = {.delimiter = delimiter, .flags.partial_rx_en = 1};

		if (parlio_rx_unit_receive(unit, ring, RING_BYTES, &rcfg) != ESP_OK ||
		    parlio_rx_soft_delimiter_start_stop(unit, delimiter, true) != ESP_OK) {
			break;
		}
		if (warm) {
			/* The lane mapping passed its full check at this rate. Verify that DMA advances and take a new
			 * sample timestamp, since the restarted ring has a new relationship to the cycle counter. */
			sdr_sleep_us(2U * NODE_SAMPLES * 1000000U / hz);
			ret = timing_take();
			if (ret == 0) ring_rate = rate;
			else s31_ring_stop();
			return ret;
		}
		/* Fill past ring_matches' CAL_WINDOW before comparing a reference shot. */
		sdr_sleep_ms(1);
		eof_reg = find_eof_reg();
		exact = eof_reg != NULL ? ring_matches(rate) : 0U;
	}
	if (exact != cmp) {
		SDR_LOGE("receive ring at %lu MS/s: calibration failed (%u/%u after %d starts)",
			 (unsigned long)(hz / 1000000U), exact, cmp, starts);
		s31_ring_stop();
		return -EIO;
	}
	ring_rate = rate;
	calibrated_rate = rate;
	memset(timing, 0, sizeof(timing));
	SDR_LOGI("receive ring at %lu MS/s: %u/%u bit-exact after %d start(s)", (unsigned long)(hz / 1000000U),
		 exact, cmp, starts);
	return 0;
}

int s31_ring_start(enum esp_sdr_rate rate)
{
	calibrated_rate = (enum esp_sdr_rate)-1;
	return ring_start(rate, false);
}

int s31_ring_restart(enum esp_sdr_rate rate)
{
	return rate == calibrated_rate ? ring_start(rate, true) : s31_ring_start(rate);
}
