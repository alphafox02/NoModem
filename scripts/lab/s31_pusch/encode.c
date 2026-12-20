/* SPDX-License-Identifier: AGPL-3.0-or-later */
#include <assert.h>
#include <complex.h>
#include <stdio.h>
#include <fftw3.h>
#include "s3_lte_attach.h"
#include "msg3_real_encode.c"

static size_t capacity[3] = {10580, 10580, 10580};
static uint32_t *banks[3];
static uint32_t scratch[15360], expected[3][5717];
static bool pending;
uint32_t *esp_sdr_rx_capture_scratch(size_t *words)
{
	*words = ARRAY_SIZE(scratch);
	return scratch;
}
static uint32_t scratch_epoch; /* a receive-ring calibration bumps it on the board */
uint32_t esp_sdr_rx_capture_scratch_epoch(void)
{
	return scratch_epoch;
}
static cf_t row[1024];
static fftwf_plan fft;

uint32_t *esp_sdr_tx_loop_buf(int i, size_t *count)
{
	assert(i >= 0 && i < 3);
	*count = capacity[i];
	return banks[i];
}

/* This test exercises the streaming precoder. It must never take the fallback DFT path. */
int dft_ctx_init(dft_ctx_t *ctx, int n) { abort(); }
void dft_run(dft_ctx_t *ctx, const cplxf *in, cplxf *out, int inv) { abort(); }
int sdr_phy_worker_start(void) { return 0; }
void sdr_phy_worker_submit(void (*fn)(void *), void *arg)
{
	assert(!pending);
	pending = true;
	fn(arg);
}
bool sdr_phy_worker_submit_if_idle(void (*fn)(void *), void *arg)
{
	if (pending) return false;
	sdr_phy_worker_submit(fn, arg);
	return true;
}
bool sdr_phy_worker_try_join(void)
{
	bool joined = pending;
	pending = false;
	return joined;
}
void sdr_phy_worker_join(void) { assert(sdr_phy_worker_try_join()); }

/* Substitute FFTW for the ESP-DSP assembly, keeping its fixed-point input and output scale. */
void fft1024_fwd_sc16(int16_t *d)
{
	for (int j = 0; j < 1024; j++) row[j] = d[2*j] + I * d[2*j+1];
	fftwf_execute(fft);
	for (int j = 0; j < 1024; j++) {
		d[2*j] = lrintf(crealf(row[j]) / 1024);
		d[2*j+1] = lrintf(cimagf(row[j]) / 1024);
	}
}

/* The initial prediction uses process 0 and NDI 0. A fresh SRB1 block
 * must produce the same MAC bytes for the actual grant, including padding. */
static void check_setup_prediction(struct esp_sdr_pusch_allocation g)
{
	uint8_t pdcp[35] = {1, 2, 3}, predicted[157] = {0}, live[157];
	struct s3_lte_srb1_tx tx = {.pdcp = pdcp, .length = sizeof(pdcp), .report_buffer = true};
	struct s3_lte_srb1_tb block;
	g.slot = 12; /* SR index 19, SR + 32 ms */
	g.rv = 1;
	assert(s3_lte_srb1_prepare(&tx, 0, 0, 0, predicted, sizeof(predicted), &block) == 35);
	for (unsigned process = 0; process < S3_LTE_FDD_UL_HARQ_PROCESSES; process++) {
		for (unsigned ndi = 0; ndi < 2; ndi++) {
			assert(!msg3_real_prerender(&g, predicted, sizeof(predicted), 125, 6400));
			assert(!s3_lte_srb1_grant(&tx, process, ndi));
			memset(live, 0xff, sizeof(live));
			assert(s3_lte_srb1_prepare(&tx, process, ndi, 0, live, sizeof(live), &block) == 35);
			assert(block.ndi == ndi && tx.submitted == 0);
			assert(msg3_real_recall(&g, live, sizeof(live), 125));
			msg3_real_stage_cancel();
		}
	}
	assert(!msg3_real_prerender(&g, predicted, sizeof(predicted), 125, 6400));
	assert(!msg3_real_recall(&g, live, sizeof(live), 126));
	assert(!msg3_real_prerender(&g, predicted, sizeof(predicted), 125, 6400));
	g.slot += 2;
	assert(!msg3_real_recall(&g, live, sizeof(live), 125));
}

int main(void)
{
	fft = fftwf_plan_dft_1d(1024, row, row, FFTW_FORWARD, FFTW_ESTIMATE);
	for (int i = 0; i < 3; i++) banks[i] = calloc(capacity[i], sizeof(uint32_t));
	struct esp_sdr_pusch_allocation g = {
		.pci = 1, .rnti = 0x1234, .rb_count = 45, .rb_start = 2, .bandwidth_prbs = 50,
	};
	uint8_t mac[ESP_SDR_PUSCH_STREAM_MAX_BYTES];
	for (unsigned i = 0; i < sizeof(mac); i++) mac[i] = 3 + 7 * i;
	assert(esp_sdr_pusch_block_size(&g) == 157);
	check_setup_prediction(g);
	for (int i = 0; i < 3; i++) {
		capacity[i] = 8000;
		int ret = esp_sdr_pusch_encode_staged(&g, mac, 157);
		if (ret == 0) ret = msg3_real_stage_begin(0);
		assert(ret == -ENOSPC);
		capacity[i] = 10580;
	}
	assert(msg3_real_prerender(&g, mac, 157, 0, 8192) == -ENOSPC);
	assert(!msg3_real_prerender(&g, mac, 157, 0, 6400));
	mac[7] ^= 1;
	assert(!msg3_real_recall(&g, mac, 157, 0));
	mac[7] ^= 1;
	assert(!msg3_real_recall(&g, mac, 157, 0));
	assert(!msg3_real_prerender(&g, mac, 157, 0, 6400));
	g.rb_start++;
	assert(!msg3_real_recall(&g, mac, 157, 0));
	g.rb_start--;
	assert(!msg3_real_prerender(&g, mac, 157, 0, 6400));
	scratch_epoch++; /* the scratch was overwritten after parking */
	assert(!msg3_real_recall(&g, mac, 157, 0));
	assert(!msg3_real_prerender(&g, mac, 157, 0, 6400));
	msg3_real_stage_cancel();
	assert(!msg3_real_recall(&g, mac, 157, 0));
	for (int sf = 0; sf < 10; sf++) {
		for (int rv = 0; rv < 4; rv++) {
			g.slot = 2 * sf;
			g.rv = rv;
			g.n_dmrs = 0;
			for (int i = 0; i < 3; i++) memset(banks[i], 0xff, capacity[i] * sizeof(uint32_t));
			assert(!esp_sdr_pusch_encode_staged(&g, mac, 157));
			assert(!msg3_real_stage_begin(0));
			assert(!msg3_real_stage_finish());
			for (int i = 0; i < 3; i++)
				memcpy(expected[i], banks[i], lte_ul_dac_counts[i] * sizeof(uint32_t));
			msg3_real_stage_cancel();
			assert(!msg3_real_prerender(&g, mac, 157, 0, 6400));
			struct esp_sdr_pucch1a_config sr = {
				.pci = 1, .bandwidth_prbs = 50, .cqi_prbs = 1, .delta_shift = 1,
				.subframe = (sf + 8) % 10,
			};
			size_t counts[3];
			assert(!esp_sdr_pucch1a_stage(&sr, false, 0, counts));
			/* Simulate destructive compaction plus a batch of control captures. */
			for (int i = 0; i < 3; i++) memset(banks[i], 0xaa, capacity[i] * sizeof(uint32_t));
			memset(scratch, 0x55, 6400 * sizeof(uint32_t));
			assert(msg3_real_recall(&g, mac, 157, 0));
			for (int i = 0; i < 3; i++)
				assert(!memcmp(expected[i], banks[i], lte_ul_dac_counts[i] * sizeof(uint32_t)));
			for (int i = 0; i < 6400; i++) assert(scratch[i] == 0x55555555);
			assert(!msg3_real_stage_set_dmrs(sf % 8));
			const uint32_t gap[14] = {0};
			for (int i = 0; i < 3; i++) {
				size_t n = lte_ul_dac_counts[i];
				for (size_t j = 0; j < n; j++) assert(banks[i][j] < (1U << 20));
				if (i) assert(fwrite(gap, 4, 14, stdout) == 14);
				assert(fwrite(banks[i], 4, n, stdout) == n);
			}
			msg3_real_stage_cancel();
		}
	}
	fftwf_destroy_plan(fft);
	for (int i = 0; i < 3; i++) free(banks[i]);
}
