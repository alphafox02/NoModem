/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Run the connected downlink path with the S31 memory layout and an FFTW substitute. */
#include <assert.h>
#include <stdio.h>
#include <complex.h>
#include <fftw3.h>
#include "dl_rar.c"

static _Alignas(16) uint32_t banks[31744], scratch[15360];
static cf_t samples[15360], row[1024];
static fftwf_plan fft;

uint32_t *esp_sdr_rx_capture_scratch(size_t *n) { *n = ARRAY_SIZE(scratch); return scratch; }
uint32_t *esp_sdr_rx_burst_words(void) { return banks; }
uint32_t *esp_sdr_tx_loop_buf(int i, size_t *n) { *n = 10580; return banks + i * *n; }
int sdr_phy_worker_start(void) { return 0; }
bool sdr_phy_worker_submit_if_idle(void (*fn)(void *), void *arg) { fn(arg); return true; }
void sdr_phy_worker_join(void) {}
void fft1024_fwd(float *d) { abort(); }
void fft1024_fwd_sc16(int16_t *d)
{
	for (int j = 0; j < 1024; j++) row[j] = d[2*j] + I * d[2*j+1];
	fftwf_execute(fft);
	for (int j = 0; j < 1024; j++) {
		d[2*j] = lrintf(crealf(row[j]) / 1024);
		d[2*j+1] = lrintf(cimagf(row[j]) / 1024);
	}
}

int main(void)
{
	fft = fftwf_plan_dft_1d(1024, row, row, FFTW_FORWARD, FFTW_ESTIMATE);
	esp_sdr_dl_set_ports(1);
	int ok = 0;
	for (int i = 0; i < 80; i++) {
		const int sf = i / 4 % 10, rv = i % 4, large = i >= 40;
		assert(fread(samples, sizeof(samples), 1, stdin) == 1);
		memset(banks, 0, sizeof(banks));
		float peak = 0;
		for (int j = 0; j < 15360; j++) peak = fmaxf(peak, cabsf(samples[j]));
		assert(peak > 0);
		for (int j = 0; j < 16000; j++) {
			int k = j * 24 / 25;
			float f = (j * 24 % 25) / 25.0f;
			cf_t z = (samples[k] * (1-f) + samples[(k+1) % 15360] * f) * (450 / peak);
			banks[200 + j] = ((lrintf(crealf(z)) & 1023U) << 10) | (lrintf(cimagf(z)) & 1023U);
		}
		for (int fast = 0; fast <= 1; fast++) {
			esp_sdr_dl_crnti_set_fast(fast ? ESP_SDR_DL_CRNTI_EXACT : 0);
			struct esp_sdr_dl_assignment a;
			uint8_t out[128];
			int len = esp_sdr_dl_crnti_from_capture(banks, 16380, 192, sf, 0x47, out, sizeof(out), &a);
			if (len != (large ? 51 : 7)) {
				if (!fast && rv == 0) fprintf(stderr, "sf=%d large=%d len=%d cfi=%d format=%d prbs=%d rv=%d\n",
					sf, large, len, a.cfi, a.format, a.nprb, a.rv);
				continue;
			}
			assert(a.format == ESP_SDR_DL_DCI_1 && a.rv == rv && a.harq_pid == large);
			/* A prefix of the transmitted repetition can also pass the DCI CRC. */
			assert(a.nprb == (large ? 6 : 3) && a.cce == 0);
			assert(a.aggregation == 1 || a.aggregation == 2 || a.aggregation == 4 || a.aggregation == 8);
			for (int j = 0; j < len; j++) assert(out[j] == (uint8_t)(j * 17 + 3));
			ok++;
		}
	}
	fftwf_destroy_plan(fft);
	printf("S31 DCI 1 + PDSCH %d/160 CRC and payload checks passed\n", ok);
	return ok != 160;
}
