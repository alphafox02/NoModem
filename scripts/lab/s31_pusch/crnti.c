/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Run the connected downlink path with the S31 memory layout and an FFTW substitute. */
#include <assert.h>
#include "dl_cases.h"
#include <stdio.h>
#include <complex.h>
#include <fftw3.h>
#include "dl_rar.c"

static _Alignas(16) uint32_t banks[31744], scratch[15360];
static cf_t samples[15360], row[1024];
static uint32_t capture[16380];
static fftwf_plan fft;
uint64_t host_cycles;
static int16_t harq_soft[ESP_SDR_DL_HARQ_BYTES / sizeof(int16_t)];
enum { frame_count = dl_case_count * 10 * 4 };
static cf_t (*frames)[15360];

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

/* Gaussian noise, deterministic (xorshift and Box-Muller). */
static uint64_t noise_state = 0x9e3779b97f4a7c15ULL;
static float uniform(void)
{
	noise_state ^= noise_state << 13;
	noise_state ^= noise_state >> 7;
	noise_state ^= noise_state << 17;
	return ((float)(noise_state >> 40) + 0.5f) / 16777216.0f;
}

static cf_t gaussian(void)
{
	const float r = sqrtf(-2.0f * logf(uniform())), a = 2.0f * (float)M_PI * uniform();
	return r * cosf(a) + I * r * sinf(a);
}

/* The 16 MS/s, 10-bit capture of a 15.36 MS/s frame, with complex noise of the given power relative to the
 * frame's mean power (0: none). */
static void capture_frame(const cf_t *frame, float noise)
{
	float power = 0, peak = 0;
	for (int j = 0; j < 15360; j++) {
		samples[j] = frame[j];
		power += crealf(frame[j]) * crealf(frame[j]) + cimagf(frame[j]) * cimagf(frame[j]);
	}
	const float sigma = sqrtf(noise * power / 15360 / 2);
	if (noise > 0) {
		for (int j = 0; j < 15360; j++) samples[j] += sigma * gaussian();
	}
	for (int j = 0; j < 15360; j++) peak = fmaxf(peak, cabsf(samples[j]));
	assert(peak > 0);
	memset(banks, 0, sizeof(banks));
	for (int j = 0; j < 16000; j++) {
		int k = j * 24 / 25;
		float f = (j * 24 % 25) / 25.0f;
		cf_t z = (samples[k] * (1-f) + samples[(k+1) % 15360] * f) * (450 / peak);
		banks[200 + j] = ((lrintf(crealf(z)) & 1023U) << 10) | (lrintf(cimagf(z)) & 1023U);
	}
}

static bool payload_ok(const uint8_t *out, int len, const struct dl_case *c)
{
	if (len != c->bytes) return false;
	for (int j = 0; j < len; j++) assert(out[j] == (uint8_t)(j * 17 + 3));
	return true;
}

/* One block's four copies (rv 0, 1, 2, 3 as srsRAN numbers them) 8 ms apart, each with its own noise: the copy
 * whose decode first passes the CRC, or 4. */
static int first_decoded(int index, int sf, float noise, bool combine)
{
	const struct dl_case *c = &dl_cases[index];
	esp_sdr_dl_harq_set(combine ? harq_soft : NULL);
	int first = 4;
	for (int rv = 0; rv < 4; rv++) {
		host_cycles += sdr_us_to_cycles(8000);
		capture_frame(frames[index * 40 + sf * 4 + rv], noise);
		struct esp_sdr_dl_assignment a;
		uint8_t out[256];
		const int len = esp_sdr_dl_crnti_from_capture(banks, 16380, 192, sf, 0x47, out, sizeof(out), &a);
		if (a.format == 0) continue;	/* the DCI was lost in the noise */
		if (payload_ok(out, len, c) && first == 4) first = rv;
	}
	return first;
}

/* Soft combining: the same noisy copies decoded without and with it. Each copy alone, then each with the kept
 * soft bits of the earlier ones: more blocks pass by the fourth copy, and never one with wrong bytes (payload_ok). */
static int combining(void)
{
	/* 16QAM blocks, whose PDSCH fails before their aggregation-8 DCI does. */
	static const struct { int index; float noise; } runs[] = {{9, 2.0f}, {8, 3.0f}, {8, 5.0f}, {7, 5.0f}};
	int failed = 0, alone = 0, with = 0;
	esp_sdr_dl_crnti_set_fast(0);
	for (unsigned r = 0; r < sizeof(runs) / sizeof(runs[0]); r++) {
		int by[2][5] = {{0}};
		for (int trial = 0; trial < 60; trial++) {
			const int sf = trial % 10;
			for (int combine = 0; combine <= 1; combine++) {
				noise_state = 0x9e3779b97f4a7c15ULL + (uint64_t)(r * 1000 + trial);
				by[combine][first_decoded(runs[r].index, sf, runs[r].noise, combine)]++;
			}
		}
		printf("  %3d bytes, noise %.1f: blocks decoded within 4 copies %2d/60 alone, %2d/60 combined\n",
		       dl_cases[runs[r].index].bytes, runs[r].noise, 60 - by[0][4], 60 - by[1][4]);
		/* The first copy is never combined: both modes see it alike; combining never loses a block. */
		if (by[0][0] != by[1][0] || by[1][4] > by[0][4]) failed++;
		alone += 60 - by[0][4];
		with += 60 - by[1][4];
	}
	struct esp_sdr_dl_harq_stats stats;
	esp_sdr_dl_harq_stats(&stats);
	printf("  %d blocks alone, %d combined; %u copies combined, %u blocks recovered by combining\n", alone, with,
	       (unsigned)stats.combined, (unsigned)stats.recovered);
	return failed + (with < alone + 100);
}

/* The kept copy is used only by its own block: by its next copy, not by a new block (rv 0) or after the window. */
static int combining_scope(void)
{
	enum { index = 8 };	/* 193 bytes, 16QAM, process 0 */
	static const struct { int rv; uint32_t gap_us; bool used; const char *name; } steps[] = {
		{1, 8000, true, "rv 1 copy 8 ms later"},
		{0, 8000, false, "rv 0 (a new block)"},
		{2, ESP_SDR_DL_HARQ_MS * 1000U + 1000U, false, "rv 2 after the window"},
	};
	const struct dl_case *c = &dl_cases[index];
	int failed = 0;
	for (unsigned i = 0; i < sizeof(steps) / sizeof(steps[0]); i++) {
		struct esp_sdr_dl_harq_stats before, after;
		struct esp_sdr_dl_assignment a;
		uint8_t out[256];
		int len = 0;
		esp_sdr_dl_harq_set(harq_soft);
		/* A copy whose DCI is found but whose block fails its CRC: kept. */
		for (int tries = 0; tries < 20 && len != -EBADMSG; tries++) {
			host_cycles += sdr_us_to_cycles(8000);
			capture_frame(frames[index * 40], 6.0f);
			len = esp_sdr_dl_crnti_from_capture(banks, 16380, 192, 0, 0x47, out, sizeof(out), &a);
		}
		if (len != -EBADMSG) {
			printf("  scope: no failed copy to keep (len %d)\n", len);
			return 1;
		}
		esp_sdr_dl_harq_stats(&before);
		host_cycles += sdr_us_to_cycles(steps[i].gap_us);
		capture_frame(frames[index * 40 + steps[i].rv], 0);
		len = esp_sdr_dl_crnti_from_capture(banks, 16380, 192, 0, 0x47, out, sizeof(out), &a);
		esp_sdr_dl_harq_stats(&after);
		const bool used = after.combined != before.combined;
		if (used != steps[i].used || !payload_ok(out, len, c)) {
			printf("  scope: %s: combined %d, len %d\n", steps[i].name, used, len);
			failed++;
		}
	}
	printf("  scope: kept soft bits used only by the next copies of their own block: %s\n",
	       failed ? "FAILED" : "ok");
	return failed;
}

int main(void)
{
	fft = fftwf_plan_dft_1d(1024, row, row, FFTW_FORWARD, FFTW_ESTIMATE);
	esp_sdr_dl_set_ports(1);
	frames = malloc(sizeof(*frames) * frame_count);
	assert(frames && fread(frames, sizeof(*frames), frame_count, stdin) == frame_count);
	int ok = 0;
	const int total = dl_case_count * 10 * 4 * 2;
	for (int i = 0; i < total / 2; i++) {
		const int sf = i / 4 % 10, rv = i % 4, index = i / 40;
		const struct dl_case *c = &dl_cases[index];
		capture_frame(frames[i], 0);
		/* Each mode receives its own capture. A backend may reuse the samples during turbo decoding. */
		memcpy(capture, banks, sizeof(capture));
		for (int fast = 0; fast <= 1; fast++) {
			memcpy(banks, capture, sizeof(capture));
			esp_sdr_dl_crnti_set_fast(fast ? ESP_SDR_DL_CRNTI_EXACT : 0);
			struct esp_sdr_dl_assignment a;
			uint8_t out[256];
			int len = esp_sdr_dl_crnti_from_capture(banks, 16380, 192, sf, 0x47, out, sizeof(out), &a);
			if (len != c->bytes) {
				if (!fast && rv == 0) fprintf(stderr, "sf=%d bytes=%d len=%d cfi=%d format=%d prbs=%d rv=%d\n",
					sf, c->bytes, len, a.cfi, a.format, a.nprb, a.rv);
				continue;
			}
			assert(a.format == ESP_SDR_DL_DCI_1 && a.rv == rv && a.harq_pid == index % 8);
			/* A prefix of the transmitted repetition can also pass the DCI CRC. */
			assert(a.nprb == c->prbs && a.cce == 0);
			assert(a.aggregation == 1 || a.aggregation == 2 || a.aggregation == 4 || a.aggregation == 8);
			for (int j = 0; j < len; j++) assert(out[j] == (uint8_t)(j * 17 + 3));
			ok++;
		}
	}
	printf("S31 DCI 1 + PDSCH %d/%d CRC and payload checks passed\n", ok, total);
	puts("S31 PDSCH HARQ soft combining:");
	const int failed = combining() + combining_scope();
	fftwf_destroy_plan(fft);
	free(frames);
	return ok != total || failed;
}
