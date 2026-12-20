/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Inject symbol-zero FFT bins to isolate the feedback workspace and PHICH decisions. */
#include <assert.h>
#include <stdio.h>
#include "dl_rar.c"

static _Alignas(16) uint32_t bank[15360], burst[4900];
static int16_t bins[2 * NFFT];
static size_t available;
static bool borrowed;

uint32_t *esp_sdr_rx_capture_scratch(size_t *words)
{
	*words = available;
	return bank;
}
uint32_t *esp_sdr_rx_burst_words(void) { return burst; }
bool sdr_phy_worker_submit_if_idle(void (*fn)(void *), void *arg) { return false; }
void sdr_phy_worker_join(void) { abort(); }
void fft1024_fwd(float *d) { abort(); }
void fft1024_fwd_sc16(int16_t *d)
{
	assert(((uintptr_t)d & 15U) == 0);
	borrowed = (uintptr_t)d - (uintptr_t)bank < sizeof(bank);
	memcpy(d, bins, sizeof(bins));
}

static void put(int k, float re, float im)
{
	int bin = k < 300 ? NFFT - 300 + k : k - 300 + 1;
	bins[2 * bin] = lroundf(128 * re);
	bins[2 * bin + 1] = lroundf(128 * im);
}

/* Single port, RB 2 and DMRS field 0 (PHICH group 2, sequence 0). */
static void feedback_grid(unsigned sf, int ack)
{
	memset(bins, 0, sizeof(bins));
	cplxf ref[NCRS];
	int kp[NCRS];
	float tmp[2 * (MAXPRB + NCRS)];
	crs_ref(2 * sf, 0, 0, ref, kp, tmp);
	for (int i = 0; i < NCRS; i++) put(kp[i], crealf(ref[i]), cimagf(ref[i]));
	if (ack < 0) return;
	srsran_sequence_state_t seq;
	srsran_sequence_state_init(&seq, (sf + 1) * (2 * PCI + 1) * 512 + PCI);
	srsran_sequence_state_gen_f(&seq, ack ? -1.f : 1.f, tmp, 12);
	static const uint16_t regs[7][3] = CELL_PHICH_REGS;
	for (int r = 0; r < 3; r++) {
		int k[4];
		pdcch_reg_res(regs[2][r], 0, k);
		for (int i = 0; i < 4; i++) put(k[i], tmp[4*r+i], tmp[4*r+i]);
	}
}

int main(void)
{
	esp_sdr_dl_set_ports(1);
	assert(!pusch_arena_init());
	for (int sf = 0; sf < 10; sf++) {
		for (int ack = -1; ack <= 1; ack++) {
			feedback_grid(sf, ack);
			float reference;
			available = 6400; /* No room past the capture. Exercise the fallback. */
			int result = esp_sdr_phich_ack(bank, 6400, 0, sf, 2, &reference);
			assert(!borrowed && result == (ack < 0 ? -ENOMSG : ack));
			available = ARRAY_SIZE(bank);
			for (int i = 0; i < 3; i++) {
				int n = (int[]){4650, 6400, 4900}[i];
				memset(bank, 0x55, sizeof(bank));
				pusch_arena_reset();
				uint8_t *marker = pusch_arena_alloc(16);
				memset(marker, 0x33, 16);
				float correlation;
				int got = esp_sdr_phich_ack(i == 2 ? burst : bank, n, 0, sf, 2, &correlation);
				assert(borrowed && got == result && correlation == reference);
				for (int j = 0; j < n; j++) assert(bank[j] == 0x55555555);
				assert(pusch_arena_alloc(16) == marker + 16);
				for (int j = 0; j < 16; j++) assert(marker[j] == 0x33);
			}
		}
	}
	puts("S31 PHICH 90/90 workspace and ACK, NACK, missing-signal checks passed");
}
