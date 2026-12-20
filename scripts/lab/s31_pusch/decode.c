/* SPDX-License-Identifier: AGPL-3.0-or-later */
#include <assert.h>
#include <complex.h>
#include <math.h>
#include <stdio.h>
#include <fftw3.h>
#include <srsran/phy/ch_estimation/chest_ul.h>
#include <srsran/phy/phch/pusch.h>
#include <srsran/phy/phch/ra_ul.h>

static cf_t grid[14 * 600], row[1024];
static fftwf_plan fft;

static int signed10(unsigned x) { return (int)((x & 1023) ^ 512) - 512; }

/* Ideal frame timing. Undo the 16 MS/s conversion and the half-subcarrier rotation. */
static void demodulate(void)
{
	static uint32_t words[16000];
	static cf_t samples[16000];
	assert(fread(words, 4, 16000, stdin) == 16000);
	for (int i = 0; i < 16000; i++) samples[i] = signed10(words[i]) + I * signed10(words[i] >> 10);
	for (int sym = 0; sym < 14; sym++) {
		int start = (sym / 7) * 7680 + (sym % 7) * 1096 + 80;
		for (int j = 0; j < 1024; j++) {
			int p = (start + j) * 25;
			float f = (p % 24) / 24.0f;
			cf_t value = samples[p / 24] * (1 - f) + samples[p / 24 + 1] * f;
			row[j] = value * cexpf(-I * (float)M_PI * j / 1024);
		}
		fftwf_execute(fft);
		for (int i = 0; i < 600; i++) grid[sym * 600 + i] = row[(i + 724) % 1024] / 8192;
	}
}

int main(void)
{
	static srsran_pusch_t rx;
	static srsran_softbuffer_rx_t soft;
	static srsran_chest_ul_t ce;
	static srsran_chest_ul_res_t res;
	srsran_refsignal_dmrs_pusch_cfg_t pilots = {0};
	srsran_cell_t cell = {.nof_prb = 50, .nof_ports = 1, .id = 1, .cp = SRSRAN_CP_NORM, .frame_type = SRSRAN_FDD};
	fft = fftwf_plan_dft_1d(1024, row, row, FFTW_FORWARD, FFTW_ESTIMATE);
	assert(!srsran_pusch_init_enb(&rx, 50));
	assert(!srsran_pusch_set_cell(&rx, cell));
	assert(!srsran_softbuffer_rx_init(&soft, 50));
	assert(!srsran_chest_ul_init(&ce, 50));
	assert(!srsran_chest_ul_set_cell(&ce, cell));
	assert(!srsran_chest_ul_res_init(&res, 50));
	srsran_chest_ul_pregen(&ce, &pilots, NULL);
	for (int sf = 0; sf < 10; sf++) {
		for (int rv = 0; rv < 4; rv++) {
			srsran_ul_sf_cfg_t frame = {.tti = sf};
			srsran_pusch_cfg_t cfg = {
				.rnti = 0x1234, .softbuffers.rx = &soft, .max_nof_iterations = 8,
				.grant = {.L_prb = 45, .n_prb = {2, 2}, .n_prb_tilde = {2, 2}, .n_dmrs = sf % 8,
					  .tb = {.rv = rv, .mod = SRSRAN_MOD_QPSK, .tbs = 157 * 8}},
			};
			srsran_ra_ul_compute_nof_re(&cfg.grant, cell.cp, 0);
			demodulate();
			assert(!srsran_chest_ul_estimate_pusch(&ce, &frame, &cfg, grid, &res));
			srsran_softbuffer_rx_reset_tbs(&soft, 157 * 8);
			uint8_t bytes[192] = {0};
			srsran_pusch_res_t decoded = {.data = bytes};
			assert(!srsran_pusch_decode(&rx, &frame, &cfg, &res, grid, &decoded));
			assert(decoded.crc);
			for (int i = 0; i < 157; i++) assert(bytes[i] == (uint8_t)(3 + 7 * i));
		}
	}
	assert(getchar() == EOF);
	puts("S31 PUSCH 45 PRBs, 157 bytes, 40/40 CRC and payload checks passed");
}
