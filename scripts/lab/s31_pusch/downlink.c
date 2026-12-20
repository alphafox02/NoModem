/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Independent srsRAN eNB, one port. Generate control and user-plane allocations with synthetic data. */
#include <assert.h>
#include "dl_cases.h"
#include <stdio.h>
#include <srsran/phy/enb/enb_dl.h>
#include <srsran/phy/phch/ra_dl.h>

int main(void)
{
	static srsran_enb_dl_t enb;
	static srsran_softbuffer_tx_t soft;
	static cf_t samples[15360] __attribute__((aligned(64)));
	cf_t *out[SRSRAN_MAX_PORTS] = {samples};
	srsran_use_standard_symbol_size(true);
	srsran_cell_t cell = {.id = 1, .nof_prb = 50, .nof_ports = 1, .cp = SRSRAN_CP_NORM,
		.frame_type = SRSRAN_FDD, .phich_resources = SRSRAN_PHICH_R_1, .phich_length = SRSRAN_PHICH_NORM};
	assert(!srsran_enb_dl_init(&enb, out, 50));
	assert(!srsran_enb_dl_set_cell(&enb, cell));
	assert(!srsran_softbuffer_tx_init(&soft, 50));
	uint8_t data[256];
	uint8_t *tb[SRSRAN_MAX_CODEWORDS] = {data};
	for (int i = 0; i < sizeof(data); i++) data[i] = i * 17 + 3;
	for (int i = 0; i < dl_case_count; i++) {
		const struct dl_case *c = &dl_cases[i];
		const unsigned groups = (c->prbs + 2) / 3;
		const unsigned bitmap = ((1U << groups) - 1U) << (17 - groups);
		for (int sf = 0; sf < 10; sf++) {
			srsran_softbuffer_tx_reset(&soft);
			for (int rv = 0; rv < 4; rv++) {
				srsran_dl_sf_cfg_t frame = {.cfi = 1, .tti = sf};
				srsran_dci_cfg_t cfg = {0};
				srsran_dci_dl_t grant = {
					.format = SRSRAN_DCI_FORMAT1, .rnti = 0x47, .location = {.L = 3, .ncce = 0},
					.alloc_type = SRSRAN_RA_ALLOC_TYPE0, .type0_alloc.rbg_bitmask = bitmap,
					.pid = i % 8, .tb[0] = {.mcs_idx = c->mcs, .rv = rv, .ndi = 1}, .tpc_pucch = 1,
				};
				srsran_pdsch_cfg_t pdsch = {.rnti = grant.rnti, .softbuffers.tx[0] = &soft};
				assert(!srsran_ra_dl_dci_to_grant(&cell, &frame, SRSRAN_TM1, false, &grant, &pdsch.grant));
				assert(pdsch.grant.tb[0].tbs == c->bytes * 8);
				srsran_enb_dl_put_base(&enb, &frame);
				assert(!srsran_enb_dl_put_pdcch_dl(&enb, &cfg, &grant));
				assert(!srsran_enb_dl_put_pdsch(&enb, &pdsch, tb));
				srsran_enb_dl_gen_signal(&enb);
				assert(fwrite(samples, sizeof(samples), 1, stdout) == 1);
			}
		}
	}
	srsran_softbuffer_tx_free(&soft);
	srsran_enb_dl_free(&enb);
}
