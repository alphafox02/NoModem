// SPDX-License-Identifier: AGPL-3.0-or-later
#include <stdio.h>
#include <string.h>
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "umts/lab_sim.h"
#include "../../fixture.h"
#include "expected.h"

void app_main(void)
{
    unsigned passed = 0, framed = 0;
    int64_t start = esp_timer_get_time();
    for (unsigned n = 0; n < 512; ++n) {
        struct umts_lab_sim sim;
        struct umts_lab_reply r;
        uint8_t req[22] = {0x08,0x12,0,0,0x21,[21]=0x80};
        fixture(n, sim.key, sim.opc, req+5);
        sim.algorithm = n < 256 ? UMTS_LAB_GSM_MILENAGE : UMTS_LAB_COMP128V1;
        if (n >= 256) memset(sim.opc, 0, sizeof(sim.opc));
        int rc = umts_lab_sim_answer(&sim, req, sizeof(req), &r);
        struct umts_lab_transfer transfer;
        uint8_t dl[45];
        fixture_dl(n, req, dl);
        int tr = umts_lab_sim_transfer(&sim, 0x3456, dl, sizeof(dl), &transfer);
        umts_lab_sim_clear(&sim);
        if (!tr && !rc && !memcmp(transfer.kc,expected[n]+4,8)) {
            const uint8_t *p = transfer.tb+7;
            unsigned good = 1;
            for (unsigned j=0; j<8; ++j)
                if ((uint8_t)((p[j+2]<<5) | (p[j+3]>>3)) != r.nas[j]) good = 0;
            framed += good;
        }
        umts_lab_transfer_clear(&transfer);
        if (!rc && !memcmp(r.nas,(uint8_t[]){0x08,0x13,0,0x22},4) &&
            !memcmp(r.nas+4,expected[n],4) && !memcmp(r.kc,expected[n]+4,8)) ++passed;
        umts_lab_reply_clear(&r);
    }
    long long elapsed = (long long)(esp_timer_get_time()-start);
    /* Give the USB console time to re-enumerate after the flash reset. */
    for (int n = 0; n < 12; ++n) {
        printf("LAB_SIM_TEST passed=%u/512 framed=%u/512 elapsed_us=%lld\n", passed, framed, elapsed);
        fflush(stdout);
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
