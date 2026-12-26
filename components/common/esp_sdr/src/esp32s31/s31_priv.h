/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * ESP32-S31 radio back-end of esp_sdr: internals shared by esp_sdr_s31.c (radio, tuning, gain), esp_sdr_s31_rx.c
 * (the receive ring and captures) and esp_sdr_s31_tx.c.
 *
 * The receive path (modem diagnostic bus -> GPIO matrix -> PARLIO RX -> DMA ring, calibrated against the
 * sample-dump engine) and the synthesizer/gain registers follow s31-sdr (github.com/alphafox02/s31-sdr,
 * Apache-2.0, by the same author), which found them in Espressif's public ESP-IDF headers and by disassembling
 * the ESP-IDF RF test library (librftest.a).
 */

#ifndef ESP_SDR_S31_PRIV_H_
#define ESP_SDR_S31_PRIV_H_

#include <stdbool.h>
#include <stdint.h>

#include "sdr_os.h"

/* Only the UMTS probe needs the tighter deadline between playback slices.
 * Keep the original code placement for LTE and standalone scan builds. */
#ifdef S31_PRACH_REUSE
#include "esp_attr.h"
#define S31_WINDOW_ATTR IRAM_ATTR
#else
#define S31_WINDOW_ATTR
#endif

#include <esp_sdr/esp_sdr.h>

/* Sample-dump engine (MODEM_DATADUMP, MODEM_BASE + 0x9000): one-shot 80 MS/s capture of 32-bit words
 * (I 9:0, Q 19:10, AGC gain index above) into the internal SRAM window at S31_DUMP_SRAM. */
#define S31_DUMP_CTRL         0x20109004U
#define S31_DUMP_CTRL_COUNT_M 0x0001ffffU
#define S31_DUMP_CTRL_ABORT   BIT(17)
#define S31_DUMP_CTRL_DONE    BIT(18)
#define S31_DUMP_CTRL_TRIG    BIT(19)
#define S31_DUMP_CTRL_ENABLE  BIT(31)
/* HP_SYSTEM_TCM_DATA_DUMP_CTRL: hands the top 128 KB of SRAM (0x2F060000-0x2F07FFFF) to the engine while set; the
 * CPU reads zeros there and its writes are lost. The ROM's data (from S31_ROM_DATA_START) is in that window: the
 * Wi-Fi blob's OS-function table and interrupt spinlock, the ROM libc's lock hooks. So the owner is set only
 * between s31_window_enter() and s31_window_exit(), and nothing between them may call into the PHY, Wi-Fi, libc
 * or the RTOS. */
#define S31_DUMP_OWNER        0x20586114U
#define S31_DUMP_OWNER_WINDOW 0xff000000U
#define S31_DUMP_SRAM         0x2f060000U

/* HP_SYSTEM_MODEM_DIAG_EN: modem_diag[15:0] onto hp_probe_out[15:0], [31:16] onto lcd_data_out[15:0]. Once the
 * dump engine's lane select is set (one adctrig() call), modem_diag[19:0] is the dump word's I and Q. */
#define S31_DIAG_EN           0x20586028U
/* diag[19:2]: I[9:2] and Q[9:2]. */
#define S31_DIAG_EN_IQ8       0x000ffffcU

/* Wi-Fi AGC: forced gain index 31:24, force 23 (as the S3's AGC block at 0x6001c02c). */
#define S31_AGC_FORCE         0x2010702cU
#define S31_AGC_INDEX_M       0xff000000U
#define S31_AGC_FORCE_BIT     BIT(23)
#define S31_GAIN_MAX          127U
#define S31_GAIN_OFFSET       16U

/* RF synthesizer (regi2c): SDM block 0x63 r3-r6 hold the LO word W, LO = 30 MHz * (32 + W / 2^19) (57.2 Hz steps);
 * RFPLL block 0x62: VCO capacitor code cap[7:0] in r1, cap[8] in r2 bit 6; r12 bits 3:2 nonzero when unlocked. */
#define S31_I2C_SDM           0x63U
#define S31_I2C_RFPLL         0x62U
/* Baseband RC low-pass (regi2c host 1, block 0x67): r12/r13 the TX I/Q codes, r4/r5 the RX ones, bits 5:0, larger is
 * narrower (mapped by ChipCell, github.com/whstudio123/ChipCell docs/esp32s31-rc-filter.md). In the 20 MHz mode the
 * TX -3 dB width runs from ~39 MHz at code 0 to ~12 MHz at 60. */
#define S31_I2C_BBLPF         0x67U
#define S31_I2C_BBLPF_HOST    1U
#define S31_BBLPF_TX_I        12U
#define S31_BBLPF_CODE_M      0x3fU
#define S31_SDM_REF_HZ        30000000ULL
#define S31_SDM_FRAC_BITS     19U
#define S31_VCO_CAPS          512U
/* Where the VCO locks (50 MHz steps measured; 2100 and 2900 MHz do not). */
#define S31_TUNE_MIN_MHZ      2150U
#define S31_TUNE_MAX_MHZ      2850U

/* Receive banks: the capture bank (also the dump engine's destination) and span bank 1 in the reserved top window,
 * span bank 2 in .bss. Words per span bank visit as on the S3. */
#define S31_BANK_WORDS        15360U
#define S31_BANK0_ADDR        0x2f060000U /* 64 KB: 16380 burst words */
#define S31_BANK1_ADDR        0x2f070000U /* 60 KB: S31_BANK_WORDS, up to the ROM's data at 0x2f07f170 */
#define S31_RESERVED_END      0x2f07f000U
/* The ROM's data starts here, inside the dump window; the engine owns the window up to 0x2f07ffff. */
#define S31_ROM_DATA_START    0x2f07f170U

extern uint32_t s31_bank2[S31_BANK_WORDS];
#define S31_BANK0 ((uint32_t *)S31_BANK0_ADDR)
#define S31_BANK1 ((uint32_t *)S31_BANK1_ADDR)
#define S31_BANK2 (s31_bank2)

/* Radio state, guarded by s31_lock (esp_sdr_s31.c). */
extern sdr_mutex_t s31_lock;

/* Bring the Wi-Fi PHY up for raw receive and set the dump engine's lanes (once); lock held. 0 or -errno. */
int s31_radio_up(void);
/* The analog receive filter: 20 or 40 MHz (the Wi-Fi channel width); lock held. 0 or -errno. */
int s31_set_width(unsigned int mhz);
/* Re-apply the receive gain after the PHY may have reset it; lock held. */
void s31_gain_apply(void);

/* Mask interrupts and stall the other core, so no code runs that could touch the ROM data in the dump window while
 * the engine owns it; s31_window_exit() undoes it. Keep the section short: the other core is held in an
 * interrupt for its whole length. */
sdr_irq_state_t s31_window_enter(void);
void s31_window_exit(sdr_irq_state_t irq);

/* One dump-engine shot of count (<= 1023) samples into S31_BANK0, the other core stalled; lock held. */
void s31_dump_shot(unsigned int count);

/* The receive ring (esp_sdr_s31_rx.c): run it at rate (16 or 40 MS/s), calibrated; lock held. 0 or -errno. */
int s31_ring_start(enum esp_sdr_rate rate);
/* After TX, re-arm a previously calibrated rate and timestamp the new DMA stream; lock held. */
int s31_ring_restart(enum esp_sdr_rate rate);
void s31_ring_stop(void);
void s31_ring_pause(void);
/* After a retune: forget the per-core timing (the ring itself keeps running). */

/* Reprogram the LO to the current frequency (esp_sdr_s31.c); the caller must hold s31_lock. */
int s31_tune_locked(void);

#endif /* ESP_SDR_S31_PRIV_H_ */
