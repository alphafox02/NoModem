/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * ESP32-S31 transmit: play computed I/Q from the RF SRAM window through the DAC.
 *
 * The S31 modem's sample-dump engine, which esp_sdr_s31.c runs in reverse for capture (ADC -> SRAM), also runs
 * forward (SRAM -> DAC). The vendor PHY never performs the forward bring-up, so this file carries it: warm the
 * TX front end with a cert-test tone, diff the PHY pbus state between TX-tone and RX and replay only the
 * TX-specific writes, then point the dump engine at the DAC and play one burst. The register roles and the
 * bring-up sequence are from the public GPL-3.0 esp32-iq-tx project (github.com/whstudio123/esp32-iq-tx,
 * firmware/src/targets/esp32s31.c, "derived from ESPARGOS/esp-sdr"); an external E310/Pluto receiver decoded
 * QPSK/16QAM from it at 2437 MHz, and this port was confirmed on air at 2412 MHz with a LimeSDR.
 *
 * One hardware limit shapes this file. The engine plays only from the fixed 128 KB window at S31_DUMP_SRAM
 * (0x2F060000, 32768 words), always from the start, with no per-bank select like the S3's. So a staged frame
 * must be laid out contiguously inside that window and played as a single shot: fire_frame() compacts the three
 * caller banks into the window (14-sample seams become zero gaps, keeping the frame's timing) and triggers once.
 * A frame larger than the window returns -ENOSPC. At the S3's 40 MS/s a 1 ms LTE frame is 40000 samples and does
 * not fit; the S31 uplink must therefore be rendered to fit the window (16 MS/s = 16000 samples, a native S31
 * rate) in the LTE encode path.
 *
 * Transmit only into a shielded enclosure or a cabled, attenuated setup: these bands are licensed.
 */

#include <errno.h>
#include <string.h>

#include "esp_phy_cert_test.h"
#include "esp_private/regi2c_ctrl.h"
#include "esp_rom_sys.h"
#include "soc/hp_system_reg.h"
#include "soc/soc.h"

#include "esp_attr.h"
#include "s31_priv.h"

#include <esp_sdr/esp_sdr_rx.h>
#include <esp_sdr/esp_sdr_tx.h>

#define ESP_SDR_TX_BANK_COUNT 3U

/* Forward (SRAM -> DAC) dump-engine registers, as esp32-iq-tx names them. The capture side (S31_DUMP_CTRL,
 * S31_DUMP_OWNER) is in s31_priv.h; these are the playback side. */
#define S31_TX_PLAY         0x2010900cU /* COUNT[16:0] | ENABLE[31] | LOOP[19]; DONE[18] as the capture side */
#define S31_TX_PLAY_COUNT_M 0x0001ffffU
#define S31_TX_PLAY_ENABLE  BIT(31)
#define S31_TX_PLAY_DONE    BIT(18)
#define S31_TX_SOURCE       0x20109008U /* data direction / rate divider (bit 21) */
#define S31_TX_CLOCK        0x20109c04U /* bit 21: the DAC rate mux */
#define S31_TX_STATE        0x20100890U /* bits 11:8 select the DAC source: 0xe = play, 0x8 = mute */
#define S31_TX_STATE_MODE_M 0x00000f00U
#define S31_TX_STATE_PLAY   0x00000e00U
#define S31_TX_STATE_MUTE   0x00000800U

/* The playable window and how this file carves it into three staging banks. The window is shared with receive
 * (S31_BANK0/1), but transmit and receive never run together: a TX session stops the ring (esp_sdr_tx_loop_end
 * restarts it), so the window is the driver's to repartition while a session is open. */
#define S31_TX_WINDOW       ((uint32_t *)S31_DUMP_SRAM)
/* The hardware window extends past the reserved radio RAM into the heap and ROM data. Staging and playback
 * use only the reserved part. Keep all staging bank bases 16-byte aligned for PHY workspaces. */
#define S31_TX_WINDOW_WORDS ((S31_RESERVED_END - S31_DUMP_SRAM) / sizeof(uint32_t))
#define S31_TX_BANK_STRIDE  ((S31_TX_WINDOW_WORDS / ESP_SDR_TX_BANK_COUNT) & ~3U)
/* Seam between staged banks, in samples (ESP_SDR_SEAM_CYCLES is CPU cycles; the DAC hole is seam / 6 samples at
 * 40 MS/s). The S31 plays contiguously, so the seam is zero samples written into the frame. */
#define S31_TX_SEAM_SAMPLES 14U

/* The receive ring is restored at the rate esp_sdr_init() ran it (the scanner's 16 MS/s). */
#define S31_TX_RX_RATE ESP_SDR_RATE_16MSPS

/* ROM PHY helpers (esp32s31.rom.phy.ld), as esp_sdr_s31.c and the txlab probe use them. */
extern uint32_t phy_pbus_rd(unsigned int block, unsigned int reg);
extern void phy_pbus_force_test(unsigned int block, unsigned int reg, unsigned int value);
extern void phy_pbus_workmode(void);
extern void phy_pbus_xpd_tx_off(void);
extern void phy_pbus_xpd_rx_on(int on);
extern void phy_set_rxclk_en(int on);
extern void phy_set_txclk_en(int on);
extern void phy_dac_rate_set(unsigned int rate);
extern void force_rx_gain(unsigned int a, unsigned int b, unsigned int c);
extern void phy_loopback_mode_en(unsigned int on);
extern void phy_bb_bss_cbw40_dig(unsigned int v);
extern void phy_bb_cbw_chan_cfg(unsigned int v);
extern void phy_wifi_fbw_sel(unsigned int v);

/* Transmit state, guarded by s31_lock (esp_sdr_s31.c), held across an open session. */
static enum esp_sdr_rate tx_rate;
static uint32_t tx_clock_saved;
static uint32_t tx_power_saved;
static bool tx_session;
#ifdef S31_PRACH_REUSE
/* Only the standalone probe may reuse the immediately preceding preamble's
 * calibration. The regular LTE path always runs the full initialization. */
static uint32_t prach_pbus[12];
static unsigned prach_n;
static bool prach_replay;
#endif
/* The receive-side pbus value of each register s31_tx_front_end() overrode to transmit, so the teardown can put the
 * shared datapath back the way the receive ring was calibrated (same (block<<16)|((reg)<<12)|value packing). */
static uint32_t rx_pbus_restore[12];
static unsigned int rx_pbus_restore_n;

/* Power ladder: index 0 (weakest) upward maps to a smaller cert-test backoff (quarter-dB) in the bring-up. The
 * S31 has no measured gain ladder yet, so this is an uncalibrated monotone mapping; weakest by default, raise it
 * deliberately with the attenuated link connected. */
#define S31_TX_GAIN_MAX     17
#define S31_TX_BACKOFF_STEP 6U /* quarter-dB per step: step 0 is the most backed off, step max the least */
static int tx_gain_index;

static inline void reg_wr(uint32_t addr, uint32_t val)
{
	REG_WRITE(addr, val);
}

static inline uint32_t reg_rd(uint32_t addr)
{
	return REG_READ(addr);
}

static inline void fence(void)
{
	__asm__ volatile("fence rw,rw" ::: "memory");
}

/* The TX RC low-pass codes (I, Q). want: the code to force + 1, 0 for the calibrated one; saved: the calibrated
 * code (bits 5:0) while ours is in, S31_BBLPF_FORCED set. One small zeroed block: internal RAM is that tight. */
#define S31_BBLPF_FORCED 0x80U
static struct {
	uint8_t want[2], saved[2];
} tx_lpf;

/* Force (or restore) the TX RC codes; the PHY's calibration rewrites them, so each TX bring-up applies them. */
static void s31_tx_lpf_apply(void)
{
	for (unsigned int p = 0; p < 2; p++) {
		const uint8_t reg = (uint8_t)(S31_BBLPF_TX_I + p);
		const uint8_t now = regi2c_ctrl_read_reg(S31_I2C_BBLPF, S31_I2C_BBLPF_HOST, reg);
		const uint8_t keep = (uint8_t)(now & ~S31_BBLPF_CODE_M);
		if (!tx_lpf.want[p]) {
			if (tx_lpf.saved[p] & S31_BBLPF_FORCED) {
				regi2c_ctrl_write_reg(S31_I2C_BBLPF, S31_I2C_BBLPF_HOST, reg,
						      (uint8_t)(keep | (tx_lpf.saved[p] & S31_BBLPF_CODE_M)));
			}
			tx_lpf.saved[p] = 0;
			continue;
		}
		if (!(tx_lpf.saved[p] & S31_BBLPF_FORCED)) {
			tx_lpf.saved[p] = (uint8_t)(S31_BBLPF_FORCED | (now & S31_BBLPF_CODE_M));
		}
		regi2c_ctrl_write_reg(S31_I2C_BBLPF, S31_I2C_BBLPF_HOST, reg, (uint8_t)(keep | (tx_lpf.want[p] - 1U)));
	}
}

static unsigned int tx_backoff_qdb(void)
{
	return (unsigned int)(S31_TX_GAIN_MAX - tx_gain_index) * S31_TX_BACKOFF_STEP;
}

/* Mute the DAC source and release the window back to the CPU. */
static void s31_tx_mute(void)
{
	reg_wr(S31_TX_PLAY, 0);
	reg_wr(S31_DUMP_OWNER, 0);
	reg_wr(S31_TX_STATE, (reg_rd(S31_TX_STATE) & ~S31_TX_STATE_MODE_M) | S31_TX_STATE_MUTE);
	fence();
}

#ifdef S31_TX_SETUP_TRACE
extern void s31_tx_setup_trace(char stage);
/* Probe-only, single radio owner. Sample after the PLAY store and fence.
 * This measures CPU issue timing, not the first sample at the antenna. */
volatile uint32_t s31_trace_play_cycles;
#define SETUP_TRACE(stage) s31_tx_setup_trace(stage)
#else
#define SETUP_TRACE(stage) ((void)0)
#endif

/* Bring the TX datapath up on the current Wi-Fi channel: a faithful port of esp32-iq-tx iq_backend_init(). It
 * keys a cert-test tone to warm the front end, captures the PHY pbus state, keys RX, diffs, and replays the
 * TX-specific pbus writes, then configures the SRAM->DAC source/clock and mutes. Lock held. */
static void s31_tx_front_end(void)
{
	uint32_t tx[6][2];
	uint32_t cmds[12];
	unsigned int n_cmds = 0;
	/* esp_phy_wifi_tx_tone() only warms the front end; it takes a 2.4 GHz Wi-Fi channel (1-14). Off the Wi-Fi band
	 * (e.g. the band-7 uplink at 2560 MHz) the raw formula yields an out-of-range channel that corrupts the pbus
	 * diff and leaves the datapath unrecoverable for receive; clamp it. The real TX frequency is the LO, set
	 * separately by esp_sdr_set_freq(). */
	int chan = ((int)esp_sdr_get_freq() - 2407 + 2) / 5;
	const int backoff = (int)tx_backoff_qdb();

	if (chan < 1) chan = 1;
	if (chan > 14) chan = 14;

	esp_phy_test_start_stop(0);
	SETUP_TRACE('C');

	/* The reset below hands the window to the engine: see S31_DUMP_OWNER. */
	sdr_irq_state_t irq = s31_window_enter();

	reg_wr(S31_DUMP_OWNER, 0x00ff0000);
	REG_CLR_BIT(0x201008ccU, 0x00780000U);
	reg_wr(0x201070b8U, (reg_rd(0x201070b8U) & ~7U) | 1U);
	REG_SET_BIT(0x20100800U, BIT(2));
	reg_wr(S31_TX_CLOCK, UINT32_MAX);
	REG_SET_BIT(HP_SYSTEM_TCM_RAM_PWR_CTRL0_REG, BIT(0));
	REG_SET_BIT(0x20109c08U, BIT(31));
	REG_SET_BIT(0x20109c14U, 0xe400U);
	reg_wr(0x20109c0cU, (reg_rd(0x20109c0cU) & ~0xff00f000U) | 0x44004000U);
	REG_SET_BIT(0x20109c10U, BIT(31));
	REG_CLR_BIT(0x20109c10U, BIT(31));
	uint32_t reset = (reg_rd(S31_DUMP_CTRL) & ~0x803fffffU) | 16384U | BIT(17);

	reg_wr(S31_DUMP_CTRL, reset | BIT(18));
	reg_wr(S31_DUMP_CTRL, reset);
	reg_wr(S31_DUMP_OWNER, 0);
	fence();
	s31_window_exit(irq);
	SETUP_TRACE('D');

#ifdef S31_PRACH_REUSE
	if (prach_replay) {
		REG_CLR_BIT(0x2010041cU, BIT(18));
		REG_CLR_BIT(0x20100420U, BIT(18));
		phy_dac_rate_set(0);
		for (unsigned i=0;i<prach_n;i++) cmds[n_cmds++]=prach_pbus[i];
		goto apply_pbus;
	}
#endif
	esp_phy_wifi_tx_tone(1, chan, backoff);
	SETUP_TRACE('E');
	REG_CLR_BIT(0x2010041cU, BIT(18));
	REG_CLR_BIT(0x20100420U, BIT(18));
	phy_dac_rate_set(0);
	phy_set_txclk_en(1);
	REG_CLR_BIT(S31_TX_CLOCK, BIT(21));
	tx_clock_saved = reg_rd(S31_TX_CLOCK);
	tx_power_saved = reg_rd(0x20100408U);
	for (unsigned int b = 0; b < 6; b++) {
		for (unsigned int m = 0; m < 2; m++) {
			tx[b][m] = phy_pbus_rd(b, m + 1);
		}
	}
	esp_phy_wifi_tx_tone(0, chan, backoff);
	SETUP_TRACE('F');
	phy_loopback_mode_en(0);
	phy_bb_bss_cbw40_dig(0);
	phy_bb_cbw_chan_cfg(0);
	phy_wifi_fbw_sel(0);
	phy_pbus_workmode();
	phy_pbus_xpd_tx_off();
	phy_pbus_xpd_rx_on(1);
	SETUP_TRACE('G');
	phy_set_rxclk_en(1);
	phy_set_txclk_en(0);
	force_rx_gain(1, 10, 0);
	REG_CLR_BIT(S31_TX_CLOCK, BIT(21));
	rx_pbus_restore_n = 0;
	for (unsigned int b = 0; b < 6; b++) {
		for (unsigned int m = 0; m < 2; m++) {
			uint32_t rx = phy_pbus_rd(b, m + 1);

			if ((b == 5 && m == 1) || rx == tx[b][m]) {
				continue;
			}
			cmds[n_cmds++] = (b << 16) | ((m + 1) << 12) | tx[b][m];
			/* Remember the receive value so the teardown can undo this TX override. */
			rx_pbus_restore[rx_pbus_restore_n++] = (b << 16) | ((m + 1) << 12) | (rx & 0x1ffU);
		}
	}
#ifdef S31_PRACH_REUSE
	prach_n=0;
	if (esp_sdr_get_freq()==2560 && tx_rate==ESP_SDR_RATE_16MSPS && tx_gain_index==0) {
		for (unsigned i=0;i<n_cmds;i++) prach_pbus[i]=cmds[i];
		prach_n=n_cmds;
	}
apply_pbus:
#endif
	phy_set_txclk_en(1);
	phy_set_rxclk_en(1);
	reg_wr(S31_TX_SOURCE, (reg_rd(S31_TX_SOURCE) & ~0x01fe0000U) | (1U << 21) | (3U << 17));
	reg_wr(0x20109018U,
	       (reg_rd(0x20109018U) & ~0xffffffU) | 24U | (25U << 6) | (26U << 12) | (27U << 18) | BIT(24));
	s31_tx_mute();
	for (unsigned int i = 0; i < n_cmds; i++) {
		uint32_t c = cmds[i];

		phy_pbus_force_test((c >> 16) & 15U, (c >> 12) & 3U, c & 511U);
	}
	phy_set_txclk_en(1);
	phy_set_rxclk_en(0);
	reg_wr(S31_TX_CLOCK, tx_clock_saved);
	reg_wr(0x20100408U, (reg_rd(0x20100408U) & ~0x00fe0000U) | (tx_power_saved & 0x00fe0000U));
	reg_wr(S31_TX_SOURCE, (reg_rd(S31_TX_SOURCE) & ~0x01e00000U) | (1U << 21));
	REG_CLR_BIT(0x201070dcU, BIT(16));
	s31_tx_lpf_apply();
	SETUP_TRACE('H');
	s31_tx_mute();
}

/* Select the DAC rate mux and divider for the open session's rate (esp32-iq-tx's mux/div matrix). */
static void s31_tx_apply_rate(void)
{
	const uint32_t hz = esp_sdr_tx_rate_hz(tx_rate);
	const unsigned int mux = hz >= 40000000U;
	const unsigned int divider = hz == 16000000U || hz == 40000000U;

	reg_wr(S31_TX_CLOCK, (tx_clock_saved & ~BIT(21)) | (mux << 21));
	reg_wr(S31_TX_SOURCE, (reg_rd(S31_TX_SOURCE) & ~0x01e00000U) | (divider << 21));
}

int esp_sdr_tx_set_gain(int index)
{
	if (index < 0 || index > S31_TX_GAIN_MAX) return -EINVAL;
	sdr_mutex_lock(&s31_lock);
	tx_gain_index = index;
	sdr_mutex_unlock(&s31_lock);
	return 0;
}

/* code_a, code_b: the I and Q RC codes (S31_I2C_BBLPF), from the next TX bring-up on. */
int esp_sdr_tx_set_lpf(int code_a, int code_b)
{
	if (code_a < ESP_SDR_RX_LPF_AUTO || code_a > (int)S31_BBLPF_CODE_M ||
	    code_b < ESP_SDR_RX_LPF_AUTO || code_b > (int)S31_BBLPF_CODE_M) return -EINVAL;
	sdr_mutex_lock(&s31_lock);
	tx_lpf.want[0] = (uint8_t)(code_a + 1);
	tx_lpf.want[1] = (uint8_t)(code_b + 1);
	sdr_mutex_unlock(&s31_lock);
	return 0;
}

uint32_t esp_sdr_tx_rate_hz(enum esp_sdr_rate rate)
{
	switch (rate) {
	case ESP_SDR_RATE_80MSPS:
		return 80000000U;
	case ESP_SDR_RATE_40MSPS:
		return 40000000U;
	case ESP_SDR_RATE_16MSPS:
		return 16000000U;
	default:
		return 0U;
	}
}

int esp_sdr_tx_loop_begin_on(enum esp_sdr_rate rate, uint32_t mhz)
{
	int ret;

	if (esp_sdr_tx_rate_hz(rate) == 0U) return -EINVAL;
	if (mhz < S31_TUNE_MIN_MHZ || mhz > S31_TUNE_MAX_MHZ) return -EINVAL;

	/* On any failed begin the caller skips loop_end, so never return with the lock held. */
	ret = esp_sdr_set_freq(mhz);
	SETUP_TRACE('A');
	if (ret != 0) return ret;

	sdr_mutex_lock(&s31_lock);
	if (!esp_sdr_ready) {
		sdr_mutex_unlock(&s31_lock);
		return -EAGAIN;
	}
	s31_ring_pause();
	SETUP_TRACE('B');
	tx_rate = rate;
	s31_tx_front_end();
	SETUP_TRACE('I');
	/* s31_tx_front_end()'s Wi-Fi tone warm-up reprogrammed the PLL onto a Wi-Fi channel; put the real transmit
	 * carrier back (freq_mhz was set by the esp_sdr_set_freq() above), or the burst goes out off frequency. */
	tx_session = true;
	ret = s31_tune_locked();
	if (ret != 0) {
		esp_sdr_tx_loop_end();
		return ret;
	}
	s31_tx_apply_rate();
	SETUP_TRACE('J');
	/* Lock stays held until esp_sdr_tx_loop_end[_on](). */
	return 0;
}

#ifdef S31_PRACH_REUSE
/* A weak pilot in the lab probe may warrant another RX start before
 * staging the first RACH slice. Never interrupt a TX session. */
int s31_prach_restart_rx(void)
{
	if (tx_session) return -EBUSY;
	sdr_mutex_lock(&s31_lock);
	int rc=esp_sdr_ready && !tx_session && esp_sdr_get_freq()==2680
	       ? s31_ring_restart(S31_TX_RX_RATE) : -EAGAIN;
	sdr_mutex_unlock(&s31_lock);
	return rc;
}

/* Called once by the single-task lab probe after a positive AICH. No tone
 * here, so the initial tune remains valid. Caller ends a successful session. */
int s31_prach_resume(void)
{
	if (!prach_n || tx_session || tx_gain_index!=0) return -EAGAIN;
	int rc=esp_sdr_set_freq(2560);
	SETUP_TRACE('A');
	if (rc) { prach_n=0; return rc; }
	sdr_mutex_lock(&s31_lock);
	if (!esp_sdr_ready || esp_sdr_get_freq()!=2560) {
		prach_n=0;
		sdr_mutex_unlock(&s31_lock);
		return -EAGAIN;
	}
	s31_ring_pause();
	SETUP_TRACE('B');
	tx_rate=ESP_SDR_RATE_16MSPS;
	prach_replay=true;
	s31_tx_front_end();
	prach_replay=false;
	prach_n=0;
	tx_session=true;
	s31_tx_apply_rate();
	SETUP_TRACE('J');
	return 0;
}
#endif

uint32_t *esp_sdr_tx_loop_buf(int bank, size_t *words)
{
	if (bank < 0 || (unsigned int)bank >= ESP_SDR_TX_BANK_COUNT) {
		if (words != NULL) *words = 0U;
		return NULL;
	}
	if (words != NULL) *words = S31_TX_BANK_STRIDE;
	return S31_TX_WINDOW + (size_t)bank * S31_TX_BANK_STRIDE;
}

/* Hand the window back to the CPU so a staged bank can be filled; the engine only sees writes made while the CPU
 * owns the window. s31_tx_mute() already clears the owner between frames, so this is here for symmetry with the
 * S3 API and to recover if a fire left the window engine-owned. */
void esp_sdr_tx_cpu_own(void)
{
	reg_wr(S31_DUMP_OWNER, 0);
	fence();
}

static void s31_tx_teardown(void)
{
	int ret;

	s31_tx_mute();
	/* Reverse s31_tx_front_end(): it keyed the shared datapath to transmit (phy_pbus_force_test of the TX pbus
	 * values) and left the RX clock off, so the receive ring would sample dead/TX-routed diagnostic lanes. Re-key
	 * the receive datapath the same way bring-up did, then force each register it overrode back to its RX value. */
	phy_loopback_mode_en(0);
	phy_bb_bss_cbw40_dig(0);
	phy_bb_cbw_chan_cfg(0);
	phy_wifi_fbw_sel(0);
	phy_pbus_workmode();
	phy_pbus_xpd_tx_off();
	phy_pbus_xpd_rx_on(1);
	phy_set_txclk_en(0);
	phy_set_rxclk_en(1);
	force_rx_gain(1, 10, 0);
	for (unsigned int i = 0; i < rx_pbus_restore_n; i++) {
		uint32_t c = rx_pbus_restore[i];

		phy_pbus_force_test((c >> 16) & 15U, (c >> 12) & 3U, c & 511U);
	}
	ret = s31_ring_restart(S31_TX_RX_RATE);
	if (ret != 0) {
		SDR_LOGE("TX->RX turnaround: receive ring restart failed (%d)", ret);
	}
	tx_session = false;
}

void esp_sdr_tx_loop_end(void)
{
	if (!tx_session) return;
	s31_tx_teardown();
	sdr_mutex_unlock(&s31_lock);
}

int esp_sdr_tx_loop_end_on(uint32_t mhz)
{
	if (mhz < S31_TUNE_MIN_MHZ || mhz > S31_TUNE_MAX_MHZ) {
		esp_sdr_tx_loop_end();
		return -EINVAL;
	}
	esp_sdr_tx_loop_end();
	return esp_sdr_set_freq(mhz);
}

/* Play one contiguous shot of the whole window-resident frame, started at target_cycle. Interrupts masked and
 * the other core stalled while the window is engine-owned (as s31_dump_shot does for capture), so no RTOS or PHY
 * code touches it. The whole frame is one shot, so there is no mid-frame re-arm (which would interrupt-WDT). */
static int IRAM_ATTR s31_tx_fire_contiguous(size_t total, uint32_t target_cycle)
{
	sdr_irq_state_t irq;
	uint32_t ctrl = (uint32_t)total | S31_TX_PLAY_ENABLE;
	int ok;

	/* target_cycle must be more than 2 us ahead, to leave the mask/stall and the exact wait room. */
	if ((int32_t)(target_cycle - sdr_us_to_cycles(2) - sdr_cycles32()) <= 0) return -ETIME;

	/* UMTS slot boundaries can coincide with a 1 ms RTOS tick every
	 * third slot. Allow extra time for cross-core entry in the dedicated
	 * lab build. Keep the same admission check for tight refills. */
#ifdef S31_PRACH_REUSE
	const unsigned guard_us = 10;
#else
	const unsigned guard_us = 2;
#endif
	while ((int32_t)(target_cycle - sdr_us_to_cycles(guard_us) - sdr_cycles32()) > 0) {
	}
	irq = s31_window_enter();

	reg_wr(S31_DUMP_OWNER, S31_DUMP_OWNER_WINDOW);
	reg_wr(S31_TX_STATE, (reg_rd(S31_TX_STATE) & ~S31_TX_STATE_MODE_M) | S31_TX_STATE_PLAY);
	sdr_wait_cycle(target_cycle);
	reg_wr(S31_TX_PLAY, ctrl); /* one-shot: no LOOP bit, DONE sets when the burst finishes */
	fence();

#ifdef S31_TX_SETUP_TRACE
	s31_trace_play_cycles=sdr_cycles32()-target_cycle;
#endif
	/* Bounded wait for DONE, matching s31_dump_shot's poll budget; the burst is <= 2 ms. */
	for (int i = 0; i < 400000 && !(reg_rd(S31_TX_PLAY) & S31_TX_PLAY_DONE); i++) {
	}
	ok = (reg_rd(S31_TX_PLAY) & S31_TX_PLAY_DONE) != 0;

	reg_wr(S31_TX_PLAY, 0);
	reg_wr(S31_TX_STATE, (reg_rd(S31_TX_STATE) & ~S31_TX_STATE_MODE_M) | S31_TX_STATE_MUTE);
	reg_wr(S31_DUMP_OWNER, 0);
	fence();

	s31_window_exit(irq);
	return ok ? 0 : -ETIMEDOUT;
}

/* Direct window for continuous bursts with no LTE seam insertion. */
uint32_t *esp_sdr_s31_tx_window(size_t *words)
{
	if (!words) return NULL;
	*words = tx_session ? S31_TX_WINDOW_WORDS : 0;
	if (!tx_session) return NULL;
	esp_sdr_tx_cpu_own();
	return S31_TX_WINDOW;
}

int esp_sdr_s31_tx_fire_window(size_t count, uint32_t target_cycle)
{
	if (!tx_session) return -EAGAIN;
	if (count < ESP_SDR_SAMPLES_MIN) return -EINVAL;
	if (count > S31_TX_WINDOW_WORDS || count > S31_TX_PLAY_COUNT_M) return -ENOSPC;
	fence();
	return s31_tx_fire_contiguous(count, target_cycle);
}

int esp_sdr_tx_fire_frame(const size_t counts[3], uint32_t target_cycle)
{
	size_t total = 0, offset;

	if (!tx_session) return -EAGAIN;
	for (size_t i = 0; i < ESP_SDR_TX_BANK_COUNT; i++) {
		if (counts[i] < ESP_SDR_SAMPLES_MIN || counts[i] > ESP_SDR_SAMPLES_MAX) return -EINVAL;
		/* Room for the seam after every bank but the last: then neither a seam nor a move below reaches a
		 * bank that has not been moved yet. */
		const size_t room = S31_TX_BANK_STRIDE - (i + 1U < ESP_SDR_TX_BANK_COUNT ? S31_TX_SEAM_SAMPLES : 0U);
		if (counts[i] > room) return -ENOSPC;
		total += counts[i];
	}
	/* The seams are zero samples between the banks, so they keep the frame's sample timing. */
	total += (ESP_SDR_TX_BANK_COUNT - 1U) * S31_TX_SEAM_SAMPLES;
	if (total > S31_TX_WINDOW_WORDS || total > S31_TX_PLAY_COUNT_M) return -ENOSPC;

	/* Compact the three staging banks into one contiguous frame at the window start. Bank 0 is already there;
	 * move banks 1 and 2 down behind it with a zero seam between. memmove: the moves overlap their sources. */
	offset = counts[0];
	for (size_t i = 1; i < ESP_SDR_TX_BANK_COUNT; i++) {
		uint32_t *src = S31_TX_WINDOW + i * S31_TX_BANK_STRIDE;

		memset(S31_TX_WINDOW + offset, 0, S31_TX_SEAM_SAMPLES * sizeof(uint32_t));
		offset += S31_TX_SEAM_SAMPLES;
		memmove(S31_TX_WINDOW + offset, src, counts[i] * sizeof(uint32_t));
		offset += counts[i];
	}
	fence();

	return s31_tx_fire_contiguous(total, target_cycle);
}
