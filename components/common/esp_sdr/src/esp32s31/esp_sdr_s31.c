/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * ESP32-S31 radio back-end of esp_sdr: bring-up, tuning, crystal correction and receive gain.
 *
 * The PHY is brought up by the Wi-Fi driver (station, promiscuous, no power save): the receive path then runs as
 * for Wi-Fi reception, on the nearest Wi-Fi channel, and the synthesizer is moved to the wanted frequency by
 * writing its word and searching the VCO capacitor (s31-sdr, see s31_priv.h). The VCO locks from 2150 to 2850 MHz.
 */

#include <errno.h>
#include <string.h>

#include "esp_event.h"
#include "esp_ipc_isr.h"
#include "esp_private/regi2c_ctrl.h"
#include "esp_rom_sys.h"
#include "esp_wifi.h"
#include "soc/soc.h"

#include "heap_memory_layout.h"

#include "esp_attr.h"
#include "s31_priv.h"

/* The capture bank and span bank 1, out of the heap (they also hold the dump engine's shots). */
SOC_RESERVE_MEMORY_REGION(S31_BANK0_ADDR, S31_RESERVED_END, sdr_banks);
/* During a capture or a playback the dump engine owns the whole 128 KB window: it writes samples there and the CPU
 * reads zeros. The 368 bytes between our banks and the ROM's data would otherwise become a small heap region, where a
 * task control block or a queue could land and be overwritten mid-shot. Keep it out of the heap. */
SOC_RESERVE_MEMORY_REGION(S31_RESERVED_END, S31_ROM_DATA_START, sdr_window_tail);

uint32_t s31_bank2[S31_BANK_WORDS] __attribute__((aligned(16)));

/* librftest.a (CONFIG_ESP_PHY_ENABLE_CERT_TEST): the modem clocks (with the LP timer adctrig's poll uses), and a
 * capture call whose mode 0 also sets the dump engine's lane select (diag = dump word). */
extern void rftest_open_clk(void);
extern void adctrig(int count, int mode, int a2, int a3, int a4, int a5, int a6, int a7, int a8, int a9);

/* The RF test library references a console command parser it never calls here. */
__attribute__((weak)) int cmd_parse(int argc, char **argv)
{
	(void)argc;
	(void)argv;
	return 0;
}

SDR_MUTEX_DEFINE(s31_lock);
bool esp_sdr_ready;
/* kHz on top of the whole-MHz tune (apps/cell_scan's raster points), as on the S3. */
int32_t esp_sdr_fofs_khz;

static uint32_t freq_mhz = 2655U;
static int32_t corr_ppb;
static int32_t lo_residual_hz;
static unsigned int width_mhz = 20U;
static int gain_index = ESP_SDR_RX_GAIN_AUTO;

/* Dump-engine shot */

sdr_irq_state_t IRAM_ATTR s31_window_enter(void)
{
	sdr_irq_state_t irq = sdr_irq_mask();

	esp_ipc_isr_stall_other_cpu();
	return irq;
}

void IRAM_ATTR s31_window_exit(sdr_irq_state_t irq)
{
	esp_ipc_isr_release_other_cpu();
	sdr_irq_restore(irq);
}

void s31_dump_shot(unsigned int count)
{
	sdr_irq_state_t irq = s31_window_enter();
	uint32_t c = REG_READ(S31_DUMP_CTRL);

	REG_WRITE(S31_DUMP_OWNER, S31_DUMP_OWNER_WINDOW);
	c &= ~(S31_DUMP_CTRL_COUNT_M | S31_DUMP_CTRL_ABORT | S31_DUMP_CTRL_TRIG | S31_DUMP_CTRL_ENABLE);
	c |= count;
	REG_WRITE(S31_DUMP_CTRL, c | S31_DUMP_CTRL_ENABLE);
	REG_WRITE(S31_DUMP_CTRL, c | S31_DUMP_CTRL_ENABLE | S31_DUMP_CTRL_TRIG);
	REG_WRITE(S31_DUMP_CTRL, c | S31_DUMP_CTRL_ENABLE);
	for (int i = 0; i < 200000 && !(REG_READ(S31_DUMP_CTRL) & S31_DUMP_CTRL_DONE); i++) {
	}
	REG_WRITE(S31_DUMP_CTRL, c);
	REG_WRITE(S31_DUMP_OWNER, 0);
	s31_window_exit(irq);
}

/* Receive gain */

void s31_gain_apply(void)
{
	uint32_t r = REG_READ(S31_AGC_FORCE) & ~S31_AGC_FORCE_BIT;

	if (gain_index < 0) {
		REG_WRITE(S31_AGC_FORCE, r);
		return;
	}
	/* The ring keeps 8 of the receiver's 10 bits: the table runs S31_GAIN_OFFSET higher than asked, which puts the
	 * noise floor a few 8-bit steps up (index 40: about -32 dBFS at 2300 MHz, the S31 Function CoreBoard's antenna)
	 * where the S3 has it a few 10-bit steps up. */
	const uint32_t index = MIN((uint32_t)gain_index + S31_GAIN_OFFSET, S31_GAIN_MAX);

	r = (r & ~S31_AGC_INDEX_M) | (index << 24);
	REG_WRITE(S31_AGC_FORCE, r);
	esp_rom_delay_us(5);
	REG_WRITE(S31_AGC_FORCE, r | S31_AGC_FORCE_BIT);
}

int esp_sdr_rx_set_gain(int index)
{
	if (index < ESP_SDR_RX_GAIN_AUTO || index > (int)S31_GAIN_MAX) return -EINVAL;
	sdr_mutex_lock(&s31_lock);
	gain_index = index;
	if (esp_sdr_ready) s31_gain_apply();
	sdr_mutex_unlock(&s31_lock);
	return 0;
}

/* The S3's baseband low-pass codes have no S31 counterpart found yet: the analog filter follows the channel width,
 * which the receive rate sets (s31_ring_start). Accepted and ignored. */
int esp_sdr_rx_set_lpf(int code)
{
	return code < ESP_SDR_RX_LPF_AUTO || code > ESP_SDR_RX_LPF_MAX ? -EINVAL : 0;
}

/* Synthesizer */

static uint32_t sdm_word(uint64_t hz)
{
	/* W = (f / 30 MHz - 32) * 2^19, rounded. */
	return (uint32_t)(((hz << S31_SDM_FRAC_BITS) - (32ULL * S31_SDM_REF_HZ << S31_SDM_FRAC_BITS) +
			   S31_SDM_REF_HZ / 2U) / S31_SDM_REF_HZ);
}

static uint64_t sdm_hz(uint32_t w)
{
	/* Hz, rounded, of word w: 30 MHz * (32 + w / 2^19). */
	return 32ULL * S31_SDM_REF_HZ + (((uint64_t)w * S31_SDM_REF_HZ + (1ULL << (S31_SDM_FRAC_BITS - 1))) >>
					 S31_SDM_FRAC_BITS);
}

static void sdm_write(uint32_t w)
{
	regi2c_ctrl_write_reg(S31_I2C_SDM, 0, 3, (uint8_t)(w >> 19));
	regi2c_ctrl_write_reg(S31_I2C_SDM, 0, 4, (uint8_t)(w >> 11));
	regi2c_ctrl_write_reg(S31_I2C_SDM, 0, 5, (uint8_t)(w >> 3));
	regi2c_ctrl_write_reg(S31_I2C_SDM, 0, 6, (uint8_t)(w & 7U));
}

static void cap_write(unsigned int cap)
{
	uint8_t r2;

	regi2c_ctrl_write_reg(S31_I2C_RFPLL, 0, 1, (uint8_t)cap);
	r2 = regi2c_ctrl_read_reg(S31_I2C_RFPLL, 0, 2);
	regi2c_ctrl_write_reg(S31_I2C_RFPLL, 0, 2, (uint8_t)((r2 & ~0x40U) | (((cap >> 8) & 1U) << 6)));
}

static bool pll_locked(void)
{
	return ((regi2c_ctrl_read_reg(S31_I2C_RFPLL, 0, 12) >> 2) & 3U) == 0U;
}

/* Capacitor codes known to lock, per whole MHz (a retune between a few frequencies skips the 512-code search). */
#define CAP_CACHE 8
static struct {
	uint16_t mhz;
	uint16_t cap;
} cap_cache[CAP_CACHE];
static unsigned int cap_cache_next;

static int cap_cached(uint32_t mhz)
{
	for (unsigned int i = 0; i < CAP_CACHE; i++)
		if (cap_cache[i].mhz == mhz) return cap_cache[i].cap;
	return -1;
}

/* Lock the VCO at the word just written: the cached code if it holds, else the middle of the longest locked run
 * of all 512 codes (runs are 7-9 codes wide; about 12 ms). */
static bool cap_lock(uint32_t mhz)
{
	unsigned int start = 0, len = 0, best_start = 0, best_len = 0;
	int cached = cap_cached(mhz);

	if (cached >= 0) {
		cap_write((unsigned int)cached);
		esp_rom_delay_us(20);
		if (pll_locked()) return true;
	}
	for (unsigned int cap = 0; cap < S31_VCO_CAPS; cap++) {
		cap_write(cap);
		esp_rom_delay_us(20);
		if (!pll_locked()) {
			len = 0;
			continue;
		}
		if (len++ == 0U) start = cap;
		if (len > best_len) {
			best_start = start;
			best_len = len;
		}
	}
	if (best_len == 0U) return false;
	const unsigned int cap = best_start + (best_len - 1U) / 2U;
	cap_write(cap);
	esp_rom_delay_us(20);
	if (!pll_locked()) return false;
	if (cached < 0) {
		cap_cache[cap_cache_next].mhz = (uint16_t)mhz;
		cap_cache[cap_cache_next].cap = (uint16_t)cap;
		cap_cache_next = (cap_cache_next + 1U) % CAP_CACHE;
	}
	return true;
}

/* The LO setting for want_hz: the crystal error scales every frequency, so asking for f / (1 + ppb) gives f. */
static uint64_t corrected_hz(uint64_t want_hz)
{
	const int64_t want = (int64_t)want_hz;
	const int64_t num = want * corr_ppb;
	const int64_t den = 1000000000LL + corr_ppb;

	return (uint64_t)(want - (num + (num < 0 ? -den / 2 : den / 2)) / den);
}

static int wifi_channel_for(uint32_t mhz)
{
	int ch = ((int)mhz - 2407 + 2) / 5;

	return ch < 1 ? 1 : ch > 13 ? 13 : ch;
}

static int set_wifi_channel(int ch)
{
	wifi_second_chan_t sec = WIFI_SECOND_CHAN_NONE;

	if (width_mhz == 40U) sec = ch <= 7 ? WIFI_SECOND_CHAN_ABOVE : WIFI_SECOND_CHAN_BELOW;
	return esp_wifi_set_channel((uint8_t)ch, sec) == ESP_OK ? 0 : -EIO;
}

/* Tune the LO to freq_mhz + esp_sdr_fofs_khz at the crystal correction; lock held. */
static int tune(void)
{
	const uint64_t want = (uint64_t)freq_mhz * 1000000U + (int64_t)esp_sdr_fofs_khz * 1000;
	const uint64_t exact = corrected_hz(want);
	const uint32_t w = sdm_word(exact);
	int ret = set_wifi_channel(wifi_channel_for(freq_mhz));

	if (ret != 0) return ret;
	sdm_write(w);
	if (!cap_lock(freq_mhz)) return -ERANGE;
	lo_residual_hz = (int32_t)((int64_t)sdm_hz(w) - (int64_t)exact);
	s31_gain_apply();
	return 0;
}

int s31_set_width(unsigned int mhz)
{
	static uint8_t proto_ax;
	const uint8_t proto_n = WIFI_PROTOCOL_11B | WIFI_PROTOCOL_11G | WIFI_PROTOCOL_11N;

	if (mhz == width_mhz) return 0;
	if (proto_ax == 0U && esp_wifi_get_protocol(WIFI_IF_STA, &proto_ax) != ESP_OK) return -EIO;
	/* 40 MHz channels need 802.11ax off (esp_wifi_set_bandwidth refuses BW40 with it). */
	if (esp_wifi_set_protocol(WIFI_IF_STA, mhz == 40U ? proto_n : proto_ax) != ESP_OK ||
	    esp_wifi_set_bandwidth(WIFI_IF_STA, mhz == 40U ? WIFI_BW40 : WIFI_BW20) != ESP_OK) {
		return -EIO;
	}
	width_mhz = mhz;
	return esp_sdr_ready ? tune() : 0;
}

/* Bring-up */

int s31_radio_up(void)
{
	wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
	esp_err_t err = esp_event_loop_create_default();

	if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) return -EIO;
	cfg.nvs_enable = 0;
	if (esp_wifi_init(&cfg) != ESP_OK || esp_wifi_set_storage(WIFI_STORAGE_RAM) != ESP_OK ||
	    esp_wifi_set_mode(WIFI_MODE_STA) != ESP_OK || esp_wifi_start() != ESP_OK ||
	    esp_wifi_set_ps(WIFI_PS_NONE) != ESP_OK || esp_wifi_set_promiscuous(true) != ESP_OK) {
		return -ENODEV;
	}
	if (set_wifi_channel(wifi_channel_for(freq_mhz)) != 0) return -EIO;
	sdr_sleep_ms(300);
	rftest_open_clk();
	/* One capture through the test library sets the lane select: modem_diag then carries the dump word. */
	sdr_irq_state_t irq = s31_window_enter();
	adctrig(1023, 0, 0, 1, 0, 0, 0, 0, 0, 0);
	s31_window_exit(irq);
	return 0;
}

int esp_sdr_init(void)
{
	int ret = 0;

	sdr_mutex_lock(&s31_lock);
	if (esp_sdr_ready) goto out;
	ret = s31_radio_up();
	if (ret == 0) ret = s31_ring_start(ESP_SDR_RATE_16MSPS);
	if (ret == 0) {
		esp_sdr_ready = true;
		ret = tune();
	}
	if (ret == 0) SDR_LOGI("receiver ready (ESP32-S31), %lu MHz", (unsigned long)freq_mhz);
	else SDR_LOGE("receiver start failed: %d", ret);
out:
	sdr_mutex_unlock(&s31_lock);
	return ret;
}

int esp_sdr_set_freq(uint32_t mhz)
{
	int ret;

	if (mhz < S31_TUNE_MIN_MHZ || mhz > S31_TUNE_MAX_MHZ) return -EINVAL;
	sdr_mutex_lock(&s31_lock);
	freq_mhz = mhz;
	ret = esp_sdr_ready ? tune() : 0;
	sdr_mutex_unlock(&s31_lock);
	return ret;
}

uint32_t esp_sdr_get_freq(void)
{
	return freq_mhz;
}

/* Reprogram the LO to the current frequency; the caller must already hold s31_lock. The transmit front end's Wi-Fi
 * tone warm-up reprograms the PLL onto a Wi-Fi channel, so the TX path reapplies the real carrier through this. */
int s31_tune_locked(void)
{
	return esp_sdr_ready ? tune() : 0;
}

int esp_sdr_set_freq_corr_ppb(int32_t ppb)
{
	int ret;

	if (ppb < -ESP_SDR_FREQ_CORR_MAX_PPB || ppb > ESP_SDR_FREQ_CORR_MAX_PPB) return -EINVAL;
	sdr_mutex_lock(&s31_lock);
	corr_ppb = ppb;
	ret = esp_sdr_ready ? tune() : 0;
	sdr_mutex_unlock(&s31_lock);
	return ret;
}

int32_t esp_sdr_get_freq_corr_ppb(void)
{
	return corr_ppb;
}

int32_t esp_sdr_get_lo_residual_hz(void)
{
	return lo_residual_hz;
}

int32_t esp_sdr_lo_residual_at_hz(uint32_t mhz)
{
	const uint64_t exact = corrected_hz((uint64_t)mhz * 1000000U);

	return (int32_t)((int64_t)sdm_hz(sdm_word(exact)) - (int64_t)exact);
}

/* Fast-lock: the capacitor cache above does its job on the S31; the S3's switches are accepted. */
void esp_sdr_fastlock_reset(void)
{
	sdr_mutex_lock(&s31_lock);
	memset(cap_cache, 0, sizeof(cap_cache));
	sdr_mutex_unlock(&s31_lock);
}

void esp_sdr_fastlock_enable(int on)
{
	(void)on;
}

int esp_sdr_fastlock_is_on(void)
{
	return 1;
}

void esp_sdr_fastlock_set_settle(uint32_t us)
{
	(void)us;
}

uint32_t esp_sdr_retune_settle_us(void)
{
	return 0U;
}
