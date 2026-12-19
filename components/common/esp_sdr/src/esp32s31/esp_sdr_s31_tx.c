/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * ESP32-S31 transmit: not available yet. The S3 plays computed I/Q from SRAM banks through its DAC; no such
 * playback path is known on the S31 so far. Every entry point refuses (-ENOTSUP, NULL, rate 0), so the LTE stack
 * builds and fails a sign-in cleanly at its first transmission.
 */

#include <errno.h>

#include "s31_priv.h"

int esp_sdr_tx_set_gain(int index)
{
	(void)index;
	return -ENOTSUP;
}

int esp_sdr_tx_set_lpf(int code_a, int code_b)
{
	(void)code_a;
	(void)code_b;
	return -ENOTSUP;
}

uint32_t esp_sdr_tx_rate_hz(enum esp_sdr_rate rate)
{
	(void)rate;
	return 0U;
}

int esp_sdr_tx_loop_begin_on(enum esp_sdr_rate rate, uint32_t mhz)
{
	(void)rate;
	(void)mhz;
	return -ENOTSUP;
}

int esp_sdr_tx_loop_end_on(uint32_t mhz)
{
	(void)mhz;
	return -ENOTSUP;
}

uint32_t *esp_sdr_tx_loop_buf(int bank, size_t *words)
{
	(void)bank;
	if (words != NULL) *words = 0U;
	return NULL;
}

void esp_sdr_tx_cpu_own(void)
{
}

void esp_sdr_tx_loop_end(void)
{
}

int esp_sdr_tx_fire_frame(const size_t counts[3], uint32_t target_cycle)
{
	(void)counts;
	(void)target_cycle;
	return -ENOTSUP;
}
