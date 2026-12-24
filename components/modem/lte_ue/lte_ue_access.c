/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Random access: PRACH, RAR, Msg3 and its HARQ, Msg4, PUCCH ACK, SR, the attempt and run loop. */
#include <errno.h>
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include <esp_sdr/dl_decode.h>
#include <esp_sdr/esp_sdr.h>
#include <esp_sdr/esp_sdr_rx.h>
#include <esp_sdr/esp_sdr_tx.h>
#include <esp_sdr/msg3_real.h>

#include "lte_ue_priv.h"
#include "s3_lte_attach.h"
#include "sdr_os.h"

#include "s3_lte_dl.h"
#include "s3_lte_nas.h"
#include "s3_lte_up.h"

extern struct rach_session session;

#if CONFIG_IDF_TARGET_ESP32S31
/* The radio serializes access attempts. Retain the matched Msg4 until the capture and decode calls unwind. */
static struct {
	struct esp_sdr_rar rar;
	uint64_t cycle;
	unsigned subframe;
	int ack_result;
	size_t length;
	uint8_t pdu[ESP_SDR_MSG4_CODEBLOCK_BYTES];
} pending_msg4;
#endif

int rach_request_sr(struct lte_ue *ue, const struct rach_options *options,
			   const struct esp_sdr_rar *rar, int subframe, uint64_t msg4_cycle,
			   const uint8_t *msg4, size_t size)
{
	struct esp_sdr_rrc_setup_sr sr;
	int ret = esp_sdr_msg4_setup_request(msg4, size, options->ccch, &sr);
	if (ret != 1 || !sr.sr_present) {
		lte_print(ue, "rach_msg3: SR config result=%d", ret);
		return ret < 0 ? ret : -ENOMSG;
	}
	/* SR period 5 ms (I_SR 0-4) or 10 ms (I_SR 5-14); with 5 ms every other occasion is used. */
	if (sr.index > 14) {
		lte_print(ue, "rach_msg3: SR config index %u needs a different timing pattern", sr.index);
		lte_note_sub(ue, LTE_NOTE_SETUP_UNSUPPORTED, sr.index);
		return -ENOTSUP;
	}
	unsigned sr_subframe = sr.index < 5 ? sr.index : sr.index - 5U;
	unsigned delta = (sr_subframe + 10U - (unsigned)subframe) % 10U;
	uint64_t target = msg4_cycle + (uint64_t)delta * cycles_per_subframe +
			  (int64_t)rach_uplink_offset_cycles(rar->timing_advance);
	delta += 10U * s3_lte_sr_skip(&target, sdr_cycles64(), 9U * cycles_per_subframe,
				      10U * cycles_per_subframe);
	struct esp_sdr_pucch1a_config cfg = rach_pucch(&options->common, sr.resource, sr_subframe);
	/* A positive format 1 SR, on the dedicated SR resource from RRCConnectionSetup. */
	ret = rach_send_pucch(options, &cfg, false, (uint32_t)target);
	if (ret != 0) {
		lte_print(ue, "rach_msg3: SR rnti=0x%04x transaction=%u resource=%u index=%u sf=%u "
			    "after_msg4=%u result=%d",
			    rar->temp_crnti, sr.transaction, sr.resource, sr.index, sr_subframe, delta, ret);
	}
	return ret == 0 ? (int)delta : ret;
}

int rach_request_sr_ded(struct lte_ue *ue, const struct rach_options *options, const struct esp_sdr_rar *rar,
			unsigned subframe, unsigned tti0, uint64_t msg4_cycle, unsigned resource, unsigned index)
{
	static const struct { uint8_t first, period; } table[] = {
		{0, 5}, {5, 10}, {15, 20}, {35, 40}, {75, 80}, {155, 2}, {157, 1}, {158, 0},
	};
	if (index > 157U) return -ENOTSUP;
	unsigned i = 0;
	while (index >= table[i + 1U].first) i++;
	const unsigned period = table[i].period, offset = index - table[i].first;
	unsigned delta = (offset + period - tti0 % period) % period;
	uint64_t target = msg4_cycle + (uint64_t)delta * cycles_per_subframe +
			  (int64_t)rach_uplink_offset_cycles(rar->timing_advance);
	delta += period * s3_lte_sr_skip(&target, sdr_cycles64(), 9U * cycles_per_subframe, period * cycles_per_subframe);
	const unsigned sf = (subframe + delta) % 10U;
	struct esp_sdr_pucch1a_config cfg = rach_pucch(&options->common, resource, sf);
	const int ret = rach_send_pucch(options, &cfg, false, (uint32_t)target);
	if (ret != 0) {
		lte_print(ue, "rach_msg3: SR ded resource=%u index=%u sf=%u after_msg4=%u result=%d", resource, index, sf,
			  delta, ret);
	}
	return ret == 0 ? (int)delta : ret;
}

static bool rach_handle_msg4(struct lte_ue *ue, const struct rar_capture *candidate,
			     const struct esp_sdr_rar *rar, const struct rach_options *options,
			     bool report_miss, bool from_span)
{
	const struct esp_sdr_rx_burst *burst = &candidate->burst;
	uint64_t expected = candidate->cycle;
	unsigned subframe = candidate->subframe;
	int start = esp_sdr_dl_refine_cp(burst->words, (int)burst->count, candidate->start);
	uint16_t rnti = rar->temp_crnti;
	uint8_t pdu[ESP_SDR_MSG4_CODEBLOCK_BYTES];
	int grant_cce;
	int length;
#if CONFIG_IDF_TARGET_ESP32S31
	if (from_span) {
		length = esp_sdr_msg4_from_span_segment(burst->words, (int)burst->count, start, subframe, rnti,
							pdu, sizeof(pdu), &grant_cce);
	} else
#else
	(void)from_span;
#endif
	{
		length = esp_sdr_msg4_from_capture(burst->words, (int)burst->count, start, subframe, rnti,
						   pdu, sizeof(pdu), &grant_cce);
	}
	int matched = length > 0 ? esp_sdr_msg4_matches_request(pdu, length, options->ccch) : 0;
	if (!report_miss && matched != 1 && length >= 0) return false;
	struct esp_sdr_rar updated = *rar;
	struct esp_sdr_rrc_setup_sr sr = {0};
	if (matched == 1) {
		(void)esp_sdr_msg4_setup_request(pdu, length, options->ccch, &sr);
		if (sr.ta_present) {
			updated.timing_advance = CLAMP((int)rar->timing_advance + sr.ta_command - 31, 0, 1282);
		}
	}
	int ack_repeat = -ENOMSG;
	if (matched == 1) {
		const unsigned resource = options->common.n1pucch + (unsigned)grant_cce;
		struct esp_sdr_pucch1a_config cfg = rach_pucch(&options->common, resource, (subframe + 4U) % 10U);
		uint32_t target = (uint32_t)expected + 4U * cycles_per_subframe +
				  (uint32_t)rach_uplink_offset_cycles(rar->timing_advance);
		/* No repeat ACKs after a late one: they would delay the SetupComplete seed search. */
		ack_repeat = rach_send_pucch(options, &cfg, true, target);
	}
	if (matched == 1) {
#if CONFIG_IDF_TARGET_ESP32S31
		if (!ue->knock.trying) {
			pending_msg4.rar = updated;
			pending_msg4.cycle = expected;
			pending_msg4.subframe = subframe;
			pending_msg4.ack_result = ack_repeat;
			pending_msg4.length = (size_t)length;
			memcpy(pending_msg4.pdu, pdu, pending_msg4.length);
		}
#else
		struct rach_setup_uplink setup = {
			.options = options, .rar = &updated, .msg4_cycle = expected,
			.msg4_subframe = subframe,
		};
		rach_probe_staged_setup(ue, &setup, pdu, length, ack_repeat);
#endif
	}
	if (length > 0 && matched != 1) lte_note(ue, LTE_NOTE_MSG4_OTHER);
	return matched == 1;
}

#if !CONFIG_IDF_TARGET_ESP32S31
/* Msg4 repeats every 8 subframes: when both captures of the aimed pair come too late, aim 8 later
 * (msg4_aim_pairs in all); an empty decoded pair ends the aim. esp_sdr_rx_capture_at refuses a start over 6 ms
 * ahead, so a pair over 5 ms away is slept to 3.5 ms first. late: us past the pair's first capture start. */
static bool rach_capture_msg4_candidate(struct lte_ue *ue, const struct rar_capture *capture,
				       uint32_t delta, const struct esp_sdr_rar *rar,
				       const struct rach_options *options)
{
	struct rar_capture first, second;
	bool caught = false;
	for (unsigned try = 0; try < msg4_aim_pairs; try++) {
		const unsigned at = delta + 8U * try;
		const int64_t when = (int64_t)(capture->cycle + at * cycles_per_subframe) -
				     (int64_t)msg4_capture_lead_us * cycles_per_us;
		const int late = (int)CLAMP(((int64_t)sdr_cycles64() - when) / cycles_per_us, INT16_MIN, INT16_MAX);
		if (late < -5000) sdr_sleep_us(-late - 3500);
		int ret = rach_receive_msg4(capture, at, 12000, &first);
		if (ret == 0) {
			size_t capacity;
			uint32_t *saved = esp_sdr_tx_loop_buf(2, &capacity);
			if (saved && capacity >= first.burst.count) {
				memcpy(saved, first.burst.words, first.burst.count * sizeof(*saved));
				first.burst.words = saved;
				int next = rach_receive_msg4(capture, at + 1, ESP_SDR_SAMPLES_MAX, &second);
				caught = rach_handle_msg4(ue, &first, rar, options, true, false) ||
					 (next == 0 && rach_handle_msg4(ue, &second, rar, options, true, false));
				break;
			}
		}
		if (ret != 0) {
			ret = rach_receive_msg4(capture, at + 1, ESP_SDR_SAMPLES_MAX, &first);
		}
		if (ret == 0) {
			caught = rach_handle_msg4(ue, &first, rar, options, true, false);
			break;
		}
	}
	return caught;
}
#endif

static void rach_scan_msg4(struct lte_ue *ue, const struct rar_capture *rar_capture,
			   unsigned first, unsigned end, const struct esp_sdr_rar *rar,
			   const struct rach_options *options)
{
	unsigned captured = 0;
	for (unsigned delta = first; delta <= end; delta++) {
		struct rar_capture candidate;
		if (rach_receive_msg4(rar_capture, delta, ESP_SDR_SAMPLES_MAX, &candidate) != 0) continue;
		captured++;
		if (rach_handle_msg4(ue, &candidate, rar, options, false, false)) return;
	}
	lte_print(ue, "rach_msg3: contention timer expired, checked %u additional subframes", captured);
}

#if CONFIG_IDF_TARGET_ESP32S31
static bool rach_capture_msg4_span(struct lte_ue *ue, const struct rar_capture *rar_capture, unsigned first,
				   const struct esp_sdr_rar *rar, const struct rach_options *options)
{
	const uint64_t first_subframe = rar_capture->cycle + (uint64_t)first * cycles_per_subframe;
	const uint64_t at = first_subframe - msg4_capture_lead_us * cycles_per_us;
	if (sdr_cycles64() >= at) return false;

	/* Three 960 us segments start 20, 60 and 100 us before their respective subframes. Each keeps the
	 * full control region and the early PDSCH symbols. Capture them all before running a decoder. */
	struct esp_sdr_rx_span span = {0};
	int ret = esp_sdr_rx_capture_span_at(ESP_SDR_RATE_16MSPS, ESP_SDR_RX_SPAN_MAX, at, 6000,
					    NULL, NULL, &span);
	if (ret != 0 || span.segs != ESP_SDR_RX_SPAN_BANKS) return false;
	const uint32_t cycles_per_sample = sdr_cycles_per_sec() / esp_sdr_rx_rate_hz(ESP_SDR_RATE_16MSPS);
	uint64_t observed = span.t0;
	for (unsigned i = 0; i < span.segs; i++) {
		struct rar_capture candidate = {
			.cycle = first_subframe + i * cycles_per_subframe,
			.subframe = (rar_capture->subframe + first + i) % 10U,
			.burst = {.words = (uint32_t *)span.seg[i].words, .count = span.seg[i].count},
		};
		candidate.start = rach_fft_start(candidate.cycle, observed);
		if (rach_handle_msg4(ue, &candidate, rar, options, false, true)) return true;
		observed += (uint64_t)span.seg[i].count * cycles_per_sample;
	}
	return false;
}
#endif

static void rach_observe_tx_feedback(struct lte_ue *ue, const struct rar_capture *capture,
				     uint32_t tx_delta_sf, uint32_t rb, const struct esp_sdr_rar *rar,
				     const struct rach_options *options)
{
#if CONFIG_IDF_TARGET_ESP32S31
	(void)rb;
	/* The eNB can send Msg4 at +5, +6 or +7. Decoding the earlier PHICH would run past those slots. */
	if (rach_capture_msg4_span(ue, capture, tx_delta_sf + 5U, rar, options)) return;
	rach_scan_msg4(ue, capture, tx_delta_sf + 8U, tx_delta_sf + options->common.contention_timer, rar, options);
#else
	uint32_t delta_sf = tx_delta_sf + 4;
	struct rar_capture feedback = {
		.cycle = capture->cycle + delta_sf * cycles_per_subframe,
		.subframe = (capture->subframe + delta_sf) % 10,
	};
	/* First Msg4 copy at RAR + 26..28: the three subframes are captured back to back before any decode (2-8 ms).
	 * The first two are short (12000 samples, symbols 0-5) kept in banks 1 and 2, the third in the capture bank. */
	uint64_t when = feedback.cycle - msg4_capture_lead_us * cycles_per_us;
	uint64_t observed;

	if (sdr_cycles64() >= when) {
		return;
	}
	int ret = esp_sdr_rx_capture_at(ESP_SDR_RATE_16MSPS, 12000, &feedback.burst,
					when, 6000, &observed);
	if (ret != 0) {
		return;
	}
	feedback.start = rach_fft_start(feedback.cycle, observed);
	struct rar_capture look[3] = {feedback};
	unsigned looks = 1;
	while (looks < 3) {
		size_t capacity;
		uint32_t *saved = esp_sdr_tx_loop_buf((int)looks, &capacity);
		struct esp_sdr_rx_burst *last = &look[looks - 1].burst;
		if (!saved || capacity < last->count) break;
		memcpy(saved, last->words, last->count * sizeof(*saved));
		last->words = saved;
		if (rach_receive_msg4(capture, delta_sf + looks, looks == 2 ? ESP_SDR_SAMPLES_MAX : 12000,
				      &look[looks]) != 0) break;
		looks++;
	}
	feedback = look[0];
	int start = esp_sdr_dl_refine_cp(feedback.burst.words, feedback.burst.count, feedback.start);
	float correlation = 0.0f;

	int ack = esp_sdr_phich_ack(feedback.burst.words, feedback.burst.count, start, feedback.subframe, rb,
				    &correlation);
	for (unsigned i = 0; i < looks; i++) {
		if (rach_handle_msg4(ue, &look[i], rar, options, false, false)) return;
	}
	if (ack == 1 && rach_capture_msg4_candidate(ue, capture, delta_sf + rach_msg4_after_phich, rar, options)) return;
	rach_scan_msg4(ue, capture, delta_sf + 1U, tx_delta_sf + options->common.contention_timer, rar, options);
#endif
}

static int rach_harq_retry(struct lte_ue *ue, const struct esp_sdr_rar *rar,
			   uint32_t rb, uint32_t length, uint32_t mcs, const struct rar_capture *capture,
			   const struct rach_options *options, unsigned initial_delta)
{
	static const uint8_t redundancy_versions[] = {2, 3, 1, 0};
	/* FDD feedback four subframes after each Msg3; retries 8 subframes apart, RV 0, 2, 3, 1. */
	const unsigned retries = rach_msg3_retry_index(options);
	uint32_t tx_delta_sf = initial_delta + 8U * retries;
	uint32_t slot = 2U * ((capture->subframe + tx_delta_sf) % 10U);
	uint32_t rv = redundancy_versions[retries - 1];
	int ret = rach_encode_request(rar, options, rb, length, mcs, slot, rv);
	if (ret == 0) ret = msg3_real_stage_begin((float)options->msg3_cfo_hz);
	if (ret != 0) {
#if CONFIG_IDF_TARGET_ESP32S31
		lte_print(ue, "rach_msg3: rnti=0x%04x staging start failed (%d)", rar->temp_crnti, ret);
#endif
		return ret;
	}

	ret = msg3_real_stage_finish();

	const uint32_t target = (uint32_t)capture->cycle + tx_delta_sf * cycles_per_subframe +
				(uint32_t)rach_uplink_offset_cycles(rar->timing_advance);
	if (ret == 0 && (int32_t)(target - sdr_cycles32()) <= 0) ret = -ETIME;
	if (ret == 0) {
		uint32_t setup = target - (uint32_t)rach_msg3_tx_lead_us * cycles_per_us;
		while ((int32_t)(setup - sdr_cycles32()) > 0) {
		}
		ret = rach_fire_msg3(target);
	}
	if (ret == 0 && ue->knock.trying) {
		ue->knock.fired = true;
		ue->knock.msg3 = target;
	} else if (ret == 0) {
		lte_note(ue, LTE_NOTE_MSG3);
		rach_observe_tx_feedback(ue, capture, tx_delta_sf, rb, rar, options);
	}
	return ret;
}

static int rach_schedule_msg3(struct lte_ue *ue, const struct esp_sdr_rar *rar,
			      const struct rar_capture *capture,
			      const struct rach_options *options)
{
	unsigned grant = rar->ul_grant;
	if ((grant & (BIT(19) | BIT(0))) != 0 ||
	    rar->temp_crnti < 0x000bU || rar->temp_crnti > 0xfff3U ||
	    rar->timing_advance > 1282U) {
		lte_print(ue, "rach_msg3: unsupported RAR uplink grant");
		return -ENOTSUP;
	}
	uint32_t rb, length;
	if (riv_to_rb((grant >> 9) & 0x3ffU, 50, &rb, &length) != 0) {
		return -EINVAL;
	}
	const uint32_t mcs = (grant >> 5) & 15U;
	const unsigned initial_delta = 6U + ((grant >> 1) & 1U);
	return rach_harq_retry(ue, rar, rb, length, mcs, capture, options, initial_delta);
}

/* The settings rach_run changes between tries: the CFOs (auto) and the PRACH RB (SIB2). */
static bool rach_options_valid(const struct rach_options *options)
{
	return options->prach_cfo_hz >= -20000 && options->prach_cfo_hz <= 20000 &&
	       options->prach_rb >= -1 && options->prach_rb <= 44 &&
	       options->msg3_cfo_hz >= -7500 && options->msg3_cfo_hz <= 7500;
}

static int rach_decode_and_send(struct lte_ue *ue, const struct rach_options *options,
				const struct rar_capture *capture, struct rach_response *response)
{
	uint8_t pdu[ESP_SDR_RAR_CODEBLOCK_BYTES];
	response->matched = false;

	int ret = esp_sdr_rar_from_ra_capture(capture->burst.words, capture->burst.count,
					     capture->start, capture->subframe, prach_ra_rnti(options->prach_subframe),
					     pdu, sizeof(pdu));
	if (ret <= 0) {
#if !CONFIG_IDF_TARGET_ESP32S31
		lte_print(ue, "rach_msg3: RAR SF%d decode result=%d", capture->subframe, ret);
#endif
		return ret < 0 ? ret : -ENOMSG;
	}
	struct esp_sdr_rar rars[ESP_SDR_RAR_MAX_RESPONSES];
	int count = esp_sdr_rar_parse_with_backoff(pdu, (size_t)ret, rars, ARRAY_SIZE(rars),
						  &response->backoff_ms);
	if (count < 0) {
		return count;
	}
	const struct esp_sdr_rar *selected = NULL;
	for (int i = 0; i < count; i++) {
		if (rars[i].rapid != (unsigned)options->rapid) continue;
		if (selected) return -EBADMSG;
		selected = &rars[i];
		response->matched = true;
	}
	if (selected) {
		lte_note(ue, LTE_NOTE_RAR);
		ue->knock.ta = (uint16_t)selected->timing_advance;
		ue->knock.rar_cycle = capture->cycle;
		ue->knock.rar_subframe = (uint8_t)capture->subframe;
		ret = rach_schedule_msg3(ue, selected, capture, options);
		/* After the radio work: the RAR -> Msg3 gap has no room for console output. */
		if (!ue->knock.trying) {
			lte_print(ue, "lte: RAR rnti=0x%04x ta=%u", selected->temp_crnti, selected->timing_advance);
		}
	} else {
		ret = -ENOMSG;
#if !CONFIG_IDF_TARGET_ESP32S31
		lte_print(ue, "rach_msg3: no RAR for preamble %ld in SF%d",
			    options->rapid, capture->subframe);
#endif
	}
	return ret;
}

static int rach_receive_rar_pair(struct lte_ue *ue, const struct rach_options *options,
				 uint64_t prach_cycle)
{
	struct rar_capture first, second;
	int ret = rach_capture_response(ue, options, prach_cycle, prach_rar_subframe(options->prach_subframe, 0), true,
					&first);
	bool have_first = ret == 0;
	if (have_first) {
		/* The ADC reuses bank 0: keep the first burst in a spare bank until the second capture is done. */
		size_t capacity;
		uint32_t *saved = esp_sdr_tx_loop_buf(2, &capacity);
		if (!saved || capacity < first.burst.count) return -ENOSPC;
		memcpy(saved, first.burst.words, first.burst.count * sizeof(*saved));
		first.burst.words = saved;
	}
	int next = rach_capture_response(ue, options, prach_cycle, prach_rar_subframe(options->prach_subframe, 1), false,
					 &second);
	struct rach_response response = {0};
#if CONFIG_IDF_TARGET_ESP32S31
	/* The lab eNB answers in the second subframe. Try it first so a soft-decode miss in the earlier window
	 * cannot consume the preparation time. Keep the earlier capture for cells that answer there. */
	if (next == 0) {
		const int second_ret = rach_decode_and_send(ue, options, &second, &response);
		if (response.matched || !have_first) return second_ret;
	}
	if (have_first) return rach_decode_and_send(ue, options, &first, &response);
#else
	if (have_first) {
		ret = rach_decode_and_send(ue, options, &first, &response);
		if (response.matched) return ret;
	}
	if (next == 0) return rach_decode_and_send(ue, options, &second, &response);
#endif
	lte_print(ue, "rach_msg3: RAR SF%u capture failed (%d)", prach_rar_subframe(options->prach_subframe, 1) % 10U,
		  next);
	return have_first ? ret : next;
}

/* Msg3's DMRS for the slot that follows a PRACH in options->prach_subframe, made ahead of the RAR. */
static int rach_prepare_dmrs(const struct rach_options *options)
{
	unsigned slot = prach_msg3_slot(options->prach_subframe, rach_msg3_retry_index(options));
#if CONFIG_IDF_TARGET_ESP32S31
	/* Match the preferred RAR window for a grant without UL delay. */
	slot = (slot + 2U) % 20U;
#endif
	return msg3_real_prepare_dmrs(3, slot, ESP_SDR_DL_PCI);
}

static int rach_attempt(struct lte_ue *ue, struct rach_options *options, const struct lte_prach_fixture *preamble)
{
	uint64_t prach_cycle;
	const unsigned prepared = options->prach_subframe;
	int ret = rach_find_occasion(ue, options, &prach_cycle);
	/* An occasion in another subframe (configurations other than 3): its Msg3 DMRS, before the timed part. */
	if (ret == 0 && options->prach_subframe != prepared) ret = rach_prepare_dmrs(options);
	if (ret != 0) return ret;
	ret = rach_send_preamble(ue, options, preamble, (uint32_t)prach_cycle);
	if (ret != 0) {
		(void)rach_tune(ue, "DL", cell_dl_mhz);
		return ret;
	}
	if (esp_sdr_get_freq() != (uint32_t)cell_dl_mhz) {
		ret = rach_tune(ue, "DL", cell_dl_mhz);
		if (ret != 0) return ret;
	}
	return rach_receive_rar_pair(ue, options, prach_cycle);
}

#if CONFIG_IDF_TARGET_ESP32S31
static SDR_NOINLINE void rach_start_pending_setup(struct lte_ue *ue, const struct rach_options *options)
{
	struct rach_setup_uplink setup = {
		.options = options, .rar = &pending_msg4.rar, .msg4_cycle = pending_msg4.cycle,
		.msg4_subframe = pending_msg4.subframe,
	};
	rach_probe_staged_setup(ue, &setup, pending_msg4.pdu, pending_msg4.length, pending_msg4.ack_result);
	pending_msg4.length = 0;
}
#endif

int rach_run(struct lte_ue *ue, struct rach_options *options)
{
	/* A session ends with its attempt; a knock try keeps it. */
	if (!ue->knock.trying) session.s.started = 0;
	if (!rach_options_valid(options)) {
		return -EINVAL;
	}
	const struct lte_prach_fixture *preamble = lte_prach_preamble(ue);
	if (!preamble) return -EINVAL;
	lte_note(ue, LTE_NOTE_RADIO);
	int ret = msg3_real_prepare_rach_request(options->ccch);
	if (ret != 0) {
		return ret;
	}
#if !CONFIG_IDF_TARGET_ESP32S31
	ret = rach_prepare_dmrs(options);
	if (ret != 0) {
		return ret;
	}
#endif
	/* -ERANGE (a PLL setting outside its window) is not an error here. */
	ret = esp_sdr_set_freq_corr_ppb(ue->config.xtal_ppb);
	if (ret != 0 && ret != -ERANGE) {
		lte_error(ue, "rar_catch: cal %d", ret);
		return ret;
	}
	(void)esp_sdr_rx_set_gain(40);
	esp_sdr_dl_set_pci(ESP_SDR_DL_PCI);
	esp_sdr_fastlock_enable(1);
	lte_note(ue, LTE_NOTE_SYNC);
	if (!ue->knock.trying) {
		ret = rach_apply_system_info(ue, options);
		if (ret != 0) return ret;
	}
#if CONFIG_IDF_TARGET_ESP32S31
	/* SIB2 tells us whether the cell supports the later opportunity. */
	ret = rach_prepare_dmrs(options);
	if (ret != 0) return ret;
#endif
	/* Cache the corrected UL PLL profiles before the timed sequence. */
	ret = rach_tune(ue, "UL", cell_ul_mhz);
	if (ret != 0) {
		return ret;
	}
	ret = rach_tune(ue, "PRACH", cell_prach_lo_mhz);
	if (ret != 0) {
		return ret;
	}
#if CONFIG_IDF_TARGET_ESP32S31
	if (!ue->knock.trying) pending_msg4.length = 0;
	ret = rach_attempt(ue, options, preamble);
	if (ret == 0 && !ue->knock.trying && pending_msg4.length != 0U) {
		rach_start_pending_setup(ue, options);
	}
	return ret;
#else
	return rach_attempt(ue, options, preamble);
#endif
}
