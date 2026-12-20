/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The 10 MHz PRACH preamble in the "prach" flash partition: made on the chip (prach_gen.c) for the cell's root
 * sequence, zero correlation zone and RAPID, once per change, then sent from flash like a built-in table. */
#include <errno.h>
#include <string.h>

#include <esp_partition.h>
#include <esp_rom_crc.h>
#include <esp_sdr/esp_sdr_tx.h>
#include <esp_sdr/msg3_real.h>

#include "lte_ue_priv.h"
#include "phy10_priv.h"
#include "prach_gen.h"
#include "sdr_os.h"

/* The partition: the DAC words, then the key (written last: a broken write leaves no valid key). */
struct prach_key {
	uint32_t version;	/* the generator's: a changed generator makes new words */
	uint16_t root;
	uint8_t zcz, rapid;
	uint32_t crc;		/* of the words */
};
enum {
	/* A distinct version per rate so a chip reflashed across the S3/S31 split regenerates its fixture. */
#if CONFIG_IDF_TARGET_ESP32S3
	prach_version = 0x31415250U,	/* "PRA1": 40 MS/s, 36125 words */
#else
	prach_version = 0x32415250U,	/* "PRA2": 16 MS/s, 14450 words */
#endif
	prach_bytes = PRACH_GEN_WORDS * sizeof(uint32_t),
	prach_erase = (prach_bytes + sizeof(struct prach_key) + 4095U) & ~4095U,
};
_Static_assert(sizeof(struct prach_work) <= 2U * 65536U, "the work area fits the TX staging window");

static const esp_partition_t *partition;
static const uint32_t *stored;	/* the partition, mapped */
static bool crc_bad;		/* the stored words do not match the key's checksum */
static bool write_failed;	/* no second erase after a failed write (until reset) */
/* Split of the stored preamble across the three TX banks (sums to PRACH_GEN_WORDS). The S3's banks hold up to
 * 16380 words; the S31's are the three 10580-word aligned banks of its playback window, so its 14450 words split in
 * three near-equal chunks that also leave room for fire_frame's two 14-sample seams. */
#if CONFIG_IDF_TARGET_ESP32S3
static const size_t chunk_len[3] = {16380, 16380, 3365};
#else
static const size_t chunk_len[3] = {4817, 4817, 4816};
#endif
static const uint32_t *chunks[3];
static const struct lte_prach_fixture preamble = {.chunks = chunks, .lengths = chunk_len};

const struct lte_prach_fixture *lte_prach_preamble(struct lte_ue *ue)
{
	if (stored) return &preamble;
	esp_partition_mmap_handle_t handle;
	const void *map;
	partition = esp_partition_find_first(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_ANY, "prach");
	if (!partition || partition->size < prach_erase ||
	    esp_partition_mmap(partition, 0, prach_erase, ESP_PARTITION_MMAP_DATA, &map, &handle) != ESP_OK) {
		lte_error(ue, "rach: no \"prach\" flash partition (partitions.csv)");
		return NULL;
	}
	stored = map;
	const struct prach_key *key = (const void *)(stored + PRACH_GEN_WORDS);
	/* Once per boot, before any radio timing. */
	crc_bad = esp_rom_crc32_le(0, (const uint8_t *)stored, prach_bytes) != key->crc;
	for (unsigned i = 0, off = 0; i < 3; off += chunk_len[i], i++) chunks[i] = stored + off;
	return &preamble;
}

struct prach_writer {
	size_t at;
	uint32_t crc;
	uint64_t write_cycles;
};

static int prach_write(const uint32_t *words, unsigned count, void *arg)
{
	struct prach_writer *w = arg;
	const uint64_t start = sdr_cycles64();
	const esp_err_t err = esp_partition_write(partition, w->at, words, count * sizeof(*words));
	w->write_cycles += sdr_cycles64() - start;
	w->crc = esp_rom_crc32_le(w->crc, (const uint8_t *)words, count * sizeof(*words));
	w->at += count * sizeof(*words);
	return err == ESP_OK ? 0 : -EIO;
}

int phy10_prach_prepare(struct lte_ue *ue, unsigned root, unsigned zcz, unsigned rapid)
{
	const struct prach_key *key = (const void *)(stored + PRACH_GEN_WORDS);
	struct prach_key want = {prach_version, (uint16_t)root, (uint8_t)zcz, (uint8_t)rapid, key->crc};
	if (!crc_bad && memcmp(key, &want, sizeof(want)) == 0) return 0;
	if (write_failed) return -EIO;
	/* Between captures (no capture runs, esp_sdr has no interrupts); the flash calls stop the cache and the
	 * other core and mask the non-IRAM interrupts. */
#if CONFIG_IDF_TARGET_ESP32S3
	/* The work area: TX banks 2 and 1, back to back. */
	size_t n1, n2;
	uint32_t *b1 = esp_sdr_tx_loop_buf(1, &n1), *b2 = esp_sdr_tx_loop_buf(2, &n2);
	if (!b1 || !b2 || b2 + n2 != b1) return -ENOMEM;
	struct prach_work *work = (struct prach_work *)b2;
#else
	/* The S31's three staging banks are one contiguous SRAM window: borrow the whole of it as the work area. */
	size_t n0, n1, n2;
	uint32_t *b0 = esp_sdr_tx_loop_buf(0, &n0), *b1 = esp_sdr_tx_loop_buf(1, &n1);
	uint32_t *b2 = esp_sdr_tx_loop_buf(2, &n2);
	if (!b0 || !b1 || !b2 || b0 + n0 != b1 || b1 + n1 != b2 ||
	    (n0 + n1 + n2) * sizeof(uint32_t) < sizeof(struct prach_work)) {
		return -ENOMEM;
	}
	struct prach_work *work = (struct prach_work *)b0;
#endif
	lte_print(ue, "rach: making the preamble for root %u, zone %u, RAPID %u", root, zcz, rapid);
	const uint64_t start = sdr_cycles64();
	struct prach_writer w = {0};
	int ret = esp_partition_erase_range(partition, 0, prach_erase) == ESP_OK ? 0 : -EIO;
	const uint64_t erased = sdr_cycles64();
	if (ret == 0) ret = prach_gen(work, root, zcz, rapid, prach_write, &w);
	want.crc = w.crc;
	if (ret == 0 && esp_partition_write(partition, prach_bytes, &want, sizeof(want)) != ESP_OK) ret = -EIO;
	/* Read back through the mapping (the write flushed its cache lines). */
	if (ret == 0 && (esp_rom_crc32_le(0, (const uint8_t *)stored, prach_bytes) != w.crc ||
			 memcmp(key, &want, sizeof(want)) != 0)) ret = -EIO;
	const uint64_t end = sdr_cycles64();
	crc_bad = write_failed = ret != 0;
	const unsigned ms = cycles_per_us * 1000U;
	lte_print(ue, "rach: preamble %s: generation %u ms, flash erase %u ms, write %u ms", ret ? "not stored" : "stored",
		  (unsigned)((end - erased - w.write_cycles) / ms), (unsigned)((erased - start) / ms),
		  (unsigned)(w.write_cycles / ms));
	if (ret != 0) {
		lte_error(ue, "rach: preamble flash write failed (%d): no access until reset", ret);
		return ret;
	}
	/* The try ends (LTE_UE_ERR_PREAMBLE_MADE): the next one starts fresh, its timing as always. */
	lte_note(ue, LTE_NOTE_PREAMBLE);
	return -EAGAIN;
}
