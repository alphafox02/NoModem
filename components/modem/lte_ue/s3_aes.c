/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* AES-128 for Milenage and NAS/AS security (s3_lte_sec.h) over the SoftSIM's software AES: the round keys are
 * expanded once per key into the caller's struct, with no heap. */
#include <errno.h>
#include <string.h>

#include "crypto/common.h"
#include "crypto/aes_i.h"
#include "s3_lte_sec.h"

_Static_assert(sizeof(((struct s3_aes128 *)0)->rk) == AES_PRIV_SIZE, "AES-128 round key layout");

int s3_aes128_key(struct s3_aes128 *aes, const uint8_t key[16])
{
	const int rounds = rijndaelKeySetupEnc(aes->rk, key, 128);

	if (rounds < 0) return -EIO;
	aes->rk[AES_PRIV_NR_POS] = (u32)rounds;
	return 0;
}

void s3_aes128_block(const struct s3_aes128 *aes, const uint8_t in[16], uint8_t out[16])
{
	/* aes_encrypt() only reads the round keys (aes-internal-enc.c). */
	aes_encrypt((void *)(uintptr_t)aes->rk, in, out);
}

void s3_aes128_wipe(struct s3_aes128 *aes)
{
	volatile uint8_t *byte = (volatile uint8_t *)aes;

	for (size_t i = 0; i < sizeof(*aes); i++) byte[i] = 0;
}

/* One block under key, for Milenage (third_party/onomondo-uicc). */
int aes_128_encrypt_block(const uint8_t *key, const uint8_t *input, uint8_t *output)
{
	struct s3_aes128 aes;
	const int rc = s3_aes128_key(&aes, key);

	if (rc == 0) s3_aes128_block(&aes, input, output);
	s3_aes128_wipe(&aes);
	return rc;
}
