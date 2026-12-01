/*
 * RSA family of the OTBN delegation bus.
 *
 * Client side: mbedtls_ls_otbn_rsa_modexp_encrypt()/_decrypt() pack a request
 * and hand it to the bus. There is no mbedtls RSA ALT override here on purpose
 * -- the local RSA OTBN support is a hook (mbedtls_rsa_public_otbn() and
 * friends in rsa_alt.c), not an ALT, so a delegated RSA call is always explicit.
 *
 * Server side: otbn_deleg_mbedtls_rsa_*() run the request on the local OTBN through
 * the byte-level backend in rsa_alt.c.
 */

#include <zephyr/kernel.h>

#include "otbn_delegation.h"
#include "ls_otbn_config.h"
#include "mbedtls_otbn_rsa_mbox.h"
#include "ls_otbn_err_mbedtls.h"
#include "mbedtls/platform_util.h"

/*
 * This translation unit is the RSA proxy family. CMake builds it only when the
 * family switch is on; keep the file self-describing for any build path that
 * compiles sources directly, so "family off" can never silently ship the
 * client entry points or the server handlers.
 */
#if !defined(CONFIG_MBEDTLS_LINKEDSEMI_OTBN_RSA_MBOX)
#error "mbedtls_otbn_rsa_mbox.c requires CONFIG_MBEDTLS_LINKEDSEMI_OTBN_RSA_MBOX"
#endif

#include <zephyr/logging/log.h>
LOG_MODULE_DECLARE(mbedtls_otbn_mbox, CONFIG_LINKEDSEMI_OTBN_LOG_LEVEL);

/* One knob for every OTBN request that crosses a core/driver boundary; this
 * bound is a safety net against a dead or wedged peer, not an expected
 * duration. */
#define OTBN_DELEG_TIMEOUT_RSA_MS LS_OTBN_REQUEST_TIMEOUT_MS

/* The OTBN RSA firmware implements these only; rsa_otbn_select_mode() returns 0
 * for anything else. */
#define RSA_MODULUS_2048_BYTES 256
#define RSA_MODULUS_3072_BYTES 384
#define RSA_MODULUS_4096_BYTES 512

/* Only the client path and the "local OTBN RSA present" server path use this;
 * the stub server path returns before validating, hence __maybe_unused. */
static bool __maybe_unused rsa_modulus_supported(size_t num_bytes)
{
	return num_bytes == RSA_MODULUS_2048_BYTES ||
	       num_bytes == RSA_MODULUS_3072_BYTES ||
	       num_bytes == RSA_MODULUS_4096_BYTES;
}

#if defined(CONFIG_MBEDTLS_LINKEDSEMI_OTBN_DELEGATION_CLIENT)

/* Every delegated payload is staged in the bus-owned buffer: the caller's
 * buffers are arbitrary (mbedtls mpis, stack arrays) and may share a cache
 * line with unrelated data, which whole-line cache maintenance must not
 * touch. acquire() also serializes callers, so two threads never see each
 * other's staged payload. */
static int rsa_modexp_call(uint8_t op, const uint8_t *in, const uint8_t *exp,
			   const uint8_t *n, uint32_t n_size_bits, uint8_t *out)
{
	struct otbn_delegate_params req = {0};
	const struct otbn_delegate_params *rpy;
	struct otbn_deleg_stage *stage;
	size_t num_bytes = n_size_bits / 8;
	uint8_t *arg[4];
	int err;
	int ret = 0;

	/* Reject a bit size that is not a whole number of bytes: dividing it
	 * would truncate 2049 bits to the accepted 2048-byte size. */
	if ((n_size_bits % 8U) != 0U || !rsa_modulus_supported(num_bytes)) {
		return ls_otbn_err_to_mbedtls(LS_OTBN_ERR_NOSUPP);
	}

	BUILD_ASSERT(OTBN_DELEG_STAGE_SLOTS >= 4 &&
		     OTBN_DELEG_STAGE_SLOT_BYTES >= RSA_MODULUS_4096_BYTES,
		     "staging slots are smaller than one RSA request");

	stage = otbn_deleg_stage_acquire();
	if (stage == NULL) {
		return ls_otbn_err_to_mbedtls(LS_OTBN_ERR_BUSY);
	}
	arg[0] = stage->slot[0];
	arg[1] = stage->slot[1];
	arg[2] = stage->slot[2];
	arg[3] = stage->slot[3];

	memcpy(arg[0], in, num_bytes);
	memcpy(arg[1], exp, num_bytes);
	memcpy(arg[2], n, num_bytes);
	memset(arg[3], 0, num_bytes);

	for (int i = 0; i < 4; i++) {
		otbn_deleg_cache_flush(arg[i], num_bytes);
	}

	req.op = op;
	req.arg[0] = n_size_bits;
	req.data[0] = arg[0];
	req.data[1] = arg[1];
	req.data[2] = arg[2];
	req.data[3] = arg[3];

	err = otbn_deleg_call(&req, OTBN_DELEG_TIMEOUT_RSA_MS);
	if (err) {
		ret = ls_otbn_err_to_mbedtls(err);
		goto exit;
	}

	rpy = otbn_deleg_reply();
	if (rpy->status != 0) {
		/* Crypto-layer failure: the serving core put the backend's exact
		 * value in arg[0]; restore it so the mbedtls contract holds. */
		if (rpy->status == LS_OTBN_ERR_MBEDTLS && rpy->arg[0] != 0) {
			ret = (int)(int32_t)rpy->arg[0];
		} else {
			ret = ls_otbn_err_to_mbedtls(rpy->status);
		}
		goto exit;
	}

	otbn_deleg_cache_invd(arg[3], num_bytes);
	memcpy(out, arg[3], num_bytes);

exit:
	/* The slots hold the private exponent and the plain input; do not leave
	 * them in shared SRAM once the request is over. */
	otbn_deleg_stage_wipe();
	otbn_deleg_stage_release();

	return ret;
}

int mbedtls_ls_otbn_rsa_modexp_encrypt(const uint8_t *in, const uint8_t *exp,
				       const uint8_t *n, uint32_t n_size_bits,
				       uint8_t *out)
{
	return rsa_modexp_call(OTBN_DELEG_OP_MBEDTLS_RSA_MODEXP_PUB, in, exp, n, n_size_bits, out);
}

int mbedtls_ls_otbn_rsa_modexp_decrypt(const uint8_t *in, const uint8_t *d,
				       const uint8_t *n, uint32_t n_size_bits,
				       uint8_t *out)
{
	return rsa_modexp_call(OTBN_DELEG_OP_MBEDTLS_RSA_MODEXP_PRV, in, d, n, n_size_bits, out);
}

#else /* server */

#if defined(CONFIG_MBEDTLS_RSA_LINKEDSEMI_OTBN_ALT)

static int rsa_modexp_server(const struct otbn_delegate_params *req,
			     struct otbn_delegate_params *reply, bool is_public)
{
	size_t num_bytes = req->arg[0] / 8;
	int err;

	/* See rsa_modexp_call(): a partial byte must not truncate into an
	 * accepted size (4097 bits would become 512 bytes). */
	if ((req->arg[0] % 8U) != 0U || !rsa_modulus_supported(num_bytes)) {
		LOG_WRN("delegation: unsupported RSA modulus %u bits", req->arg[0]);
		return LS_OTBN_ERR_NOSUPP;
	}

	otbn_deleg_cache_invd(req->data[0], num_bytes);
	otbn_deleg_cache_invd(req->data[1], num_bytes);
	otbn_deleg_cache_invd(req->data[2], num_bytes);

	err = mbedtls_ls_otbn_rsa_modexp(req->data[0], req->data[3], req->data[1],
					 req->data[2], num_bytes, is_public);
	if (err) {
		/* Same classification as the ECDSA family: the wire carries a
		 * driver code and the backend's exact value travels in arg[0]. */
		reply->arg[0] = (uint32_t)err;
		return LS_OTBN_ERR_MBEDTLS;
	}

	otbn_deleg_cache_flush(req->data[3], num_bytes);
	reply->data[3] = req->data[3];
	return 0;
}

#else /* !CONFIG_MBEDTLS_RSA_LINKEDSEMI_OTBN_ALT */

/* The op stays in the bus' table even when the peer core has no local OTBN RSA:
 * answering with a clean error is better than a link error on a configuration
 * that only looks wrong at the very end of a build. */
static int rsa_modexp_server(const struct otbn_delegate_params *req,
			     struct otbn_delegate_params *reply, bool is_public)
{
	ARG_UNUSED(req);
	ARG_UNUSED(reply);
	ARG_UNUSED(is_public);

	LOG_WRN("delegation: RSA request received but the local OTBN RSA is off");
	return LS_OTBN_ERR_NOSUPP;
}

#endif /* CONFIG_MBEDTLS_RSA_LINKEDSEMI_OTBN_ALT */

int otbn_deleg_mbedtls_rsa_modexp_pub(const struct otbn_delegate_params *req,
			      struct otbn_delegate_params *reply)
{
	return rsa_modexp_server(req, reply, true);
}

int otbn_deleg_mbedtls_rsa_modexp_prv(const struct otbn_delegate_params *req,
			      struct otbn_delegate_params *reply)
{
	return rsa_modexp_server(req, reply, false);
}

#endif /* CONFIG_MBEDTLS_LINKEDSEMI_OTBN_DELEGATION_CLIENT */
