/*
 * ECDSA family of the OTBN delegation bus.
 *
 * Client side: mbedtls_ls_otbn_ecdsa_genkey()/_sign()/_verify() -- the explicit
 * entry points -- pack a request and hand it to the bus. When the build also
 * asks the delegation to BE the ECDSA alternative, the plain mbedtls_ecdsa_*
 * names forward here as well (see the bottom of this file).
 *
 * Server side: otbn_deleg_mbedtls_ecdsa_*() execute the request with the local OTBN
 * through mbedtls_ecdsa_*.
 */

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/entropy.h>
#include <string.h>

#include "mbedtls/bignum.h"
#include "mbedtls/ecdsa.h"
#include "mbedtls/ecdsa_alt.h"
#include "mbedtls/ecp.h"
#include "mbedtls/platform_util.h"

#include "otbn_delegation.h"
#include "ls_otbn_config.h"
#include "mbedtls_otbn_ecdsa_mbox.h"
#include "ls_otbn_err_mbedtls.h"

/*
 * This translation unit is the ECDSA proxy family. CMake builds it only when
 * the family switch is on; keep the file self-describing for any build path
 * that compiles sources directly, so "family off" can never silently ship the
 * client entry points or the server handlers.
 */
#if !defined(CONFIG_MBEDTLS_LINKEDSEMI_OTBN_ECDSA_MBOX)
#error "mbedtls_otbn_ecdsa_mbox.c requires CONFIG_MBEDTLS_LINKEDSEMI_OTBN_ECDSA_MBOX"
#endif

#include <zephyr/logging/log.h>
LOG_MODULE_DECLARE(mbedtls_otbn_mbox, CONFIG_LINKEDSEMI_OTBN_LOG_LEVEL);

#define MAX_OTBN_CURVE_LEN 48 /* P384 -> 384 bit == 48 byte */

/* One knob for every OTBN request that crosses a core/driver boundary. */
#define OTBN_DELEG_TIMEOUT_ECDSA_MS LS_OTBN_REQUEST_TIMEOUT_MS

/* Importing a peer result of a fixed curve size can only fail on allocation.
 * Report mbedtls's own code (BUFFER_TOO_SMALL is reserved for an input that
 * does not fit the curve) and jump to the caller's exit label so its
 * key/nonce scratch buffers are zeroized on this path too. */
#define ECDSA_MPI_READ(dst, src, len)                                        \
	do {                                                                 \
		err = mbedtls_mpi_read_binary_le((dst), (src), (len));       \
		if (err != 0) {                                              \
			goto exit;                                           \
		}                                                            \
	} while (0)

/* Same, for the server handlers: they report through `err` and the shared
 * cleanup at `out` rather than returning straight away, so a partially
 * initialised context still gets freed. */
#define ECDSA_MPI_READ_S(err_out, dst, src, len)                             \
	do {                                                                 \
		(err_out) = mbedtls_mpi_read_binary_le((dst), (src), (len));  \
		if ((err_out) != 0) {                                        \
			goto out;                                            \
		}                                                            \
	} while (0)

/* Exporting into a fixed-size buffer can fail the same way; do not leave it
 * unchecked -- a silently empty private key or signature would be sent to the
 * peer as if it were real. */
#define ECDSA_MPI_WRITE(x, buf, len)                                         \
	do {                                                                 \
		if (mbedtls_mpi_write_binary_le((x), (buf), (len)) != 0) {   \
			return MBEDTLS_ERR_ECP_BUFFER_TOO_SMALL;             \
		}                                                            \
	} while (0)

#if defined(CONFIG_MBEDTLS_LINKEDSEMI_OTBN_DELEGATION_CLIENT)

static size_t ecdsa_curve_size(mbedtls_ecp_group_id gid)
{
	if (gid == MBEDTLS_ECP_DP_SECP384R1) {
		return 48;
	}
	if (gid == MBEDTLS_ECP_DP_SECP256R1 || gid == MBEDTLS_ECP_DP_SM2) {
		return 32;
	}
	return 0;
}

/* Restore an mbedtls-parity return value from a reply. A crypto-layer failure
 * carries the backend's exact code in arg[0]; every other status is a driver
 * code and is translated. */
static int ecdsa_peer_rc(const struct otbn_delegate_params *rpy)
{
	if (rpy->status == LS_OTBN_ERR_MBEDTLS && rpy->arg[0] != 0) {
		return (int)(int32_t)rpy->arg[0];
	}

	return ls_otbn_err_to_mbedtls(rpy->status);
}

int mbedtls_ls_otbn_ecdsa_genkey(mbedtls_ecdsa_context *ctx, mbedtls_ecp_group_id gid,
				 int (*f_rng)(void *, unsigned char *, size_t), void *p_rng)
{
	int err;
	struct otbn_deleg_stage *stage = NULL;
	uint8_t *public_key;
	uint8_t *private_key;
	uint8_t *seed;
	size_t n_size = ecdsa_curve_size(gid);
	struct otbn_delegate_params req = {0};
	const struct otbn_delegate_params *rpy;

	/* The peer's whitelist is the same set; failing here saves a round trip. */
	if (n_size == 0) {
		err = ls_otbn_err_to_mbedtls(LS_OTBN_ERR_NOSUPP);
		goto exit;
	}

	/* Payloads go through the bus-owned staging buffer: it is line aligned
	 * (so the cache maintenance never touches a neighbouring line) and the
	 * acquire also serializes concurrent callers. */
	stage = otbn_deleg_stage_acquire();
	if (stage == NULL) {
		err = ls_otbn_err_to_mbedtls(LS_OTBN_ERR_BUSY);
		goto exit;
	}
	private_key = stage->slot[0];
	public_key = stage->slot[1];
	seed = stage->slot[2];

	/* mbedtls_ecdsa_genkey() loads the group and callers rely on ctx->grp
	 * afterwards (mbedtls_ecp_check_pubkey(), point export). Keep that. */
	err = mbedtls_ecp_group_load(&ctx->private_grp, gid);
	if (err) {
		goto exit;
	}

	/* With a caller RNG the seed is generated here and carried to the peer;
	 * without one the peer supplies its own entropy. */
	if (f_rng != NULL) {
		err = f_rng(p_rng, seed, n_size);
		if (err != 0) {
			goto exit;
		}
		otbn_deleg_cache_flush(seed, MAX_OTBN_CURVE_LEN);
	} else {
		ARG_UNUSED(p_rng);
	}

	otbn_deleg_cache_flush(private_key, MAX_OTBN_CURVE_LEN);
	otbn_deleg_cache_flush(public_key, MAX_OTBN_CURVE_LEN * 2);

	req.arg[0] = (uint32_t)gid;
	req.data[0] = private_key;
	req.data[1] = public_key;
	if (f_rng != NULL) {
		req.op = OTBN_DELEG_OP_MBEDTLS_ECDSA_GENKEY_RNG;
		req.data[2] = seed;
	} else {
		req.op = OTBN_DELEG_OP_MBEDTLS_ECDSA_GENKEY;
	}

	err = otbn_deleg_call(&req, OTBN_DELEG_TIMEOUT_ECDSA_MS);
	if (err) {
		err = ls_otbn_err_to_mbedtls(err);
		goto exit;
	}
	rpy = otbn_deleg_reply();
	if (rpy->status != 0) {
		/* Peer reported a failure: its result buffers are not valid. */
		err = ecdsa_peer_rc(rpy);
		goto exit;
	}

	otbn_deleg_cache_invd(private_key, n_size);
	otbn_deleg_cache_invd(public_key, n_size * 2);
	ECDSA_MPI_READ(&ctx->private_d, private_key, n_size);
	ECDSA_MPI_READ(&ctx->private_Q.private_X, public_key, n_size);
	ECDSA_MPI_READ(&ctx->private_Q.private_Y, public_key + n_size, n_size);
	/* data[1] carries affine X||Y; set Z=1 so this is a real affine point
	 * rather than the Z==0 point at infinity that check_pubkey() rejects. */
	err = mbedtls_mpi_lset(&ctx->private_Q.private_Z, 1);
	if (err != 0) {
		goto exit;
	}

	LOG_HEXDUMP_DBG(rpy->data[0], n_size, "private key");
	LOG_HEXDUMP_DBG(rpy->data[1], n_size * 2, "public_x key");
	err = 0;

exit:
	if (stage != NULL) {
		/* The slots carried the generated private key and the seed. */
		otbn_deleg_stage_wipe();
		otbn_deleg_stage_release();
	}
	return err;
}

int mbedtls_ls_otbn_ecdsa_sign(mbedtls_ecp_group *grp, mbedtls_mpi *r, mbedtls_mpi *s,
			       const mbedtls_mpi *d, const unsigned char *buf, size_t blen,
			       int (*f_rng)(void *, unsigned char *, size_t), void *p_rng)
{
	int err;
	/* Derived from the whitelist rather than from grp->nbits: the slots
	 * below are MAX_OTBN_CURVE_LEN wide, and a group this proxy does not
	 * support (secp521r1, ...) would yield a larger n_size and overflow
	 * them. Validating here also fails before spending a round trip. */
	size_t n_size = ecdsa_curve_size(grp->id);
	size_t buf_len;
	struct otbn_deleg_stage *stage = NULL;
	uint8_t *r_buf;
	uint8_t *s_buf;
	uint8_t *private_key;
	uint8_t *user_buf;
	struct otbn_delegate_params req = {0};
	const struct otbn_delegate_params *rpy;

	if (n_size == 0) {
		err = ls_otbn_err_to_mbedtls(LS_OTBN_ERR_NOSUPP);
		goto exit;
	}

	stage = otbn_deleg_stage_acquire();
	if (stage == NULL) {
		err = ls_otbn_err_to_mbedtls(LS_OTBN_ERR_BUSY);
		goto exit;
	}
	private_key = stage->slot[0];
	user_buf = stage->slot[1];
	r_buf = stage->slot[2];
	s_buf = stage->slot[3];

	buf_len = blen > n_size ? n_size : blen;

	memcpy(user_buf, buf, buf_len);
	/* Same value as ECDSA_MPI_WRITE(), but through `exit` so the key copy is
	 * wiped even on this path. */
	if (mbedtls_mpi_write_binary_le(d, private_key, n_size) != 0) {
		err = MBEDTLS_ERR_ECP_BUFFER_TOO_SMALL;
		goto exit;
	}

	/* With a caller RNG the nonce is generated here; r_buf doubles as the
	 * nonce input and the r output. Without one the peer supplies the nonce. */
	if (f_rng != NULL) {
		err = f_rng(p_rng, r_buf, n_size);
		if (err != 0) {
			goto exit;
		}
		otbn_deleg_cache_flush(r_buf, MAX_OTBN_CURVE_LEN);
	} else {
		ARG_UNUSED(p_rng);
	}

	otbn_deleg_cache_flush(private_key, MAX_OTBN_CURVE_LEN);
	otbn_deleg_cache_flush(user_buf, MAX_OTBN_CURVE_LEN);
	/* r/s are outputs. Clean any dirty stack line before the peer writes them;
	 * otherwise an eviction while this call waits could write stale data back
	 * over the peer's result. */
	otbn_deleg_cache_flush(r_buf, MAX_OTBN_CURVE_LEN);
	otbn_deleg_cache_flush(s_buf, MAX_OTBN_CURVE_LEN);

	req.arg[0] = (uint32_t)grp->id;
	req.arg[1] = (uint32_t)buf_len;
	req.data[0] = private_key;
	req.data[1] = user_buf;
	req.data[2] = r_buf;
	req.data[3] = s_buf;
	if (f_rng != NULL) {
		req.op = OTBN_DELEG_OP_MBEDTLS_ECDSA_SIGN_RNG;
	} else {
		req.op = OTBN_DELEG_OP_MBEDTLS_ECDSA_SIGN;
	}

	err = otbn_deleg_call(&req, OTBN_DELEG_TIMEOUT_ECDSA_MS);
	if (err) {
		err = ls_otbn_err_to_mbedtls(err);
		goto exit;
	}
	rpy = otbn_deleg_reply();
	if (rpy->status != 0) {
		err = ecdsa_peer_rc(rpy);
		goto exit;
	}

	otbn_deleg_cache_invd(r_buf, n_size);
	otbn_deleg_cache_invd(s_buf, n_size);
	ECDSA_MPI_READ(r, r_buf, n_size);
	ECDSA_MPI_READ(s, s_buf, n_size);

	LOG_HEXDUMP_DBG(rpy->data[2], n_size, "sign r_buf");
	LOG_HEXDUMP_DBG(rpy->data[3], n_size, "sign s_buf");
	err = 0;

exit:
	if (stage != NULL) {
		/* The slots carried the private key, the nonce and the message. */
		otbn_deleg_stage_wipe();
		otbn_deleg_stage_release();
	}
	return err;
}

int mbedtls_ls_otbn_ecdsa_verify(mbedtls_ecp_group *grp,
				 const unsigned char *buf, size_t blen,
				 const mbedtls_ecp_point *Q,
				 const mbedtls_mpi *r,
				 const mbedtls_mpi *s)
{
	int err;
	size_t n_size = ecdsa_curve_size(grp->id);
	size_t buf_len;
	struct otbn_deleg_stage *stage;
	uint8_t *r_buf;
	uint8_t *s_buf;
	uint8_t *user_buf;
	uint8_t *public_key;
	struct otbn_delegate_params req = {0};
	const struct otbn_delegate_params *rpy;

	/* See the note in _sign(): derive the size from the whitelist so an
	 * unsupported group cannot overflow the slots. */
	if (n_size == 0) {
		return ls_otbn_err_to_mbedtls(LS_OTBN_ERR_NOSUPP);
	}

	stage = otbn_deleg_stage_acquire();
	if (stage == NULL) {
		return ls_otbn_err_to_mbedtls(LS_OTBN_ERR_BUSY);
	}
	public_key = stage->slot[0];
	user_buf = stage->slot[1];
	r_buf = stage->slot[2];
	s_buf = stage->slot[3];

	buf_len = blen > n_size ? n_size : blen;

	memcpy(user_buf, buf, buf_len);
	ECDSA_MPI_WRITE(&Q->private_X, public_key, n_size);
	ECDSA_MPI_WRITE(&Q->private_Y, public_key + n_size, n_size);
	ECDSA_MPI_WRITE(r, r_buf, n_size);
	ECDSA_MPI_WRITE(s, s_buf, n_size);

	otbn_deleg_cache_flush(public_key, MAX_OTBN_CURVE_LEN * 2);
	otbn_deleg_cache_flush(user_buf, MAX_OTBN_CURVE_LEN);
	otbn_deleg_cache_flush(r_buf, MAX_OTBN_CURVE_LEN);
	otbn_deleg_cache_flush(s_buf, MAX_OTBN_CURVE_LEN);

	req.op = OTBN_DELEG_OP_MBEDTLS_ECDSA_VERIFY;
	req.arg[0] = (uint32_t)grp->id;
	req.arg[1] = (uint32_t)buf_len;
	req.data[0] = public_key;
	req.data[1] = user_buf;
	req.data[2] = r_buf;
	req.data[3] = s_buf;

	err = otbn_deleg_call(&req, OTBN_DELEG_TIMEOUT_ECDSA_MS);
	if (err) {
		err = ls_otbn_err_to_mbedtls(err);
		goto exit;
	}
	rpy = otbn_deleg_reply();
	if (rpy->status != 0) {
		LOG_DBG("ecdsa verification failed or input parameters are incorrect");
	}
	err = ecdsa_peer_rc(rpy);

exit:
	otbn_deleg_stage_wipe();
	otbn_deleg_stage_release();
	return err;
}

/* Only when the build asks the delegation to BE the ECDSA alternative do we
 * take the mbedtls entry points over, so that anything reaching ECDSA through
 * the mbedtls API (TLS, pk, ...) is delegated as well. Otherwise ecdsa_alt.c
 * (local OTBN) or ecdsa.c (software) owns these symbols and defining them here
 * would collide -- this is what keeps the delegation client independent of the
 * OTBN ECDSA alternative switch.
 * The proxy body itself lives in the mbedtls_ls_otbn_ecdsa_* functions above:
 * those are built and callable by name whenever the delegation client is
 * enabled, regardless of this option. See mbedtls_otbn_crypto_mbox.h.
 */
#if defined(CONFIG_MBEDTLS_ECDSA_LINKEDSEMI_OTBN_ALT_VIA_DELEGATION)
int mbedtls_ecdsa_genkey(mbedtls_ecdsa_context *ctx, mbedtls_ecp_group_id gid,
			 int (*f_rng)(void *, unsigned char *, size_t), void *p_rng)
{
	return mbedtls_ls_otbn_ecdsa_genkey(ctx, gid, f_rng, p_rng);
}

int mbedtls_ecdsa_sign(mbedtls_ecp_group *grp, mbedtls_mpi *r, mbedtls_mpi *s,
		       const mbedtls_mpi *d, const unsigned char *buf, size_t blen,
		       int (*f_rng)(void *, unsigned char *, size_t), void *p_rng)
{
	return mbedtls_ls_otbn_ecdsa_sign(grp, r, s, d, buf, blen, f_rng, p_rng);
}

int mbedtls_ecdsa_verify(mbedtls_ecp_group *grp,
			 const unsigned char *buf, size_t blen,
			 const mbedtls_ecp_point *Q,
			 const mbedtls_mpi *r,
			 const mbedtls_mpi *s)
{
	return mbedtls_ls_otbn_ecdsa_verify(grp, buf, blen, Q, r, s);
}
#endif /* CONFIG_MBEDTLS_ECDSA_LINKEDSEMI_OTBN_ALT_VIA_DELEGATION */

#else /* server */

static const struct device *otbn_deleg_trng = DEVICE_DT_GET(DT_CHOSEN(zephyr_entropy));

static int ecdsa_server_get_random(void *unused, unsigned char *buf, size_t size)
{
	ARG_UNUSED(unused);
	return entropy_get_entropy(otbn_deleg_trng, buf, size);
}

/* One-shot RNG: serves the client-supplied seed/nonce exactly once. The OTBN
 * alt ignores the f_rng return value, so the handler also checks `used` after
 * the operation. */
struct otbn_deleg_rng_once {
	const uint8_t *bytes;
	size_t size;
	bool used;
};

static int otbn_deleg_rng_once(void *ctx, unsigned char *buf, size_t size)
{
	struct otbn_deleg_rng_once *rng = ctx;

	if (rng->used || size != rng->size) {
		memset(buf, 0, size);
		return MBEDTLS_ERR_ECP_RANDOM_FAILED;
	}
	memcpy(buf, rng->bytes, size);
	rng->used = true;
	return 0;
}

static bool ecdsa_curve_supported(mbedtls_ecp_group_id gid)
{
	return gid == MBEDTLS_ECP_DP_SECP384R1 || gid == MBEDTLS_ECP_DP_SECP256R1 ||
	       gid == MBEDTLS_ECP_DP_SM2;
}

static void ecdsa_ctx_init(mbedtls_ecdsa_context *ctx, mbedtls_mpi *r, mbedtls_mpi *s)
{
	mbedtls_ecp_group_init(&ctx->private_grp);
	mbedtls_mpi_init(&ctx->private_Q.private_X);
	mbedtls_mpi_init(&ctx->private_Q.private_Y);
	mbedtls_mpi_init(&ctx->private_Q.private_Z);
	mbedtls_mpi_init(&ctx->private_d);
	mbedtls_mpi_init(r);
	mbedtls_mpi_init(s);
}

static void ecdsa_ctx_free(mbedtls_ecdsa_context *ctx, mbedtls_mpi *r, mbedtls_mpi *s)
{
	mbedtls_ecp_group_free(&ctx->private_grp);
	mbedtls_mpi_free(&ctx->private_Q.private_X);
	mbedtls_mpi_free(&ctx->private_Q.private_Y);
	mbedtls_mpi_free(&ctx->private_Q.private_Z);
	mbedtls_mpi_free(&ctx->private_d);
	mbedtls_mpi_free(r);
	mbedtls_mpi_free(s);
}

int otbn_deleg_mbedtls_ecdsa_genkey(const struct otbn_delegate_params *req,
			    struct otbn_delegate_params *reply)
{
	mbedtls_ecdsa_context ctx;
	mbedtls_mpi r, s;
	mbedtls_ecp_group_id gid = (mbedtls_ecp_group_id)req->arg[0];
	uint8_t curve_size;
	int err;

	if (!ecdsa_curve_supported(gid)) {
		LOG_WRN("delegation: unsupported curve 0x%x", (unsigned int)gid);
		return LS_OTBN_ERR_NOSUPP;
	}

	ecdsa_ctx_init(&ctx, &r, &s);
	err = mbedtls_ecp_group_load(&ctx.private_grp, gid);
	if (err) {
		goto out;
	}
	curve_size = (ctx.private_grp.nbits + 7) / 8;

	otbn_deleg_cache_invd(req->data[0], MAX_OTBN_CURVE_LEN);
	otbn_deleg_cache_invd(req->data[1], MAX_OTBN_CURVE_LEN * 2);

	err = mbedtls_ecdsa_genkey(&ctx, gid, ecdsa_server_get_random, NULL);
	if (err) {
		goto out;
	}

	mbedtls_mpi_write_binary_le(&ctx.private_d, req->data[0], curve_size);
	mbedtls_mpi_write_binary_le(&ctx.private_Q.private_X, req->data[1], curve_size);
	mbedtls_mpi_write_binary_le(&ctx.private_Q.private_Y, req->data[1] + curve_size, curve_size);
	otbn_deleg_cache_flush(req->data[0], MAX_OTBN_CURVE_LEN);
	otbn_deleg_cache_flush(req->data[1], MAX_OTBN_CURVE_LEN * 2);
	reply->data[0] = req->data[0];
	reply->data[1] = req->data[1];

	LOG_HEXDUMP_DBG(req->data[0], curve_size, "private key");
	LOG_HEXDUMP_DBG(req->data[1], curve_size * 2, "public_x key");

out:
	ecdsa_ctx_free(&ctx, &r, &s);
	/* The wire carries driver codes only; the exact backend value travels in
	 * arg[0] so the mbedtls-parity client can restore it. */
	if (err != 0 && !ls_otbn_err_is_custom(err)) {
		reply->arg[0] = (uint32_t)err;
		err = LS_OTBN_ERR_MBEDTLS;
	}
	return err;
}

int otbn_deleg_mbedtls_ecdsa_sign(const struct otbn_delegate_params *req,
			  struct otbn_delegate_params *reply)
{
	mbedtls_ecdsa_context ctx;
	mbedtls_mpi r, s;
	mbedtls_ecp_group_id gid = (mbedtls_ecp_group_id)req->arg[0];
	uint8_t curve_size;
	int err;

	if (!ecdsa_curve_supported(gid)) {
		LOG_WRN("delegation: unsupported curve 0x%x", (unsigned int)gid);
		return LS_OTBN_ERR_NOSUPP;
	}

	ecdsa_ctx_init(&ctx, &r, &s);
	err = mbedtls_ecp_group_load(&ctx.private_grp, gid);
	if (err) {
		goto out;
	}
	curve_size = (ctx.private_grp.nbits + 7) / 8;

	otbn_deleg_cache_invd(req->data[0], curve_size);
	otbn_deleg_cache_invd(req->data[1], req->arg[1]);
	ECDSA_MPI_READ_S(err, &ctx.private_d, req->data[0], curve_size);

	err = mbedtls_ecdsa_sign(&ctx.private_grp, &r, &s, &ctx.private_d,
				 req->data[1], req->arg[1], ecdsa_server_get_random, NULL);
	if (err) {
		goto out;
	}

	mbedtls_mpi_write_binary_le(&r, req->data[2], curve_size);
	mbedtls_mpi_write_binary_le(&s, req->data[3], curve_size);
	otbn_deleg_cache_flush(req->data[2], MAX_OTBN_CURVE_LEN);
	otbn_deleg_cache_flush(req->data[3], MAX_OTBN_CURVE_LEN);
	reply->data[2] = req->data[2];
	reply->data[3] = req->data[3];

	LOG_HEXDUMP_DBG(req->data[2], curve_size, "sign r_buf");
	LOG_HEXDUMP_DBG(req->data[3], curve_size, "sign s_buf");

out:
	ecdsa_ctx_free(&ctx, &r, &s);
	/* The wire carries driver codes only; the exact backend value travels in
	 * arg[0] so the mbedtls-parity client can restore it. */
	if (err != 0 && !ls_otbn_err_is_custom(err)) {
		reply->arg[0] = (uint32_t)err;
		err = LS_OTBN_ERR_MBEDTLS;
	}
	return err;
}

int otbn_deleg_mbedtls_ecdsa_genkey_rng(const struct otbn_delegate_params *req,
				struct otbn_delegate_params *reply)
{
	mbedtls_ecdsa_context ctx;
	mbedtls_mpi r, s;
	mbedtls_ecp_group_id gid = (mbedtls_ecp_group_id)req->arg[0];
	__aligned(CONFIG_DCACHE_LINE_SIZE) uint8_t seed_buf[OTBN_DELEG_LINE_LEN(MAX_OTBN_CURVE_LEN)];
	struct otbn_deleg_rng_once rng;
	uint8_t curve_size;
	int err;

	if (!ecdsa_curve_supported(gid)) {
		LOG_WRN("delegation: unsupported curve 0x%x", (unsigned int)gid);
		return LS_OTBN_ERR_NOSUPP;
	}
	if (req->data[2] == NULL) {
		return LS_OTBN_ERR_INVAL;
	}

	ecdsa_ctx_init(&ctx, &r, &s);
	err = mbedtls_ecp_group_load(&ctx.private_grp, gid);
	if (err) {
		goto out;
	}
	curve_size = (ctx.private_grp.nbits + 7) / 8;

	otbn_deleg_cache_invd(req->data[0], MAX_OTBN_CURVE_LEN);
	otbn_deleg_cache_invd(req->data[1], MAX_OTBN_CURVE_LEN * 2);
	otbn_deleg_cache_invd(req->data[2], curve_size);
	memcpy(seed_buf, req->data[2], curve_size);
	rng.bytes = seed_buf;
	rng.size = curve_size;
	rng.used = false;

	err = mbedtls_ecdsa_genkey(&ctx, gid, otbn_deleg_rng_once, &rng);
	if (err == 0 && !rng.used) {
		err = MBEDTLS_ERR_ECP_RANDOM_FAILED;
	}
	if (err) {
		goto out;
	}

	mbedtls_mpi_write_binary_le(&ctx.private_d, req->data[0], curve_size);
	mbedtls_mpi_write_binary_le(&ctx.private_Q.private_X, req->data[1], curve_size);
	mbedtls_mpi_write_binary_le(&ctx.private_Q.private_Y, req->data[1] + curve_size, curve_size);
	otbn_deleg_cache_flush(req->data[0], MAX_OTBN_CURVE_LEN);
	otbn_deleg_cache_flush(req->data[1], MAX_OTBN_CURVE_LEN * 2);
	reply->data[0] = req->data[0];
	reply->data[1] = req->data[1];

	LOG_HEXDUMP_DBG(req->data[0], curve_size, "private key");
	LOG_HEXDUMP_DBG(req->data[1], curve_size * 2, "public_x key");

out:
	mbedtls_platform_zeroize(seed_buf, sizeof(seed_buf));
	ecdsa_ctx_free(&ctx, &r, &s);
	/* The wire carries driver codes only; the exact backend value travels in
	 * arg[0] so the mbedtls-parity client can restore it. */
	if (err != 0 && !ls_otbn_err_is_custom(err)) {
		reply->arg[0] = (uint32_t)err;
		err = LS_OTBN_ERR_MBEDTLS;
	}
	return err;
}

int otbn_deleg_mbedtls_ecdsa_sign_rng(const struct otbn_delegate_params *req,
			      struct otbn_delegate_params *reply)
{
	mbedtls_ecdsa_context ctx;
	mbedtls_mpi r, s;
	mbedtls_ecp_group_id gid = (mbedtls_ecp_group_id)req->arg[0];
	__aligned(CONFIG_DCACHE_LINE_SIZE) uint8_t nonce_buf[OTBN_DELEG_LINE_LEN(MAX_OTBN_CURVE_LEN)];
	struct otbn_deleg_rng_once rng;
	uint8_t curve_size;
	int err;

	if (!ecdsa_curve_supported(gid)) {
		LOG_WRN("delegation: unsupported curve 0x%x", (unsigned int)gid);
		return LS_OTBN_ERR_NOSUPP;
	}
	if (req->data[2] == NULL) {
		return LS_OTBN_ERR_INVAL;
	}

	ecdsa_ctx_init(&ctx, &r, &s);
	err = mbedtls_ecp_group_load(&ctx.private_grp, gid);
	if (err) {
		goto out;
	}
	curve_size = (ctx.private_grp.nbits + 7) / 8;

	otbn_deleg_cache_invd(req->data[0], curve_size);
	otbn_deleg_cache_invd(req->data[1], req->arg[1]);
	otbn_deleg_cache_invd(req->data[2], curve_size);
	ECDSA_MPI_READ_S(err, &ctx.private_d, req->data[0], curve_size);
	memcpy(nonce_buf, req->data[2], curve_size);
	rng.bytes = nonce_buf;
	rng.size = curve_size;
	rng.used = false;

	err = mbedtls_ecdsa_sign(&ctx.private_grp, &r, &s, &ctx.private_d,
				 req->data[1], req->arg[1], otbn_deleg_rng_once, &rng);
	if (err == 0 && !rng.used) {
		err = MBEDTLS_ERR_ECP_RANDOM_FAILED;
	}
	if (err) {
		goto out;
	}

	/* r overwrites the nonce in data[2]; the client reads it back. */
	mbedtls_mpi_write_binary_le(&r, req->data[2], curve_size);
	mbedtls_mpi_write_binary_le(&s, req->data[3], curve_size);
	otbn_deleg_cache_flush(req->data[2], MAX_OTBN_CURVE_LEN);
	otbn_deleg_cache_flush(req->data[3], MAX_OTBN_CURVE_LEN);
	reply->data[2] = req->data[2];
	reply->data[3] = req->data[3];

	LOG_HEXDUMP_DBG(req->data[2], curve_size, "sign r_buf");
	LOG_HEXDUMP_DBG(req->data[3], curve_size, "sign s_buf");

out:
	mbedtls_platform_zeroize(nonce_buf, sizeof(nonce_buf));
	ecdsa_ctx_free(&ctx, &r, &s);
	/* The wire carries driver codes only; the exact backend value travels in
	 * arg[0] so the mbedtls-parity client can restore it. */
	if (err != 0 && !ls_otbn_err_is_custom(err)) {
		reply->arg[0] = (uint32_t)err;
		err = LS_OTBN_ERR_MBEDTLS;
	}
	return err;
}

int otbn_deleg_mbedtls_ecdsa_verify(const struct otbn_delegate_params *req,
			    struct otbn_delegate_params *reply)
{
	mbedtls_ecdsa_context ctx;
	mbedtls_mpi r, s;
	mbedtls_ecp_group_id gid = (mbedtls_ecp_group_id)req->arg[0];
	uint8_t curve_size;
	int err;

	if (!ecdsa_curve_supported(gid)) {
		LOG_WRN("delegation: unsupported curve 0x%x", (unsigned int)gid);
		return LS_OTBN_ERR_NOSUPP;
	}

	ecdsa_ctx_init(&ctx, &r, &s);
	err = mbedtls_ecp_group_load(&ctx.private_grp, gid);
	if (err) {
		goto out;
	}
	curve_size = (ctx.private_grp.nbits + 7) / 8;

	otbn_deleg_cache_invd(req->data[0], curve_size * 2);
	otbn_deleg_cache_invd(req->data[1], req->arg[1]);
	otbn_deleg_cache_invd(req->data[2], curve_size);
	otbn_deleg_cache_invd(req->data[3], curve_size);

	ECDSA_MPI_READ_S(err, &ctx.private_Q.private_X, req->data[0], curve_size);
	ECDSA_MPI_READ_S(err, &ctx.private_Q.private_Y, req->data[0] + curve_size, curve_size);
	/* data[0] carries affine X||Y; set Z=1 (see the client-side genkey note). */
	mbedtls_mpi_lset(&ctx.private_Q.private_Z, 1);
	ECDSA_MPI_READ_S(err, &r, req->data[2], curve_size);
	ECDSA_MPI_READ_S(err, &s, req->data[3], curve_size);

	err = mbedtls_ecdsa_verify(&ctx.private_grp, req->data[1], req->arg[1],
				   &ctx.private_Q, &r, &s);

out:
	ecdsa_ctx_free(&ctx, &r, &s);
	/* The wire carries driver codes only; the exact backend value travels in
	 * arg[0] so the mbedtls-parity client can restore it. */
	if (err != 0 && !ls_otbn_err_is_custom(err)) {
		reply->arg[0] = (uint32_t)err;
		err = LS_OTBN_ERR_MBEDTLS;
	}
	return err;
}

#endif /* CONFIG_MBEDTLS_LINKEDSEMI_OTBN_DELEGATION_CLIENT */
