/*
 * OTBN delegation bus implementation. See otbn_delegation.h for the design
 * rules; this file is only the transport -- it knows nothing about ECDSA or
 * RSA, it dispatches on OTBN_DELEG_OP_* through the table below.
 */

#include <zephyr/kernel.h>
#include <zephyr/init.h>
#include <zephyr/device.h>
#include <zephyr/drivers/mbox.h>
#include <zephyr/cache.h>
#include <errno.h>

#include "otbn_delegation.h"
#include "ls_otbn_delegation.h"
#include "ls_otbn_config.h"
#include "ls_otbn_err.h"

/*
 * This file compiles one half per image (#if client ... #else server), and the
 * bring-up calls each side under its own switch. Two roles in one image would
 * therefore compile only the client half and fail to link the server init;
 * make that a clear build error instead.
 */
#if defined(CONFIG_LS_OTBN_DELEGATION_CLIENT) && defined(CONFIG_LS_OTBN_DELEGATION_SERVER)
#error "an image must be either the delegation client or the server, not both"
#endif

#include <zephyr/logging/log.h>
/* Own REGISTER: this file is built for delegation, while the shared
 * 'mbedtls_otbn' module is registered in mbedtls_otbn_msp.c, which is gated on
 * CONFIG_MBEDTLS_LINKEDSEMI_OTBN only -- a delegation-only build would
 * otherwise fail to link log_const_mbedtls_otbn.
 */
LOG_MODULE_REGISTER(mbedtls_otbn_mbox, CONFIG_LINKEDSEMI_OTBN_LOG_LEVEL);

/* Both cores share SRAM, so the mbox carries pointers. Keep every exchange
 * point greppable: families must not call sys_cache_* on delegated buffers
 * directly.
 *
 * The controller works on whole lines and rounds a range outwards, so an
 * unaligned start also touches the line before it: flushing would write that
 * neighbour back (harmless), invalidating would drop it. The bus does not
 * copy, so alignment is the caller's contract: every payload buffer must be
 * declared __aligned(CONFIG_DCACHE_LINE_SIZE). The families already do that;
 * a caller that breaks it is caught here in debug builds instead of losing a
 * neighbouring line silently. */
void otbn_deleg_cache_flush(void *addr, size_t size)
{
	__ASSERT_NO_MSG(IS_ALIGNED((uintptr_t)addr, CONFIG_DCACHE_LINE_SIZE));

	sys_cache_data_flush_range(addr, size);
}

void otbn_deleg_cache_invd(void *addr, size_t size)
{
	__ASSERT_NO_MSG(IS_ALIGNED((uintptr_t)addr, CONFIG_DCACHE_LINE_SIZE));

	sys_cache_data_invd_range(addr, size);
}

/* The bus is crypto-library agnostic, so it is gated on the generic side
 * switches; a library's own delegation switch (mbedtls', wolfssl's) selects
 * them. See Kconfig.default. */
#if defined(CONFIG_LS_OTBN_DELEGATION_CLIENT)

static struct mbox_dt_spec otbn_deleg_client =
	MBOX_DT_SPEC_GET(DT_NODELABEL(mbox_consumer_otbn_crypto), mbox);

/* One request in flight at a time: the reply buffer and the sequence counter
 * below are single instances, and the peer executes one op at a time anyway. */
static struct k_sem client_sem;
static struct k_sem client_reply_sem;
static struct otbn_delegate_params recive_params;
static uint8_t client_seq;

/* Payload staging shared by every family. Static and reused on purpose: a
 * request is answered before the caller releases it, and acquire() serializes
 * callers, so one buffer is enough and its slots stay line aligned. */
BUILD_ASSERT(IS_POWER_OF_TWO(CONFIG_DCACHE_LINE_SIZE) &&
	     (OTBN_DELEG_STAGE_SLOT_BYTES % CONFIG_DCACHE_LINE_SIZE) == 0,
	     "staging slots must be whole cache lines");

static struct otbn_deleg_stage stage_buf __aligned(CONFIG_DCACHE_LINE_SIZE);
static K_MUTEX_DEFINE(stage_mutex);

struct otbn_deleg_stage *otbn_deleg_stage_acquire(void)
{
	/* K_FOREVER only fails when this thread already holds the mutex (a
	 * recursive lock, -EDEADLK). The inner call would reuse the slots the
	 * outer one is still filling, so report it instead of corrupting both. */
	if (k_mutex_lock(&stage_mutex, K_FOREVER) != 0) {
		return NULL;
	}

	return &stage_buf;
}

void otbn_deleg_stage_release(void)
{
	k_mutex_unlock(&stage_mutex);
}

void otbn_deleg_stage_wipe(void)
{
	/* Volatile so the compiler cannot drop a wipe the program never reads. */
	volatile uint8_t *p = (volatile uint8_t *)&stage_buf;

	for (size_t i = 0; i < sizeof(stage_buf); i++) {
		p[i] = 0;
	}
}

static void client_mbox_handler(const struct otbn_delegate_params *param)
{
	/* Copy the whole reply: correlation keys on seq alone, so the bus must
	 * not filter by op. An op whitelist here used to drop replies for ops
	 * it did not know *after* recording the status, and -- worse -- the
	 * default branch still signalled the semaphore, waking a caller that
	 * was waiting for a different operation. */
	memcpy((void *)&recive_params, (const void *)param, sizeof(recive_params));
	k_sem_give(&client_reply_sem);
}

static void client_mbox_callback(const struct device *dev,
				 mbox_channel_id_t channel_id, void *user_data,
				 struct mbox_msg *data)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(channel_id);
	ARG_UNUSED(user_data);

	client_mbox_handler(data->data);
}

void ls_otbn_delegation_client_init(void)
{
	/* Re-initialised on purpose: applications and tests do repeat this. */
	k_sem_init(&client_sem, 1, 1);
	k_sem_init(&client_reply_sem, 0, 1);

	/* A failed registration would leave every later call timing out with no
	 * other trace, so it must not pass silently. */
	if (mbox_register_callback_dt(&otbn_deleg_client, client_mbox_callback, NULL) != 0) {
		LOG_ERR("delegation: client callback registration failed");
		return;
	}
	(void)mbox_set_enabled_dt(&otbn_deleg_client, true);
}

int otbn_deleg_call(struct otbn_delegate_params *req, uint32_t timeout_ms)
{
	struct mbox_msg msg = {
		.data = req,
		.size = sizeof(*req),
	};
	int64_t deadline;

	if (k_sem_take(&client_sem, K_FOREVER) != 0) {
		return LS_OTBN_ERR_ACCESS;
	}

	/* seq 0 is the "no reply stored" sentinel, so never hand it out: on wrap
	 * the request's seq would equal the sentinel and any stale reply would be
	 * mistaken for this call's. */
	++client_seq;
	if (client_seq == 0) {
		client_seq = 1;
	}
	req->seq = client_seq;
	recive_params.seq = 0;

	if (mbox_send_dt(&otbn_deleg_client, &msg) != 0) {
		LOG_WRN("delegation: mbox send failed");
		k_sem_give(&client_sem);
		return LS_OTBN_ERR_IO;
	}

	deadline = k_uptime_get() + timeout_ms;
	for (;;) {
		int64_t left = deadline - k_uptime_get();

		if (left <= 0) {
			break;
		}
		if (k_sem_take(&client_reply_sem, K_MSEC(left)) != 0) {
			break;
		}
		if (recive_params.seq == req->seq) {
			k_sem_give(&client_sem);
			return 0;
		}
		/* Stale reply from an earlier timed-out call -- keep waiting. */
	}

	LOG_WRN("delegation: no reply within %u ms", timeout_ms);
	k_sem_give(&client_sem);
	return LS_OTBN_ERR_TIMEOUT;
}

const struct otbn_delegate_params *otbn_deleg_reply(void)
{
	return &recive_params;
}

#else /* server */

static struct mbox_dt_spec otbn_deleg_server =
	MBOX_DT_SPEC_GET(DT_NODELABEL(mbox_consumer_otbn_crypto), mbox);

/* The server runs on its own thread, not on the system workqueue, for two
 * reasons:
 *  - An RSA modexp occupies the peer for hundreds of milliseconds; running that
 *    from the system workqueue stalls every other system work item.
 *  - The handlers need real stack. The heaviest is
 *    mbedtls_ls_otbn_rsa_modexp() (~1.6 KB: three 512-byte scratch buffers,
 *    see RSA_MODEOP_MAX_BYTES in rsa_alt.c), and it is only reachable when the
 *    RSA proxy family and the local OTBN RSA backend are both enabled.
 *    Measured high-water marks on this target (INIT_STACKS scan of the server
 *    thread stack): RSA 2044 B, slot P384 1020 B, ECDSA 908 B. The system
 *    workqueue's stack (CONFIG_SYSTEM_WORKQUEUE_STACK_SIZE, 1024 here) does
 *    not cover that, and running the handlers there ended in a kernel panic on
 *    the first delegated ECDSA signing request.
 */
/* Both families now need the larger stack.  The ECDSA handlers call the
 * mbedtls ALT, which runs the software scheme layer on top of the OTBN point
 * operations (scalar arithmetic + safegcd inversion) instead of a single
 * firmware call; the old ECDSA-only high-water mark of 908 B no longer
 * bounds it.  Keep the same 3072 B used by the RSA path. */
#define OTBN_DELEG_SERVER_STACK_SIZE 3072
#define OTBN_DELEG_SERVER_PRIORITY   K_PRIO_PREEMPT(CONFIG_LS_OTBN_DELEG_SERVER_PRIORITY)

BUILD_ASSERT(CONFIG_LS_OTBN_DELEG_SERVER_PRIORITY < CONFIG_NUM_PREEMPT_PRIORITIES,
	     "CONFIG_LS_OTBN_DELEG_SERVER_PRIORITY must be a preemptive priority");

/* Statically initialised so the thread below can block on it before
 * ls_otbn_delegation_server_init() has run. Depth 2 matches the single-consumer,
 * one-request-in-flight model of the bus. */
#define OTBN_DELEG_MSGQ_LEN 2
K_MSGQ_DEFINE(otbn_deleg_msgq, sizeof(struct otbn_delegate_params), OTBN_DELEG_MSGQ_LEN, 4);

/* The single place that lists every delegated operation. Adding a family means
 * adding its two handlers to a family file and its ops here -- nothing else in
 * the transport changes.
 *
 * Each family's rows are gated on that family's own switch: a build that only
 * enables wolfssl (or only mbedtls) must not pull in the other library's
 * handlers, which are not compiled into the image at all -- an unconditional
 * reference here would fail to link. */
static const struct otbn_deleg_op deleg_ops[] = {
#if defined(CONFIG_MBEDTLS_LINKEDSEMI_OTBN_ECDSA_MBOX)
	{ OTBN_DELEG_OP_MBEDTLS_ECDSA_GENKEY,   otbn_deleg_mbedtls_ecdsa_genkey },
	{ OTBN_DELEG_OP_MBEDTLS_ECDSA_GENKEY_RNG, otbn_deleg_mbedtls_ecdsa_genkey_rng },
	{ OTBN_DELEG_OP_MBEDTLS_ECDSA_SIGN,     otbn_deleg_mbedtls_ecdsa_sign },
	{ OTBN_DELEG_OP_MBEDTLS_ECDSA_SIGN_RNG, otbn_deleg_mbedtls_ecdsa_sign_rng },
	{ OTBN_DELEG_OP_MBEDTLS_ECDSA_VERIFY,   otbn_deleg_mbedtls_ecdsa_verify },
#endif
#if defined(CONFIG_MBEDTLS_LINKEDSEMI_OTBN_ECDSA_SLOT_MBOX)
	{ OTBN_DELEG_OP_MBEDTLS_ECDSA_SIGN_SLOT, otbn_deleg_mbedtls_ecdsa_sign_slot },
	{ OTBN_DELEG_OP_MBEDTLS_ECDSA_SIGN_SLOT_RNG, otbn_deleg_mbedtls_ecdsa_sign_slot_rng },
#endif
#if defined(CONFIG_MBEDTLS_LINKEDSEMI_OTBN_RSA_MBOX)
	{ OTBN_DELEG_OP_MBEDTLS_RSA_MODEXP_PUB, otbn_deleg_mbedtls_rsa_modexp_pub },
	{ OTBN_DELEG_OP_MBEDTLS_RSA_MODEXP_PRV, otbn_deleg_mbedtls_rsa_modexp_prv },
#endif
#if defined(CONFIG_WOLFSSL_LINKEDSEMI_OTBN_DELEGATION)
	{ OTBN_DELEG_OP_WOLFSSL_GENKEY,         otbn_deleg_wolfssl_genkey },
	{ OTBN_DELEG_OP_WOLFSSL_SIGN,           otbn_deleg_wolfssl_sign },
	{ OTBN_DELEG_OP_WOLFSSL_VERIFY,         otbn_deleg_wolfssl_verify },
	{ OTBN_DELEG_OP_WOLFSSL_SHARED_SECRET,  otbn_deleg_wolfssl_shared_secret },
	{ OTBN_DELEG_OP_WOLFSSL_RSA_MODEXP_PUB, otbn_deleg_wolfssl_rsa_modexp_pub },
	{ OTBN_DELEG_OP_WOLFSSL_RSA_MODEXP_PRV, otbn_deleg_wolfssl_rsa_modexp_prv },
#endif
};

static const struct otbn_deleg_op *find_op(uint8_t op)
{
	for (size_t i = 0; i < ARRAY_SIZE(deleg_ops); i++) {
		if (deleg_ops[i].op == op) {
			return &deleg_ops[i];
		}
	}
	return NULL;
}

static void server_reply(const struct otbn_delegate_params *req, int status,
			 const struct otbn_delegate_params *payload)
{
	struct otbn_delegate_params reply = {0};
	struct mbox_msg msg = {
		.data = &reply,
		.size = sizeof(reply),
	};

	if (payload != NULL) {
		reply = *payload;
	}
	/* Stamp op/seq/status here rather than in the handlers: a reply must stay
	 * correlatable even when no handler ran (unknown op, queue full), and a
	 * handler that forgot one of the three used to make the client read a
	 * failure as success. */
	reply.status = status;
	reply.op = req->op;
	reply.seq = req->seq;
	if (mbox_send_dt(&otbn_deleg_server, &msg) != 0) {
		/* The peer's rx fifo is full, so this reply is lost. Nothing can be
		 * done about it from here, but it must not be silent: the caller
		 * sees a timeout, and a timeout with no log is what makes this class
		 * of bug expensive to place. */
		LOG_WRN("delegation: reply send failed, op 0x%02x seq %u dropped",
			reply.op, reply.seq);
	}
}

static void server_mbox_handler(const struct otbn_delegate_params *param)
{
	if (k_msgq_put(&otbn_deleg_msgq, param, K_NO_WAIT) == 0) {
		return;
	}

	/* Queue full: answer immediately so the caller fails fast instead of
	 * burning its whole timeout. */
	LOG_WRN("delegation: request queue full");
	server_reply(param, LS_OTBN_ERR_BUSY, NULL);
}

static void server_mbox_callback(const struct device *dev,
				 mbox_channel_id_t channel_id, void *user_data,
				 struct mbox_msg *data)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(channel_id);
	ARG_UNUSED(user_data);

	server_mbox_handler(data->data);
}

static void server_handle(const struct otbn_delegate_params *req)
{
	struct otbn_delegate_params reply;
	const struct otbn_deleg_op *op;
	int err;

	memset(&reply, 0, sizeof(reply));
	op = find_op(req->op);
	if (op != NULL) {
		/* Bound only the engine-session wait for this request: a local long
		 * operation (e.g. RSA keygen) may hold the OTBN for minutes, but a
		 * proxied request must give up after the short delegation budget so
		 * the caller can fall back to software. The handlers stay unchanged;
		 * ls_otbn_session_acquire*() applies the budget because it runs on
		 * this thread. */
		ls_otbn_deleg_budget_begin(LS_OTBN_DELEG_SESSION_TIMEOUT_MS);
		err = op->handle(req, &reply);
		/* The handler's own return value cannot distinguish a budget expiry
		 * from ordinary contention (some backends fold it into -EBUSY or
		 * MBEDTLS_ERR_LS_OTBN_BUSY), so report the timeout from the flag.
		 * Only when the handler failed: one that hit the budget on an earlier
		 * acquire but succeeded later must keep its result. */
		if (err != 0 && ls_otbn_deleg_budget_expired()) {
			err = LS_OTBN_ERR_TIMEOUT;
		}
		ls_otbn_deleg_budget_end();
	} else {
		LOG_WRN("delegation: unknown op 0x%02x", req->op);
		err = OTBN_DELEG_ERR_UNKNOWN_OP;
	}
	server_reply(req, err, &reply);
}

static void server_thread(void *p1, void *p2, void *p3)
{
	struct otbn_delegate_params req;

	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	for (;;) {
		if (k_msgq_get(&otbn_deleg_msgq, &req, K_FOREVER) != 0) {
			continue;
		}
		/* Strictly one request at a time, in arrival order: the peer's OTBN
		 * is a single serial unit and the client serialises its calls. */
		server_handle(&req);
	}
}

K_THREAD_DEFINE(otbn_deleg_thread, OTBN_DELEG_SERVER_STACK_SIZE, server_thread,
		NULL, NULL, NULL, OTBN_DELEG_SERVER_PRIORITY, 0, 0);

void ls_otbn_delegation_server_init(void)
{
	if (mbox_register_callback_dt(&otbn_deleg_server, server_mbox_callback, NULL) != 0) {
		LOG_ERR("delegation: server callback registration failed");
		return;
	}
	(void)mbox_set_enabled_dt(&otbn_deleg_server, true);
}

#endif /* CONFIG_LS_OTBN_DELEGATION_CLIENT */

/*
 * Bring the channel up from the bus itself rather than from a board hook or
 * from each application:
 *
 * - A server has to be able to answer as soon as the peer asks, and a forgotten
 *   application-side init shows up only as every request timing out.
 * - The board's soc_late_init_hook() is weak, and the SMP build defines it
 *   strongly elsewhere (smp/lsqsh_e906_smp.c): a call placed there would be
 *   silently dropped in an SMP image.
 * - Both inits are idempotent, so an application that calls them anyway (the
 *   samples and the 810 tests do) is unaffected.
 *
 * APPLICATION priority: the mbox is a driver and is initialised at DEVICE
 * priority, so this must not run before it.
 */
static int otbn_delegation_bringup(void)
{
#if defined(CONFIG_LS_OTBN_DELEGATION_CLIENT)
	ls_otbn_delegation_client_init();
#endif
#if defined(CONFIG_LS_OTBN_DELEGATION_SERVER)
	ls_otbn_delegation_server_init();
#endif
	return 0;
}

SYS_INIT(otbn_delegation_bringup, POST_KERNEL, CONFIG_APPLICATION_INIT_PRIORITY);
