#include "field_manipulate.h"
#include "reg_sysc_sec_cpu.h"
#include "reg_otbn_type.h"
#include "ls_msp_otbn.h"
#include "ls_hal_otbn.h"
#include "co_math.h"
#include "qsh.h"
#include "ls_otbn_config.h"
#include <stdio.h>
#include <math.h>
#include <zephyr/irq.h>
#include <zephyr/kernel.h>
#include "ls_soc_gpio.h"
#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(ls_otbn, CONFIG_LINKEDSEMI_OTBN_LOG_LEVEL);

#ifndef CONFIG_LS_OTBN_OPERATION_TIMEOUT_MS
#define OTBN_OPERATION_TIMEOUT_MS 15000
#else
#define OTBN_OPERATION_TIMEOUT_MS CONFIG_LS_OTBN_OPERATION_TIMEOUT_MS
#endif

#ifndef CONFIG_LS_OTBN_KEYGEN_OPERATION_TIMEOUT_MS
#define OTBN_KEYGEN_OPERATION_TIMEOUT_MS 180000
#else
#define OTBN_KEYGEN_OPERATION_TIMEOUT_MS CONFIG_LS_OTBN_KEYGEN_OPERATION_TIMEOUT_MS
#endif

static otbn_firmware_t current_obtn_firmware = OTBN_FIRMWARE_UNUSED;

/**
 * @brief Return the appropriate command timeout for the current firmware.
 *
 * RSA key generation involves repeated random prime searching and can take
 * up to a minute or more (RSA-2048 worst case ~72 s, RSA-4096 several
 * minutes); all other OTBN operations finish well within 15 s.
 */
static uint32_t ls_otbn_timeout_for_cmd(void)
{
    if (current_obtn_firmware == OTBN_FIRMWARE_RSA_KEYGEN) {
        return OTBN_KEYGEN_OPERATION_TIMEOUT_MS;
    }
    return OTBN_OPERATION_TIMEOUT_MS;
}

static K_MUTEX_DEFINE(otbn_lock);
static K_SEM_DEFINE(wait_complete, 0, 1);
static bool otbn_inited;
static volatile struct k_thread *otbn_owner_thread = NULL;
/* Firmware image currently held in IMEM, per the last confirm call.
 * IMEM persists across sessions (acquire/release only arbitrate ownership),
 * so this state must too. Reset on module init/deinit, which reset the core. */
static otbn_firmware_t imem_firmware = OTBN_FIRMWARE_UNUSED;

#if defined(CONFIG_LS_OTBN_DELEGATION_SERVER)
/*
 * Request-scoped session budget for the delegation server. server_handle()
 * opens one around each proxied handler; the handler's own calls to
 * ls_otbn_session_acquire*() then wait at most the remaining budget instead of
 * the much longer default session timeout. Local threads (including the holder
 * that keeps the engine busy) are not the owner, so they keep the default
 * bound -- the budget must not truncate a local caller's wait.
 */
static struct {
    struct k_thread *owner;
    int64_t deadline;
    bool active;
    bool expired;
} ls_otbn_deleg_budget;

void ls_otbn_deleg_budget_begin(uint32_t timeout_ms)
{
    ls_otbn_deleg_budget.owner = k_current_get();
    ls_otbn_deleg_budget.deadline = k_uptime_get() + timeout_ms;
    ls_otbn_deleg_budget.expired = false;
    ls_otbn_deleg_budget.active = true;
}

void ls_otbn_deleg_budget_end(void)
{
    ls_otbn_deleg_budget.active = false;
    ls_otbn_deleg_budget.owner = NULL;
}

bool ls_otbn_deleg_budget_expired(void)
{
    return ls_otbn_deleg_budget.expired;
}

bool ls_otbn_deleg_budget_wait_ms(uint32_t *wait_ms)
{
    int64_t left;

    if (!ls_otbn_deleg_budget.active ||
        ls_otbn_deleg_budget.owner != k_current_get()) {
        return false;
    }

    left = ls_otbn_deleg_budget.deadline - k_uptime_get();
    *wait_ms = (left > 0) ? (uint32_t)left : 0U;
    return true;
}
#endif /* CONFIG_LS_OTBN_DELEGATION_SERVER */

static uint32_t ls_otbn_default_prng_cb(void)
{
    return (uint32_t)rand();
}

static void *s_otbn_param = NULL;
static otbn_done_callback_t s_otbn_done_handler  = NULL;
static otbn_rand_cb s_trng_cb = ls_otbn_default_prng_cb;
static otbn_rand_cb s_prng_cb = ls_otbn_default_prng_cb;
static uint32_t EDN_URND_BUS_IN;


static void LS_OTBN_IRQHandler(void)
{
    if (LSOTBN->INTR_STATE & OTBN_INTR_STATE_DONE_MASK) {
        LSOTBN->INTR_STATE = OTBN_INTR_STATE_DONE_MASK;
        k_sem_give(&wait_complete);
        if (s_otbn_done_handler) {
            s_otbn_done_handler(s_otbn_param);
        }
    }
}

static void LS_OTBN_SYSC_IRQHandler(void)
{
    uint8_t count;
    uint32_t intr;

    while (1)
    {
        intr = SYSC_SEC_CPU->OTBN_INTR_STT & SYSC_SEC_CPU_OTBN_INTR_STT_MASK;
        if (intr == 0)
        {
            break;
        }
        if (intr & CO_BIT(0))
        {
            SYSC_SEC_CPU->INTR_CLR_MSK = CO_BIT(0);
        }
        if (intr & CO_BIT(1))
        {
            SYSC_SEC_CPU->INTR_CLR_MSK = CO_BIT(1);
        }
        if (intr & CO_BIT(2))
        {
            SYSC_SEC_CPU->INTR_CLR_MSK = CO_BIT(2);
        }
        if (intr & CO_BIT(3))
        {
            SYSC_SEC_CPU->INTR_CLR_MSK = CO_BIT(3);
        }
        if (intr & 0xf0)
        {
            SYSC_SEC_CPU->INTR_CLR_MSK = 0xf0;
        }
        if (intr & CO_BIT(8))
        {
            count = 8;
            while(count--)
            {
                SYSC_SEC_CPU->EDN_RND_BUS = s_trng_cb();
                SYSC_SEC_CPU->OTBN_CTRL2 |= CO_BIT(8)|CO_BIT(9);
                SYSC_SEC_CPU->INTR_CLR_MSK = CO_BIT(8);
            }
        }
        if (intr & CO_BIT(9))
        {
            count = 8;
            while(count--)
            {
                SYSC_SEC_CPU->EDN_URND_BUS = s_prng_cb();
                SYSC_SEC_CPU->OTBN_CTRL2 |= CO_BIT(10)|CO_BIT(11);
                SYSC_SEC_CPU->INTR_CLR_MSK = CO_BIT(9);
            }
        }
        if (intr & CO_BIT(10))
        {
            SYSC_SEC_CPU->OTBN_OTP_KEY_0 = ++EDN_URND_BUS_IN;
            SYSC_SEC_CPU->OTBN_OTP_KEY_1 = ++EDN_URND_BUS_IN;
            SYSC_SEC_CPU->OTBN_OTP_KEY_2 = ++EDN_URND_BUS_IN;
            SYSC_SEC_CPU->OTBN_OTP_KEY_3 = ++EDN_URND_BUS_IN;
            SYSC_SEC_CPU->OTBN_CTRL2 |= CO_BIT(12);
            SYSC_SEC_CPU->INTR_CLR_MSK = CO_BIT(10);
        }
    }
}

void ls_otbn_random_callback_register(otbn_rand_cb trng_cb, otbn_rand_cb prng_cb)
{
    s_trng_cb = trng_cb ? trng_cb : ls_otbn_default_prng_cb;
    s_prng_cb = prng_cb ? prng_cb : ls_otbn_default_prng_cb;
}

void ls_otbn_done_callback_register(otbn_done_callback_t handler, void *param)
{
    s_otbn_done_handler = handler;
    s_otbn_param = param;
}

void ls_otbn_done_callback_unregister(void)
{
    s_otbn_done_handler = NULL;
    s_otbn_param = NULL;
}

void ls_otbn_module_init(void)
{
#if defined(CONFIG_LS_OTBN_DELEGATION_CLIENT)
    /* Delegation client: the unit belongs to the peer core. Clocking, resetting
     * or running the EDN handshake here would disturb the peer's server, so
     * there is nothing to initialise locally. */
    return;
#endif
    if (otbn_inited) {
        return;
    }
    REG_FIELD_WR(SYSC_SEC_CPU->INTR_CTRL_INTR_MSK, SYSC_SEC_CPU_I_EDN_URND_REQ, 0);
    SYSC_SEC_CPU->PD_CPU_CLKG[1] = SYSC_SEC_CPU_CLKG_CLR_OTBN_MASK;
    SYSC_SEC_CPU->PD_CPU_SRST[1] = SYSC_SEC_CPU_SRST_CLR_OTBN_MASK;
    SYSC_SEC_CPU->PD_CPU_SRST[1] = SYSC_SEC_CPU_SRST_SET_OTBN_MASK;
    SYSC_SEC_CPU->PD_CPU_CLKG[1] = SYSC_SEC_CPU_CLKG_SET_OTBN_MASK;
    for (uint8_t i = 0; i < 16; i++)
    {
        while (!REG_FIELD_RD(SYSC_SEC_CPU->OTBN_INTR_RAW, SYSC_SEC_CPU_I_EDN_URND_REQ)) ;
        SYSC_SEC_CPU->EDN_URND_BUS = ++EDN_URND_BUS_IN;
        REG_FIELD_WR(SYSC_SEC_CPU->OTBN_CTRL2, SYSC_SEC_CPU_EDN_URND_ACK, 1);
        REG_FIELD_WR(SYSC_SEC_CPU->OTBN_CTRL2, SYSC_SEC_CPU_EDN_URND_ACK, 0);
        SYSC_SEC_CPU->INTR_CLR_MSK = SYSC_SEC_CPU_I_EDN_URND_REQ_MASK;
    }
    SYSC_SEC_CPU->INTR_CLR_MSK = FIELD_BUILD(SYSC_SEC_CPU_I_EDN_RND_REQ, 1) |
                            FIELD_BUILD(SYSC_SEC_CPU_I_EDN_URND_REQ, 1) |
                            FIELD_BUILD(SYSC_SEC_CPU_I_OTBN_OTP_REQ, 1);
    SYSC_SEC_CPU->INTR_CTRL_INTR_MSK |= FIELD_BUILD(SYSC_SEC_CPU_I_EDN_RND_REQ, 1) |
                              FIELD_BUILD(SYSC_SEC_CPU_I_EDN_URND_REQ, 1) |
                              FIELD_BUILD(SYSC_SEC_CPU_I_OTBN_OTP_REQ, 1);

    irq_enable(OTBN_SYSC_IRQN);
    irq_enable(OBTN_IRQN);
    HAL_OTBN_DMEM_Set(0, 0, OTBN_DMEM_SIZE);
    imem_firmware = OTBN_FIRMWARE_UNUSED;
    otbn_inited = true;
}

void ls_otbn_module_reset(void)
{
#if defined(CONFIG_LS_OTBN_DELEGATION_CLIENT)
    /* See ls_otbn_module_init(): a delegation client must not touch the unit. */
    return;
#endif
    SYSC_SEC_CPU->PD_CPU_CLKG[1] = SYSC_SEC_CPU_CLKG_CLR_OTBN_MASK;
    SYSC_SEC_CPU->PD_CPU_SRST[1] = SYSC_SEC_CPU_SRST_CLR_OTBN_MASK;
    SYSC_SEC_CPU->PD_CPU_SRST[1] = SYSC_SEC_CPU_SRST_SET_OTBN_MASK;
    SYSC_SEC_CPU->PD_CPU_CLKG[1] = SYSC_SEC_CPU_CLKG_SET_OTBN_MASK;

    /* Reset leaves the IMEM image unverified; mark it unknown so the next
     * load_firmware() reloads instead of trusting stale shared state. */
    imem_firmware = OTBN_FIRMWARE_UNUSED;
}

static int ls_otbn_interrupt_init(void)
{
#if defined(CONFIG_LS_OTBN_DELEGATION_CLIENT)
    /* A delegation client never executes an OTBN command locally, so it has no
     * use for the OTBN interrupts -- leave them unwired. */
    return 0;
#endif
    IRQ_CONNECT(OTBN_SYSC_IRQN, 3, LS_OTBN_SYSC_IRQHandler, NULL, 0);
    IRQ_CONNECT(OBTN_IRQN, 3, LS_OTBN_IRQHandler, NULL, 0);

    return 0;
}
SYS_INIT(ls_otbn_interrupt_init, POST_KERNEL, CONFIG_KERNEL_INIT_PRIORITY_DEVICE);

int ls_otbn_module_deinit(void)
{
#if defined(CONFIG_LS_OTBN_DELEGATION_CLIENT)
    /* Nothing was initialised locally (see ls_otbn_module_init), so there is
     * nothing to tear down -- and touching the unit here would disturb the
     * peer's server. This path is reachable without a session, e.g. from a
     * library's cleanup, which is exactly why the guard is here and not only in
     * ls_otbn_session_acquire(). */
    return 0;
#endif
    LOG_DBG("%s", __func__);

    struct k_thread *current_thread = k_current_get();

    if (otbn_owner_thread != NULL && otbn_owner_thread != current_thread) {
        LOG_ERR("%s: OTBN in use by other thread", __func__);
        return -EBUSY;
    }

    int ret = k_mutex_lock(&otbn_lock, K_FOREVER);
    if (ret != 0) {
        LOG_ERR("%s: mutex lock failed (%d)", __func__, ret);
        return ret;
    }

    if (otbn_owner_thread != NULL && otbn_owner_thread != current_thread) {
        LOG_ERR("%s: OTBN acquired by other thread during wait", __func__);
        k_mutex_unlock(&otbn_lock);
        return -EBUSY;
    }

    if (otbn_owner_thread == current_thread) {
        otbn_owner_thread = NULL;
        current_obtn_firmware = OTBN_FIRMWARE_UNUSED;
    }

    if (!HAL_OTBN_In_Idle_State()) {
        k_sem_reset(&wait_complete);
        ret = k_sem_take(&wait_complete,
                         K_MSEC(MAX(OTBN_OPERATION_TIMEOUT_MS,
                                    OTBN_KEYGEN_OPERATION_TIMEOUT_MS)));
        if (ret != 0) {
            LOG_ERR("%s: wait for OTBN completion timeout", __func__);
            k_mutex_unlock(&otbn_lock);
            return ret;
        }
    }

    int key = irq_lock();
    HAL_LSOTBN_MSP_DeInit();
    irq_disable(OTBN_SYSC_IRQN);
    otbn_inited = false;
    otbn_owner_thread = NULL;
    current_obtn_firmware = OTBN_FIRMWARE_UNUSED;
    imem_firmware = OTBN_FIRMWARE_UNUSED;
    irq_unlock(key);
    LOG_INF("OTBN has completed the shutdown.");
    k_mutex_unlock(&otbn_lock);
    return 0;
}

int ls_otbn_session_acquire(otbn_firmware_t firmware_id, otbn_timeout_ms timeout_ms)
{
#if defined(CONFIG_LS_OTBN_DELEGATION_CLIENT)
    /* This image is a delegation client: it does not own the OTBN, it forwards
     * its operations to the peer core that runs the server. Driving the local
     * unit from here would race the server over shared hardware, so the entry
     * point every OTBN operation starts with refuses instead of half-working.
     * Applications on a client core are expected to use the delegation entry
     * points (mbedtls_ls_otbn_* / the library's own proxy APIs). */
    LOG_ERR("%s: this image delegates OTBN work to the peer core; local OTBN use is not allowed",
            __func__);
    return -EPERM;
#endif
    LOG_DBG("%s, firmware_id=%u, timeout_ms=%u", __func__, firmware_id, timeout_ms);

    struct k_thread *current_thread = k_current_get();

    if (otbn_owner_thread == current_thread) {
        LOG_ERR("%s: reentrant acquire rejected (firmware=%u)",
                __func__, firmware_id);
        return -EBUSY;
    }

    int ret;
#if defined(CONFIG_LS_OTBN_DELEGATION_SERVER)
    uint32_t budget_ms = 0U;
    bool in_budget = ls_otbn_deleg_budget_wait_ms(&budget_ms);

    /* The budget bounds only the wait, never the operation. When an earlier
     * acquire in this request already spent it, budget_ms is 0 and the probe
     * below is non-blocking: a free lock is taken and the operation continues
     * (so a multi-acquire ECDSA scheme that legitimately runs longer than the
     * budget is not aborted at its next acquire); a held lock fails and the
     * existing path below marks the request expired. */
    ret = k_mutex_lock(&otbn_lock,
                       in_budget ? K_MSEC(budget_ms) : K_MSEC(timeout_ms));
#else
    ret = k_mutex_lock(&otbn_lock, K_MSEC(timeout_ms));
#endif
    if (ret != 0) {
        LOG_ERR("%s: mutex lock timeout (firmware=%u, timeout_ms=%u)",
                __func__, firmware_id, timeout_ms);
#if defined(CONFIG_LS_OTBN_DELEGATION_SERVER)
        if (in_budget) {
            ls_otbn_deleg_budget.expired = true;
        }
#endif
        return -EBUSY;
    }

    if (current_obtn_firmware != OTBN_FIRMWARE_UNUSED) {
        LOG_ERR("%s: busy, current firmware=%u, requested=%u",
                __func__, current_obtn_firmware, firmware_id);
        LOG_ERR("current_obtn_firmware is not released after lock, unexpected");
        /* The lock was taken above; release it before failing or every later
         * acquire would block on a mutex whose state the caller cannot fix. */
        k_mutex_unlock(&otbn_lock);
        return -EBUSY;
    }

    current_obtn_firmware = firmware_id;
    ls_otbn_module_init();

    if(otbn_owner_thread != NULL)
    {
        LOG_ERR("OTBN owner not NULL after lock");
        /* current_obtn_firmware was set above and ls_otbn_module_init() has
         * run; roll the firmware state back and release the lock so this
         * inconsistent-invariant failure does not leak the mutex. The module
         * itself stays initialised: ls_otbn_module_init() is idempotent. */
        current_obtn_firmware = OTBN_FIRMWARE_UNUSED;
        k_mutex_unlock(&otbn_lock);
        return -EBUSY;
    }


    otbn_owner_thread = current_thread;
    LOG_DBG("start otbn session, firmware_id = %u",firmware_id);
    return 0;
}

/* Single entry point for library/SoC callers: uses the default
 * session-acquire timeout knob (milliseconds). 0 means no wait
 * (non-blocking acquire). */
int ls_otbn_session_acquire_default(otbn_firmware_t firmware_id)
{
    return ls_otbn_session_acquire(firmware_id, LS_OTBN_SESSION_REQUEST_TIMEOUT_MS);
}

int ls_otbn_session_release(void)
{
    LOG_DBG("%s", __func__);

    if(otbn_owner_thread == NULL || (otbn_owner_thread != k_current_get()))
    {
        LOG_ERR("OTBN release by non-owner");
        return -EBUSY;
    }


    otbn_owner_thread = NULL;
    current_obtn_firmware = OTBN_FIRMWARE_UNUSED;
    k_mutex_unlock(&otbn_lock);
    return 0;
}

void ls_otbn_imem_firmware_confirm(otbn_firmware_t firmware_id)
{
    imem_firmware = firmware_id;
}

otbn_firmware_t ls_otbn_imem_firmware_get(void)
{
    return imem_firmware;
}

bool ls_otbn_session_is_owner(void)
{
    if (otbn_owner_thread != k_current_get()) {
        LOG_ERR("%s: not owner, owner=%p, current=%p",
                __func__, (void *)otbn_owner_thread, (void *)k_current_get());
        return false;
    }
    return true;
}

int ls_otbn_cmd(enum otbn_cmd_t cmd)
{
    int rc;

    if (!ls_otbn_session_is_owner()) {
        return -EACCES;
    }

    if (LSOTBN->INTR_STATE)
        LSOTBN->INTR_STATE = OTBN_INTR_STATE_DONE_MASK;
    k_sem_reset(&wait_complete);
    LSOTBN->INTR_ENABLE = OTBN_INTR_ENABLE_EN_MASK;
    LSOTBN->CMD = cmd;
    rc = k_sem_take(&wait_complete, K_MSEC(ls_otbn_timeout_for_cmd()));
    if (rc != 0) {
        if (rc == -EAGAIN) {
            ls_otbn_module_reset();
            LOG_ERR("%s timeout", __func__);
            rc = -ETIMEDOUT;
        }
        return rc;
    }
    uint32_t err = HAL_OTBN_Error_Bit_Get();
    if (err) {
        LOG_ERR("otbn cmd error , error bit : 0x%x", err);
    }

    /* DONE interrupt may fire before STATUS returns to idle; wait for it. */
    uint32_t start = k_uptime_get_32();
    uint32_t idle_timeout = ls_otbn_timeout_for_cmd();
    while (!HAL_OTBN_In_Idle_State()) {
        if (k_uptime_get_32() - start > idle_timeout) {
            ls_otbn_module_reset();
            LOG_ERR("%s: wait idle timeout", __func__);
            return -ETIMEDOUT;
        }
    }

    /* A set error bit means the firmware did not complete as requested, so the
     * DMEM contents are not a result. Report it instead of returning success:
     * callers that only see 0 would take the leftover words for output. */
    return (err != 0) ? -EIO : 0;
}

static int ls_otbn_hal_status_to_errno(HAL_StatusTypeDef status)
{
    if(status != HAL_OK)
    {
        LOG_ERR("Failed to read/write to the OTBN memory !");
        switch (status) {
        case HAL_BUSY:
            return -EBUSY;
        case HAL_INVALIAD_PARAM:
            return -EINVAL;
        default:
            return -EIO;
        }
    }
    return 0;
}

int ls_otbn_imem_write(uint32_t offset, const uint32_t *src, uint32_t size)
{
    LOG_DBG("%s", __func__);
    if (!ls_otbn_session_is_owner()) {
        return -EACCES;
    }
    if (!HAL_OTBN_In_Idle_State()) {
        LOG_ERR("%s: OTBN not idle", __func__);
        return -EBUSY;
    }
    return ls_otbn_hal_status_to_errno(
        HAL_OTBN_IMEM_Write(offset, (uint32_t *)src, size));
}

int ls_otbn_imem_read(uint32_t offset, uint32_t *dst, uint32_t size)
{
    LOG_DBG("%s", __func__);
    if (!ls_otbn_session_is_owner()) {
        return -EACCES;
    }
    if (!HAL_OTBN_In_Idle_State()) {
        LOG_ERR("%s: OTBN not idle", __func__);
        return -EBUSY;
    }
    return ls_otbn_hal_status_to_errno(
        HAL_OTBN_IMEM_Read(offset, dst, size));
}

int ls_otbn_dmem_write(uint32_t offset, const uint32_t *src, uint32_t size)
{
    LOG_DBG("%s", __func__);
    if (!ls_otbn_session_is_owner()) {
        return -EACCES;
    }
    if (!HAL_OTBN_In_Idle_State()) {
        LOG_ERR("%s: OTBN not idle", __func__);
        return -EBUSY;
    }
    return ls_otbn_hal_status_to_errno(
        HAL_OTBN_DMEM_Write(offset, (uint32_t *)src, size));
}

int ls_otbn_dmem_read(uint32_t offset, uint32_t *dst, uint32_t size)
{
    LOG_DBG("%s", __func__);
    if (!ls_otbn_session_is_owner()) {
        return -EACCES;
    }
    if (!HAL_OTBN_In_Idle_State()) {
        LOG_ERR("%s: OTBN not idle", __func__);
        return -EBUSY;
    }
    return ls_otbn_hal_status_to_errno(
        HAL_OTBN_DMEM_Read(offset, dst, size));
}

int ls_otbn_dmem_set(uint32_t offset, uint32_t data, uint32_t size)
{
    LOG_DBG("%s", __func__);
    if (!ls_otbn_session_is_owner()) {
        return -EACCES;
    }
    if (!HAL_OTBN_In_Idle_State()) {
        LOG_ERR("%s: OTBN not idle", __func__);
        return -EBUSY;
    }
    return ls_otbn_hal_status_to_errno(
        HAL_OTBN_DMEM_Set(offset, data, size));
}
