/*
 * Copyright (c) 2026 Linkedsemi
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Logical device 0x46: hand the BMC SPI NOR to the eSPI host.
 *
 * The host selects this LDN through the SIO 0x2E/0x2F pair and then programs
 * an offset and a length as little endian 32-bit values, issues READ, WRITE
 * or ERASE, and moves payload one byte at a time through the data port.
 *
 * Two contexts are involved. The port callbacks are called from the eSPI
 * interrupt handler, which must not sleep, so they only latch parameters and
 * stage bytes. The flash driver sleeps while it waits for the write in
 * progress bit, so it is driven from the system work queue.
 *
 * Buffer bookkeeping is a single linear window:
 *   staged   bytes currently valid in staging[]
 *   taken    bytes already committed to the flash for this request
 *   consumed bytes already handed to the host, used by READ only
 */

#define DT_DRV_COMPAT linkedsemi_ls_sio_flash_prog

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/flash.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>
#include <espi_lpc_common.h>
#include <espi_lpc_sio.h>
#include <espi_lpc_sio_flash_prog.h>

LOG_MODULE_REGISTER(sio_flash_prog, CONFIG_ESPI_LOG_LEVEL);

struct sio_flash_prog {
    const struct device *flash;
    struct k_work work;
    struct sio_ldn_handler handler;

    /* Range latched when the host writes the command register. */
    uint32_t offset;
    uint32_t length;

    /* Linear buffer window, see the header comment. */
    uint32_t staged;
    uint32_t taken;
    uint32_t consumed;

    uint8_t command;
    uint8_t state;
    uint8_t error;
    bool enabled;

    /*
     * Set while the work queue owns staging[]. The port callback refuses
     * new bytes then, which keeps the two contexts from writing the buffer
     * at the same time.
     */
    bool staged_locked;

    uint32_t capacity;
    uint16_t sector_size;

    /* Written from the port callbacks in interrupt context, so keep it aligned. */
    uint8_t staging[SIO_FLASH_PROG_STAGING_SIZE] __aligned(4);
};

static uint8_t flash_prog_errno_to_code(int err)
{
    switch (err) {
    case 0:
        return SIO_FLASH_PROG_ERR_OK;
    case -EINVAL:
        return SIO_FLASH_PROG_ERR_EINVAL;
    case -ETIMEDOUT:
        return SIO_FLASH_PROG_ERR_ETIMEDOUT;
    case -EBUSY:
        return SIO_FLASH_PROG_ERR_EBUSY;
    default:
        return SIO_FLASH_PROG_ERR_EIO;
    }
}

/*
 * Reject a bad range here rather than in the flash driver: that one logs,
 * and the host cannot tell a rejected request from a failed transfer.
 * Written so that offset + length cannot wrap.
 */
static int flash_prog_check_range(const struct sio_flash_prog *prog,
                                  uint32_t offset, uint32_t length)
{
    if (length == 0) {
        return -EINVAL;
    }
    if (offset > prog->capacity || length > prog->capacity - offset) {
        return -EINVAL;
    }
    if (prog->sector_size != 0 &&
        ((offset % prog->sector_size) != 0 || (length % prog->sector_size) != 0)) {
        return -EINVAL;
    }

    return 0;
}

static void flash_prog_finish(struct sio_flash_prog *prog, int err)
{
    prog->state = (err == 0) ? SIO_FLASH_PROG_DONE : SIO_FLASH_PROG_FAILED;
    prog->error = flash_prog_errno_to_code(err);
    prog->staged = 0;
    prog->consumed = 0;
    prog->staged_locked = false;
}

static void flash_prog_idle(struct sio_flash_prog *prog)
{
    prog->state = SIO_FLASH_PROG_IDLE;
    prog->error = SIO_FLASH_PROG_ERR_OK;
    prog->command = 0;
    prog->staged = 0;
    prog->consumed = 0;
    prog->taken = 0;
    prog->staged_locked = false;
}

/*
 * One work queue pass. ERASE commits the whole latched range at once.
 * WRITE commits whatever is staged and returns, leaving the state free for
 * the host to send the next slice. READ fetches one slice and lets the host
 * drain it before asking for another.
 */
static void flash_prog_step(struct sio_flash_prog *prog)
{
    uint32_t at = prog->offset + prog->taken;
    int err;

    switch (prog->command) {
    case SIO_FLASH_PROG_CMD_ERASE:
        err = flash_erase(prog->flash, prog->offset, prog->length);
        flash_prog_finish(prog, err);
        return;

    case SIO_FLASH_PROG_CMD_WRITE:
        if (prog->staged == 0) {
            /* Nothing new to commit; stay ready for the host. */
            prog->staged_locked = false;
            prog->state = (prog->taken == prog->length) ? SIO_FLASH_PROG_DONE
                                                        : SIO_FLASH_PROG_IDLE;
            return;
        }

        err = flash_write(prog->flash, at, prog->staging, prog->staged);
        if (err != 0) {
            flash_prog_finish(prog, err);
            return;
        }

        prog->taken += prog->staged;
        prog->staged = 0;
        /* The buffer is free again, so the host may send the next slice. */
        prog->staged_locked = false;

        if (prog->taken == prog->length) {
            flash_prog_finish(prog, 0);
        } else {
            prog->state = SIO_FLASH_PROG_IDLE;
        }
        return;

    case SIO_FLASH_PROG_CMD_READ:
        if (prog->taken == prog->length) {
            flash_prog_finish(prog, 0);
            return;
        }

        prog->staged = MIN(prog->length - prog->taken, SIO_FLASH_PROG_STAGING_SIZE);
        prog->consumed = 0;

        err = flash_read(prog->flash, at, prog->staging, prog->staged);
        if (err != 0) {
            flash_prog_finish(prog, err);
            return;
        }

        prog->taken += prog->staged;
        prog->state = SIO_FLASH_PROG_DONE;
        return;

    default:
        flash_prog_finish(prog, -EINVAL);
        return;
    }
}

static void flash_prog_work_handler(struct k_work *work)
{
    struct sio_flash_prog *prog =
        CONTAINER_OF(work, struct sio_flash_prog, work);

    flash_prog_step(prog);
}

/*
 * Read the geometry once, so the host can size its own operations before
 * it has issued anything. This device references the NOR in the devicetree,
 * so it initializes after it.
 *
 * The sector size comes from Kconfig rather than from
 * flash_get_page_info_by_offs(): that one reports the logical layout page
 * (CONFIG_SPI_NOR_FLASH_LAYOUT_PAGE_SIZE, 64 KiB by default), while the
 * host needs the smallest unit it may hand to flash_erase().
 */
static int flash_prog_bind(struct sio_flash_prog *prog, const struct device *flash)
{
    const struct flash_parameters *params;
    uint64_t size;

    prog->flash = flash;
    prog->sector_size = CONFIG_ESPI_LPC_SIO_FLASH_PROG_SECTOR_SIZE;

    if (flash == NULL || !device_is_ready(flash)) {
        LOG_WRN("logical device has no flash");
        return -ENODEV;
    }

    if (flash_get_size(flash, &size) == 0 && size != 0) {
        prog->capacity = (uint32_t)size;
    } else {
        params = flash_get_parameters(flash);
        prog->capacity = (uint32_t)params->flash_size;
    }

    return 0;
}

static uint8_t flash_prog_read(void *ctx, uint8_t index)
{
    struct sio_flash_prog *prog = ctx;

    if (index == SIO_FLASH_PROG_REG_VERSION) {
        return SIO_FLASH_PROG_VERSION_VALUE;
    }

    /* The reserved byte reads as zero so the host always sees a value. */
    if (index == SIO_FLASH_PROG_REG_RSVD_E3) {
        return 0;
    }

    if (index == SIO_FLASH_PROG_REG_ENABLE) {
        return prog->enabled ? BIT(0) : 0;
    }

    if (index == SIO_FLASH_PROG_REG_STATUS) {
        uint8_t status;

        switch (prog->state) {
        case SIO_FLASH_PROG_RECEIVING:
        case SIO_FLASH_PROG_WORKING:
            status = SIO_FLASH_PROG_ST_BUSY;
            break;
        case SIO_FLASH_PROG_DONE:
            /* A read still has bytes to hand over; that is not idle yet. */
            status = SIO_FLASH_PROG_ST_READY | SIO_FLASH_PROG_ST_DONE;
            break;
        case SIO_FLASH_PROG_FAILED:
            status = SIO_FLASH_PROG_ST_READY | SIO_FLASH_PROG_ST_ERROR;
            break;
        default:
            status = SIO_FLASH_PROG_ST_READY;
            break;
        }

        /* Space matters only while the host is pushing a write. */
        if (prog->command == SIO_FLASH_PROG_CMD_WRITE &&
            prog->state != SIO_FLASH_PROG_DONE &&
            prog->state != SIO_FLASH_PROG_FAILED &&
            (prog->staged_locked || prog->staged >= SIO_FLASH_PROG_STAGING_SIZE)) {
            status |= SIO_FLASH_PROG_ST_BUF_FULL;
        }

        return status;
    }

    if (index == SIO_FLASH_PROG_REG_ERROR) {
        return prog->error;
    }

    if (index >= SIO_FLASH_PROG_REG_OFFSET(0) &&
        index < SIO_FLASH_PROG_REG_OFFSET(4)) {
        return (uint8_t)(prog->offset >> (8 * (index - SIO_FLASH_PROG_REG_OFFSET(0))));
    }

    if (index >= SIO_FLASH_PROG_REG_LENGTH(0) &&
        index < SIO_FLASH_PROG_REG_LENGTH(4)) {
        return (uint8_t)(prog->length >> (8 * (index - SIO_FLASH_PROG_REG_LENGTH(0))));
    }

    if (index >= SIO_FLASH_PROG_REG_CAPACITY(0) &&
        index < SIO_FLASH_PROG_REG_CAPACITY(4)) {
        return (uint8_t)(prog->capacity >> (8 * (index - SIO_FLASH_PROG_REG_CAPACITY(0))));
    }

    if (index >= SIO_FLASH_PROG_REG_SECTOR(0) &&
        index < SIO_FLASH_PROG_REG_SECTOR(2)) {
        return (uint8_t)(prog->sector_size >> (8 * (index - SIO_FLASH_PROG_REG_SECTOR(0))));
    }

    /*
     * Draining the data port hands the host the slice fetched by READ. The
     * last byte of a slice pulls the next one, and the last byte of the
     * request retires it.
     */
    if (index == SIO_FLASH_PROG_REG_DATA) {
        uint8_t val;

        if (prog->command != SIO_FLASH_PROG_CMD_READ ||
            prog->state != SIO_FLASH_PROG_DONE ||
            prog->consumed >= prog->staged) {
            return 0;
        }

        val = prog->staging[prog->consumed++];

        if (prog->consumed == prog->staged) {
            prog->staged = 0;
            prog->consumed = 0;
            if (prog->taken != prog->length) {
                prog->state = SIO_FLASH_PROG_WORKING;
                k_work_submit(&prog->work);
            }
        }

        return val;
    }

    return 0;
}

static void flash_prog_write(void *ctx, uint8_t index, uint8_t val)
{
    struct sio_flash_prog *prog = ctx;

    if (index == SIO_FLASH_PROG_REG_ENABLE) {
        prog->enabled = (val & BIT(0)) != 0;
        if (!prog->enabled) {
            /* Disabling drops an unfinished request instead of leaving it stale. */
            flash_prog_idle(prog);
        }
        return;
    }

    if (index >= SIO_FLASH_PROG_REG_OFFSET(0) &&
        index < SIO_FLASH_PROG_REG_OFFSET(4)) {
        uint8_t lane = index - SIO_FLASH_PROG_REG_OFFSET(0);

        prog->offset = (prog->offset & ~(0xFFu << (8 * lane))) |
                       ((uint32_t)val << (8 * lane));
        return;
    }

    if (index >= SIO_FLASH_PROG_REG_LENGTH(0) &&
        index < SIO_FLASH_PROG_REG_LENGTH(4)) {
        uint8_t lane = index - SIO_FLASH_PROG_REG_LENGTH(0);

        prog->length = (prog->length & ~(0xFFu << (8 * lane))) |
                       ((uint32_t)val << (8 * lane));
        return;
    }

    if (index == SIO_FLASH_PROG_REG_CMD) {
        if (!prog->enabled) {
            prog->error = flash_prog_errno_to_code(-ENODEV);
            prog->state = SIO_FLASH_PROG_FAILED;
            return;
        }

        if (val != SIO_FLASH_PROG_CMD_READ &&
            val != SIO_FLASH_PROG_CMD_WRITE &&
            val != SIO_FLASH_PROG_CMD_ERASE) {
            prog->error = SIO_FLASH_PROG_ERR_EINVAL;
            prog->state = SIO_FLASH_PROG_FAILED;
            return;
        }

        if (prog->flash == NULL || !device_is_ready(prog->flash)) {
            prog->error = flash_prog_errno_to_code(-ENODEV);
            prog->state = SIO_FLASH_PROG_FAILED;
            return;
        }

        if (flash_prog_check_range(prog, prog->offset, prog->length) != 0) {
            prog->error = SIO_FLASH_PROG_ERR_EINVAL;
            prog->state = SIO_FLASH_PROG_FAILED;
            return;
        }

        prog->command = val;
        prog->staged = 0;
        prog->consumed = 0;
        prog->taken = 0;
        prog->error = SIO_FLASH_PROG_ERR_OK;

        if (val == SIO_FLASH_PROG_CMD_WRITE) {
            /* Payload still has to arrive, so wait for the host. */
            prog->state = SIO_FLASH_PROG_RECEIVING;
        } else {
            prog->state = SIO_FLASH_PROG_WORKING;
            k_work_submit(&prog->work);
        }
        return;
    }

    if (index == SIO_FLASH_PROG_REG_DATA) {
        if (prog->command != SIO_FLASH_PROG_CMD_WRITE ||
            prog->taken >= prog->length) {
            return;
        }
        if (prog->staged_locked || prog->staged >= SIO_FLASH_PROG_STAGING_SIZE) {
            /*
             * Either the work queue is reading the buffer or it is full.
             * Both cases mean the host is meant to poll for space.
             */
            return;
        }

        prog->staging[prog->staged++] = val;
        prog->state = SIO_FLASH_PROG_RECEIVING;

        /*
         * Hand the buffer over when it is full, or when this was the last
         * byte the host is going to send. Without the second condition the
         * tail of a range that is not a multiple of the buffer size would
         * sit there forever. The host polls BUF_FULL, which clears once the
         * work queue has committed the slice.
         */
        if (prog->staged >= SIO_FLASH_PROG_STAGING_SIZE ||
            prog->staged == prog->length - prog->taken) {
            prog->staged_locked = true;
            prog->state = SIO_FLASH_PROG_WORKING;
            k_work_submit(&prog->work);
        }
    }
}

static const struct sio_ldn_ops flash_prog_ops = {
    .read = flash_prog_read,
    .write = flash_prog_write,
};

static struct sio_flash_prog flash_prog_data;

static int sio_flash_prog_init(const struct device *dev)
{
    const struct device *sio;
    const struct device *flash;
    int ret;

    ARG_UNUSED(dev);

    k_work_init(&flash_prog_data.work, flash_prog_work_handler);
    flash_prog_idle(&flash_prog_data);

    sio = DEVICE_DT_GET(DT_INST_PHANDLE(0, sio));
    if (!device_is_ready(sio)) {
        /*
         * Registering against an sio controller that failed to start would
         * leave the host talking to a configuration port nothing services.
         * Report it here instead.
         */
        LOG_ERR("sio controller not ready");
        return -ENODEV;
    }

    /*
     * A missing or unready flash is not fatal: the LDN stays reachable and
     * reports ENODEV for every command it receives.
     */
    flash = COND_CODE_1(DT_INST_NODE_HAS_PROP(0, ext_flash),
                        (DEVICE_DT_GET(DT_INST_PHANDLE(0, ext_flash))), (NULL));
    (void)flash_prog_bind(&flash_prog_data, flash);

    flash_prog_data.handler.ldn = DT_INST_PROP(0, ldn);
    flash_prog_data.handler.ops = &flash_prog_ops;
    flash_prog_data.handler.ctx = &flash_prog_data;

    ret = sio_register_ldn(sio, &flash_prog_data.handler);
    if (ret != 0) {
        return ret;
    }

    LOG_INF("logical device 0x%02x: %u bytes, %u byte sectors",
            flash_prog_data.handler.ldn, flash_prog_data.capacity,
            flash_prog_data.sector_size);

    return 0;
}

DEVICE_DT_INST_DEFINE(0, &sio_flash_prog_init, NULL, NULL, NULL,
                      POST_KERNEL, CONFIG_ESPI_LPC_SIO_FLASH_PROG_INIT_PRIORITY, NULL);
