#define DT_DRV_COMPAT linkedsemi_ls_sio

#include <zephyr/kernel.h>
#include <zephyr/drivers/espi.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>
#include <espi_lpc_common.h>
#include <espi_lpc_sio.h>

LOG_MODULE_REGISTER(sio, CONFIG_ESPI_LOG_LEVEL);

#define PORT_NUM 2

/*
 * The SIO core only owns the configuration mechanism: the 0x2E index
 * register, the 0x2F data register and the LDN selector. Everything a
 * logical device does with its registers lives in that device's own driver
 * and reaches this file through sio_register_ldn().
 */

struct sio_ls_data {
    struct ls_espi_lpc_struct *parent;
    struct peri_ioport_content io_2e;
    struct peri_ioport_content io_2f;
    struct peri_ioport ioport[PORT_NUM];

    /* Register index written to 0x2E, and the LDN selected through 0x07. */
    uint8_t index;
    uint8_t ldn_num;

    /* Storage for the 0x20..0x2F scratch range, part of the config space. */
    uint8_t reg_2x[16];

    /* Handlers registered by the logical devices. */
    sys_slist_t ldn_handlers;
};

struct sio_ls_config {
    const struct device *parent;
    uint16_t host_sio_reg;
    mem_addr_t reg;
};

/* The SIO device is a singleton: one configuration port pair per controller. */

static struct sio_ldn_handler *sio_find_handler(struct sio_ls_data *sio, uint8_t ldn)
{
    sys_snode_t *node;

    SYS_SLIST_FOR_EACH_NODE(&sio->ldn_handlers, node) {
        struct sio_ldn_handler *handler =
            CONTAINER_OF(node, struct sio_ldn_handler, node);

        if (handler->ldn == ldn) {
            return handler;
        }
    }

    return NULL;
}

int sio_register_ldn(const struct device *dev, struct sio_ldn_handler *handler)
{
    struct sio_ls_data *sio;

    if (dev == NULL || handler == NULL || handler->ops == NULL) {
        return -EINVAL;
    }

    sio = dev->data;
    if (sio_find_handler(sio, handler->ldn) != NULL) {
        LOG_ERR("LDN 0x%02x is already taken", handler->ldn);
        return -EALREADY;
    }

    sys_slist_append(&sio->ldn_handlers, &handler->node);
    LOG_DBG("LDN 0x%02x registered", handler->ldn);

    return 0;
}

void sio_unregister_ldn(const struct device *dev, struct sio_ldn_handler *handler)
{
    struct sio_ls_data *sio;

    if (dev == NULL || handler == NULL) {
        return;
    }

    sio = dev->data;
    sys_slist_find_and_remove(&sio->ldn_handlers, &handler->node);
}

/* The SIO controller other drivers bind their logical device to. */

static void io_2e_read(const struct peri_ioport_content *ioport, uint8_t size, void *res)
{
    struct device *dev = ioport->ctx;
    struct sio_ls_data *dev_data = dev->data;
    uint8_t *val = res;

    *val = dev_data->index;
}

static void io_2e_write(const struct peri_ioport_content *ioport, uint8_t size, uint8_t *data)
{
    struct device *dev = ioport->ctx;
    struct sio_ls_data *dev_data = dev->data;

    dev_data->index = *data;
}

static void io_2f_read(const struct peri_ioport_content *ioport, uint8_t size, void *res)
{
    struct device *dev = ioport->ctx;
    struct sio_ls_data *dev_data = dev->data;
    struct sio_ldn_handler *handler;
    uint8_t *val = res;

    if (dev_data->index == 0x07) {
        *val = dev_data->ldn_num;
        return;
    }

    if (dev_data->index == 0x20) {
        *val = 0x26;
        return;
    }

    if (dev_data->index >= 0x20 && dev_data->index < 0x30) {
        *val = dev_data->reg_2x[dev_data->index & 0xf];
        return;
    }

    /*
     * An unclaimed LDN or an unknown register reads as zero rather than
     * asserting. The host selects a logical device before it knows whether
     * this controller implements it, so a probe must not kill the target.
     */
    handler = sio_find_handler(dev_data, dev_data->ldn_num);

    *val = (handler != NULL) ? handler->ops->read(handler->ctx, dev_data->index) : 0;
}

static void io_2f_write(const struct peri_ioport_content *ioport, uint8_t size, uint8_t *data)
{
    struct device *dev = ioport->ctx;
    struct sio_ls_data *dev_data = dev->data;
    struct sio_ldn_handler *handler;
    uint8_t val = *data;

    if (dev_data->index == 0x07) {
        dev_data->ldn_num = val;
        return;
    }

    if (dev_data->index >= 0x20 && dev_data->index < 0x30) {
        dev_data->reg_2x[dev_data->index & 0xf] = val;
        return;
    }

    /* Writes to an unclaimed LDN are dropped, same reasoning as reads. */
    handler = sio_find_handler(dev_data, dev_data->ldn_num);

    if (handler != NULL) {
        handler->ops->write(handler->ctx, dev_data->index, val);
    }
}

static int sio_ls_init(const struct device *dev)
{
    const struct sio_ls_config *dev_cfg = dev->config;
    struct sio_ls_data *dev_data = dev->data;

    if (!device_is_ready(dev_cfg->parent)) {
        LOG_ERR("%s device not ready", dev_cfg->parent->name);
        return -ENODEV;
    }

    sys_slist_init(&dev_data->ldn_handlers);

    for (uint32_t i = 0; i < PORT_NUM; i++) {
        espi_lpc_add_ioport(dev_cfg->parent, &dev_data->ioport[i]);
    }

    return 0;
}

#define LS_SIO_INIT(idx)                                      \
    static struct sio_ls_data sio_ls_data_##idx = {           \
        .ioport = {                                           \
            [0] = {                                           \
                .content = &(struct peri_ioport_content){     \
                    .io_read = io_2e_read,                    \
                    .io_write = io_2e_write,                  \
                    .ctx = (void *)DEVICE_DT_INST_GET(idx),   \
                    .addr = DT_INST_PROP(idx, port),          \
                },                                            \
            },                                                \
            [1] = {                                           \
                .content = &(struct peri_ioport_content){     \
                    .io_read = io_2f_read,                    \
                    .io_write = io_2f_write,                  \
                    .ctx = (void *)DEVICE_DT_INST_GET(idx),   \
                    .addr = DT_INST_PROP(idx, port) + 1,      \
                },                                            \
            },                                                \
        },                                                    \
    };                                                        \
    static const struct sio_ls_config sio_ls_cfg_##idx = {    \
        .parent = DEVICE_DT_GET(DT_INST_PARENT(idx)),         \
        .host_sio_reg = DT_INST_PROP(idx, port),              \
    };                                                        \
    DEVICE_DT_INST_DEFINE(idx,                                \
                          &sio_ls_init,                       \
                          NULL,                               \
                          &sio_ls_data_##idx,                 \
                          &sio_ls_cfg_##idx,                  \
                          POST_KERNEL,                        \
                          CONFIG_ESPI_LPC_SIO_INIT_PRIORITY,  \
                          0);

DT_INST_FOREACH_STATUS_OKAY(LS_SIO_INIT)
