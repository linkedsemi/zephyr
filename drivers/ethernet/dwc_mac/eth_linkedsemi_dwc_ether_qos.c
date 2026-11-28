/*
 * Driver for Synopsys DesignWare MAC
 *
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT linkedsemi_ethernet

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/drivers/reset.h>
#include <zephyr/irq.h>
#include <zephyr/kernel.h>
#include <zephyr/net/ethernet.h>
#include <zephyr/random/random.h>
#include <zephyr/sys/util.h>
#include <zephyr/logging/log.h>

#include <soc.h>
#include <soc_clock.h>
#include <platform.h>

#include "eth_dwmac_priv.h"

LOG_MODULE_REGISTER(dwmac_ls, CONFIG_ETHERNET_LOG_LEVEL);

BUILD_ASSERT(IS_ENABLED(CONFIG_NOCACHE_MEMORY),
         "DWMAC requires CONFIG_NOCACHE_MEMORY for the DMA descriptors");

#define ETH_LS_DESC_ALIGN \
    COND_CODE_1(CONFIG_DCACHE, (CONFIG_DCACHE_LINE_SIZE), (4))

struct eth_ls_config {
    struct dwmac_config dwmac;
    uint32_t base_addr;
    struct ls_clk_cfg *ccfg;
    const struct pinctrl_dev_config *pcfg;
    struct reset_dt_spec reset;
    uint8_t tx_delay;
    uint8_t rx_delay;
    int (*platform_init)(const struct device *dev);
};

int dwmac_bus_init(const struct device *dev)
{
    const struct eth_ls_config *dev_config = dev->config;
    int ret;

    if (dev_config->ccfg->cctl_dev) {
        const struct device *clk_dev = dev_config->ccfg->cctl_dev;
        if (!device_is_ready(clk_dev)) {
            LOG_DBG("%s device not ready", clk_dev->name);
            return -ENODEV;
        }
        ret = clock_control_off(clk_dev, (clock_control_subsys_t)dev_config->ccfg);
        if (ret) {
            LOG_ERR("clock control off failed");
            return ret;
        }
    }

    if (dev_config->reset.dev) {
        if (!device_is_ready(dev_config->reset.dev)) {
            LOG_ERR("Reset controller device is not ready");
            return -ENODEV;
        }

        ret = reset_line_toggle(dev_config->reset.dev, dev_config->reset.id);
        if (ret) {
            LOG_ERR("toggle reset line failed");
            return ret;
        }
    }

    if (dev_config->ccfg->cctl_dev) {
        const struct device *clk_dev = dev_config->ccfg->cctl_dev;
        ret = clock_control_on(clk_dev, (clock_control_subsys_t)dev_config->ccfg);
        if (ret) {
            LOG_ERR("clock control on failed");
            return ret;
        }
    }

    if (dev_config->pcfg) {
        ret = pinctrl_apply_state(dev_config->pcfg, PINCTRL_STATE_DEFAULT);
        if (ret) {
            LOG_DBG("%s: Could not configure pins", dev->name);
        }
    }

    ret = soc_eth_tx_delay_set(dev_config->base_addr, dev_config->tx_delay);
    if (ret) {
        LOG_ERR("failed to set the RGMII TX delay (%d)", ret);
        return ret;
    }

    ret = soc_eth_rx_delay_set(dev_config->base_addr, dev_config->rx_delay);
    if (ret) {
        LOG_ERR("failed to set the RGMII RX delay (%d)", ret);
        return ret;
    }

    return 0;
}

int dwmac_platform_init(const struct device *dev)
{
    const struct eth_ls_config *cfg = dev->config;

    DWMAC_REG_WRITE(MAC_CONF, DWMAC_REG_READ(MAC_CONF) | MAC_CONF_DM);

    DWMAC_REG_WRITE(DMA_SYSBUS_MODE, DMA_SYSBUS_MODE_AAL | DMA_SYSBUS_MODE_FB);

    return cfg->platform_init(dev);
}

static void eth_ls_random_mac(uint8_t *mac_addr)
{
    /* Locally administered, unicast, Linkedsemi OUI prefix */
    mac_addr[0] = 0x02;
    mac_addr[1] = 0x80;
    mac_addr[2] = 0xE1;

    sys_rand_get(&mac_addr[3], 3);
}

#define ETH_LS_PHY_DEV(n)                                                    \
    COND_CODE_1(DT_INST_NODE_HAS_PROP(n, phy_handle),                        \
            (DEVICE_DT_GET_OR_NULL(DT_INST_PHANDLE(n, phy_handle))), (NULL))

#define ETH_LS_PLATFORM_INIT(n)                                                       \
    static int eth_ls_platform_init_##n(const struct device *dev)                     \
    {                                                                                 \
        const struct net_eth_mac_config mac_cfg = NET_ETH_MAC_DT_INST_CONFIG_INIT(n); \
        struct dwmac_priv *p = dev->data;                                             \
        int ret;                                                                      \
                                                                                      \
        p->tx_descs = eth_ls_tx_descs_##n;                                            \
        p->rx_descs = eth_ls_rx_descs_##n;                                            \
                                                                                      \
        IRQ_CONNECT(DT_INST_IRQN(n), DT_INST_IRQ(n, priority), dwmac_isr,             \
                DEVICE_DT_INST_GET(n), 0);                                            \
        irq_enable(DT_INST_IRQN(n));                                                  \
                                                                                      \
        ret = net_eth_mac_load(&mac_cfg, p->mac_addr);                                \
        if (ret == -ENODATA) {                                                        \
            /* No local-mac-address in DT, keep the historic behaviour */             \
            eth_ls_random_mac(p->mac_addr);                                           \
            return 0;                                                                 \
        }                                                                             \
                                                                                      \
        if (ret < 0) {                                                                \
            LOG_ERR("failed to load the MAC address (%d)", ret);                      \
            return ret;                                                               \
        }                                                                             \
                                                                                      \
        return 0;                                                                     \
    }

#define ETH_LS_INST_DEFINE(n)                                                      \
    BUILD_ASSERT(DT_INST_NODE_HAS_PROP(n, clocks),                                 \
             "linkedsemi,ethernet nodes need a clocks property");                  \
    BUILD_ASSERT(DT_INST_NODE_HAS_PROP(n, reg),                                    \
             "linkedsemi,ethernet nodes need a reg property");                     \
                                                                                   \
    static struct dwmac_dma_desc eth_ls_tx_descs_##n[NB_TX_DESCS]                  \
        __nocache_noinit __aligned(ETH_LS_DESC_ALIGN);                             \
    static struct dwmac_dma_desc eth_ls_rx_descs_##n[NB_RX_DESCS]                  \
        __nocache_noinit __aligned(ETH_LS_DESC_ALIGN);                             \
                                                                                   \
    IF_ENABLED(DT_INST_PINCTRL_HAS_NAME(n, default), (PINCTRL_DT_INST_DEFINE(n);)) \
                                                                                   \
    static struct ls_clk_cfg eth_ls_clk_##n = LS_DT_CLK_CFG_ITEM(n);               \
                                                                                   \
    ETH_LS_PLATFORM_INIT(n)                                                        \
                                                                                   \
    static struct dwmac_priv eth_ls_data_##n;                                      \
                                                                                   \
    static const struct eth_ls_config eth_ls_cfg_##n = {                           \
        .dwmac = {                                                                 \
            DEVICE_MMIO_ROM_INIT(DT_DRV_INST(n)),                                  \
            .phy_dev = ETH_LS_PHY_DEV(n),                                          \
            .clock = DEVICE_DT_GET(DT_INST_CLOCKS_CTLR(n)),                        \
            .mac_clk = (clock_control_subsys_t)&eth_ls_clk_##n,                    \
        },                                                                         \
        .base_addr = DT_INST_REG_ADDR(n),                                          \
        .ccfg = &eth_ls_clk_##n,                                                   \
        IF_ENABLED(DT_INST_PINCTRL_HAS_NAME(n, default),                           \
               (.pcfg = PINCTRL_DT_INST_DEV_CONFIG_GET(n),))                       \
        IF_ENABLED(DT_INST_NODE_HAS_PROP(n, resets),                               \
               (.reset = RESET_DT_SPEC_INST_GET(n),))                              \
        .tx_delay = DT_INST_PROP_OR(n, tx_delay, 0),                               \
        .rx_delay = DT_INST_PROP_OR(n, rx_delay, 0),                               \
        .platform_init = eth_ls_platform_init_##n,                                 \
    };                                                                             \
                                                                                   \
    ETH_NET_DEVICE_DT_INST_DEFINE(n,                                               \
        dwmac_probe,                                                               \
        NULL,                                                                      \
        &eth_ls_data_##n,                                                          \
        &eth_ls_cfg_##n,                                                           \
        CONFIG_ETH_INIT_PRIORITY, &dwmac_api, NET_ETH_MTU);

DT_INST_FOREACH_STATUS_OKAY(ETH_LS_INST_DEFINE)
