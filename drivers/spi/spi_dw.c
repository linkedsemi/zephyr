/*
 * Copyright (c) 2015 Intel Corporation.
 * Copyright (c) 2023 Synopsys, Inc. All rights reserved.
 * Copyright (c) 2023 Meta Platforms
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT snps_designware_spi

/* spi_dw.c - Designware SPI driver implementation */

#define LOG_LEVEL CONFIG_SPI_LOG_LEVEL
#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(spi_dw);

#include <errno.h>

#include <zephyr/kernel.h>
#include <zephyr/arch/cpu.h>

#include <zephyr/device.h>
#include <zephyr/init.h>
#include <zephyr/pm/device.h>

#include <zephyr/sys/sys_io.h>
#include <zephyr/sys/util.h>

#include <zephyr/drivers/clock_control.h>
#include <soc_clock.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#ifdef CONFIG_IOAPIC
#include <zephyr/drivers/interrupt_controller/ioapic.h>
#endif

#include <zephyr/drivers/spi_nor.h>
#include <zephyr/drivers/spi.h>
#include <zephyr/drivers/spi_dw_api.h>
#include "spi_rtio.h"
#include <zephyr/irq.h>
#include <zephyr/drivers/dma.h>
#include <zephyr/drivers/dma/dma_dw.h>
#include <zephyr/cache.h>
#include <soc_dma.h>

#include "spi_dw.h"
#include "spi_context.h"

#ifdef CONFIG_PINCTRL
#include <zephyr/drivers/pinctrl.h>
#endif
#include <zephyr/sys/__assert.h>
#include "soc.h"
BUILD_ASSERT(CONFIG_SPI_EXTENDED_MODES == 1,
             "DesignWare SPI driver requires CONFIG_SPI_EXTENDED_MODES to be enabled\n"
             "Please add CONFIG_SPI_EXTENDED_MODES=y to your prj.conf");
#define SPI_DW_DMA_WAIT_TIMEOUT_MS 10000
#define SCKDV_BIT 0xfe
#define TIMING_CALIBRATION_INVALID UINT8_MAX
#define RX_SAMPLE_DLY_MAX 4
#define RX_SAMPLE_DLY_NUM (RX_SAMPLE_DLY_MAX + 1)
#define DFS_4     4
#define Both_Single_Mode 0
#define Single_And_Specific_Mode 1
#define Both_Specific_Mode 2

static bool calib_jedec_id_valid(const uint8_t *id)
{
	return !((id[0] == 0x00U && id[1] == 0x00U && id[2] == 0x00U) ||
		 (id[0] == 0xffU && id[1] == 0xffU && id[2] == 0xffU));
}

static enum jesd216_mode_type calib_jedec_mode(const struct spi_nor_op_info *op_info)
{
	if (op_info != NULL && op_info->mode == JESD216_MODE_444) {
		return JESD216_MODE_444;
	}

	return JESD216_MODE_111;
}

static int calib_read_jedec_id(const struct device *dev,
			       const struct spi_config *config,
			       enum jesd216_mode_type mode, uint8_t *id)
{
	const struct spi_driver_api *api = (const struct spi_driver_api *)dev->api;
	struct spi_nor_op_info jedec_op = SPI_NOR_OP_INFO(
		mode, SPI_NOR_CMD_RDID,
		0, 0, 0, id, SPI_NOR_MAX_ID_LEN, SPI_NOR_DATA_DIRECT_IN);

	return api->spi_nor_op->transceive(dev, config, &jedec_op);
}


static uint8_t calib_pick_best(size_t start, size_t len)
{
	const size_t n = RX_SAMPLE_DLY_NUM;

	if (start == 0U) {
		if (len == n) {
			return 2U;
		}
		if (len >= 4U) {
			return 0U;
		}
		return (uint8_t)(len >> 1);
	}

	if ((start + len) == n) {
		size_t pick = start + 2U;

		return (uint8_t)((pick < n) ? pick : (n - 1U));
	}

	return (uint8_t)(start + (len >> 1));
}

int spi_timing_calibration(const struct device *dev,
				const struct spi_config *config,
				struct spi_nor_op_info *op_info)
{
	const struct spi_dw_config *info = dev->config;
	struct spi_dw_data *data = dev->data;
	struct spi_context *ctx = &data->ctx;
	uint32_t cs = ctx->config->peripheral;
	enum jesd216_mode_type jedec_mode = calib_jedec_mode(op_info);
	uint8_t ref_id[SPI_NOR_MAX_ID_LEN];
	uint8_t read_id[SPI_NOR_MAX_ID_LEN];
	uint8_t valid_bitmap = 0;
	int ret = 0;

	if (info->timing_calibration_disabled) {
		goto no_calibration;
	}

	if (info->timing_calibration_clock_frequency > config->frequency) {
		info->timing_calibration_delay_arr[cs] = 0;
		goto no_calibration;
	}

	if (info->timing_calibration_delay_arr[cs] != TIMING_CALIBRATION_INVALID) {
		LOG_INF("Already executed calibration.");
		goto no_calibration;
	}

	write_baudr(dev, SPI_DW_CLK_DIVIDER(info->clock_frequency, info->timing_calibration_clock_frequency));
	write_rx_sample_dly(dev, 0);

	ret = calib_read_jedec_id(dev, config, jedec_mode, ref_id);
	if (ret != 0) {
		LOG_ERR("reference JEDEC ID read failed at %u Hz",
			info->timing_calibration_clock_frequency);
		goto no_calibration;
	}
	if (!calib_jedec_id_valid(ref_id)) {
		LOG_ERR("reference JEDEC ID is invalid %02x %02x %02x",
			ref_id[0], ref_id[1], ref_id[2]);
		ret = -ENODEV;
		goto no_calibration;
	}
	LOG_INF("reference JEDEC ID %02x %02x %02x @ %u Hz (%s)",
		ref_id[0], ref_id[1], ref_id[2],
		info->timing_calibration_clock_frequency,
		(jedec_mode == JESD216_MODE_444) ? "QPI 4-4-4 calibration" : "SPI 1-1-1 calibration");

	write_baudr(dev, SPI_DW_CLK_DIVIDER(info->clock_frequency, config->frequency));
	for (uint8_t delay = 0; delay <= RX_SAMPLE_DLY_MAX; delay++) {
		write_rx_sample_dly(dev, delay);
		ret = calib_read_jedec_id(dev, config, jedec_mode, read_id);
		if (ret != 0) {
			continue;
		}
		if (memcmp(read_id, ref_id, SPI_NOR_MAX_ID_LEN) == 0) {
			valid_bitmap |= BIT(delay);
		}
	}

	{
		size_t best_start = 0;
		size_t best_len = 0;

		for (size_t i = 0; i < RX_SAMPLE_DLY_NUM; i++) {
			if ((valid_bitmap & BIT(i)) == 0) {
				continue;
			}
			size_t j = i;

			while (j < RX_SAMPLE_DLY_NUM && (valid_bitmap & BIT(j))) {
				j++;
			}
			size_t len = j - i;

			if (len > best_len) {
				best_len = len;
				best_start = i;
			}
			i = j;
		}

		if (best_len == 0U) {
			LOG_ERR("%s: calibration fail (valid_bitmap=0x%02x)",
				__func__, valid_bitmap);
			write_rx_sample_dly(dev, 0);
			info->timing_calibration_delay_arr[cs] = TIMING_CALIBRATION_INVALID;
			ret = -EIO;
			goto no_calibration;
		}

		uint8_t pick = calib_pick_best(best_start, best_len);

		write_rx_sample_dly(dev, pick);
		info->timing_calibration_delay_arr[cs] = pick;
		ret = 0;
		LOG_INF("%s: calibration success delay=%u window=[%zu,%zu) bitmap=0x%02x @ %u Hz",
			__func__, pick, best_start, best_start + best_len,
			valid_bitmap, config->frequency);
	}

	return 0;

no_calibration:
	if (ret) {
		write_baudr(dev, SPI_DW_CLK_DIVIDER(info->clock_frequency,
						    info->timing_calibration_clock_frequency));
		write_rx_sample_dly(dev, 0);
	}

	return ret;
}

static const struct spi_driver_api dw_spi_api;

int spi_dw_timing_calibration_value(const struct device *dev, uint8_t slave,
				    struct spi_dw_timing_calib_value *value)
{
	const struct spi_dw_config *info;

	if (dev == NULL || value == NULL) {
		return -EINVAL;
	}

	if (dev->api != &dw_spi_api) {
		return -EINVAL;
	}

	if (!device_is_ready(dev)) {
		return -ENODEV;
	}

	info = dev->config;
	if (slave >= info->timing_calibration_delay_arr_size) {
		return -EINVAL;
	}
	value->rx_sample_dly = info->timing_calibration_delay_arr[slave];

	LOG_INF("%s: calib value: slave=%u rx_sample_dly=%u",
		dev->name, slave, value->rx_sample_dly);

	return 0;
}

static inline bool spi_dw_is_peripheral(struct spi_dw_data *spi)
{
	return (IS_ENABLED(CONFIG_SPI_PERIPHERAL) &&
		spi_context_is_peripheral(&spi->ctx));
}

static void completed(const struct device *dev, int error)
{
	struct spi_dw_data *spi = dev->data;
	struct spi_context *ctx = &spi->ctx;

	if (error) {
		goto out;
	}

	if (spi_context_tx_on(&spi->ctx) ||
	    spi_context_rx_on(&spi->ctx)) {
		return;
	}

out:
	/* need to give time for FIFOs to drain before issuing more commands */
	while (test_bit_sr_busy(dev) | (!test_bit_sr_tfe(dev))) {
	}

	/* Disabling interrupts */
	write_imr(dev, DW_SPI_IMR_MASK);
	/* Disabling the controller */
	clear_bit_ssienr(dev);

	if (!spi_dw_is_peripheral(spi)) {
		if (spi_cs_is_gpio(ctx->config)) {
			spi_context_cs_control(ctx, false);
		}
		write_ser(dev, 0);
	}

	LOG_DBG("SPI transaction completed %s error",
		    error ? "with" : "without");

	spi_context_complete(&spi->ctx, dev, error);
}

static void push_data(const struct device *dev)
{
	const struct spi_dw_config *info = dev->config;
	struct spi_dw_data *spi = dev->data;
	uint32_t data = 0U;
	uint32_t f_tx;

	if (spi_context_rx_on(&spi->ctx)) {
		f_tx = info->fifo_depth - read_txflr(dev) -
			read_rxflr(dev);
		if ((int)f_tx < 0) {
			f_tx = 0U; /* if rx-fifo is full, hold off tx */
		}
	} else {
		f_tx = info->fifo_depth - read_txflr(dev);
	}

	while (f_tx) {
		if (spi_context_tx_buf_on(&spi->ctx)) {
			switch (spi->dfs) {
			case 1:
				data = UNALIGNED_GET((uint8_t *)
						     (spi->ctx.tx_buf));
				break;
			case 2:
				data = UNALIGNED_GET((uint16_t *)
						     (spi->ctx.tx_buf));
				break;
			case 4:
				data = UNALIGNED_GET((uint32_t *)
						     (spi->ctx.tx_buf));
				break;
			}
		} else if (spi_context_rx_on(&spi->ctx)) {
			/* No need to push more than necessary */
			if ((int)(spi->ctx.rx_len - spi->fifo_diff) <= 0) {
				break;
			}

			data = 0U;
		} else if (spi_context_tx_on(&spi->ctx)) {
			data = 0U;
		} else {
			/* Nothing to push anymore */
			break;
		}

		write_dr(dev, data);

		spi_context_update_tx(&spi->ctx, spi->dfs, 1);
		spi->fifo_diff++;

		f_tx--;
	}

	if (!spi_context_tx_on(&spi->ctx)) {
		/* prevents any further interrupts demanding TX fifo fill */
		write_txftlr(dev, 0);
	}
}

static void pull_data(const struct device *dev)
{
	const struct spi_dw_config *info = dev->config;
	struct spi_dw_data *spi = dev->data;

	while (read_rxflr(dev)) {
		uint32_t data = read_dr(dev);

		if (spi_context_rx_buf_on(&spi->ctx)) {
			switch (spi->dfs) {
			case 1:
				UNALIGNED_PUT(data, (uint8_t *)spi->ctx.rx_buf);
				break;
			case 2:
				UNALIGNED_PUT(data, (uint16_t *)spi->ctx.rx_buf);
				break;
			case 4:
				UNALIGNED_PUT(data, (uint32_t *)spi->ctx.rx_buf);
				break;
			}
		}

		spi_context_update_rx(&spi->ctx, spi->dfs, 1);
		spi->fifo_diff--;
	}

	if (!spi->ctx.rx_len && spi->ctx.tx_len < info->fifo_depth) {
		write_rxftlr(dev, spi->ctx.tx_len - 1);
	} else if (read_rxftlr(dev) >= spi->ctx.rx_len) {
		write_rxftlr(dev, spi->ctx.rx_len - 1);
	}
}


static void spi_dw_dma_rx_callback(const struct device *dev_dma,
						void *user, uint32_t channel, int status)
{
	const struct device *dev = (const struct device *)user;
	struct spi_dw_data *spi = dev->data;

	if (status == DMA_STATUS_COMPLETE || status < 0) {
		spi->dma_status = status;
		k_sem_give(&spi->dma_rx_sem);
		if (status < 0) {
			LOG_ERR("dma rx callback failed: %d", status);
		}
	}
}

static int spi_dw_configure(const struct device *dev,
			    struct spi_dw_data *spi,
			    const struct spi_config *config)
{
	const struct spi_dw_config *info = dev->config;
	uint32_t ctrlr0 = 0U;

	LOG_DBG("%p (prev %p)", config, spi->ctx.config);

	if (spi_context_configured(&spi->ctx, config)) {
		/* Nothing to do */
		return 0;
	}

	if (config->operation & SPI_HALF_DUPLEX) {
		LOG_ERR("Half-duplex not supported");
		return -ENOTSUP;
	}

	/* Verify if requested op mode is relevant to this controller */
	if (config->operation & SPI_OP_MODE_PERIPHERAL) {
		if (!(info->serial_target)) {
			LOG_ERR("Peripheral mode not supported");
			return -ENOTSUP;
		}
	} else {
		if (info->serial_target) {
			LOG_ERR("Controller mode not supported");
			return -ENOTSUP;
		}
	}

	if ((config->operation & SPI_TRANSFER_LSB) ||
	    (IS_ENABLED(CONFIG_SPI_EXTENDED_MODES) &&
	     (config->operation & (SPI_LINES_DUAL |
				   SPI_LINES_QUAD | SPI_LINES_OCTAL)))) {
		LOG_ERR("Unsupported configuration");
		return -EINVAL;
	}

	if (info->max_xfer_size < SPI_WORD_SIZE_GET(config->operation)) {
		LOG_ERR("Max xfer size is %u, word size of %u not allowed",
			info->max_xfer_size, SPI_WORD_SIZE_GET(config->operation));
		return -ENOTSUP;
	}

	/* zero frequency would cause DIV/0 in clk divider calc */
	if (!config->frequency) {
		LOG_ERR("(%s): Frequency must not be zero", dev->name);
		return -EINVAL;
	}

	/* return error if the expected bus frequency is
	 * greater than half of the input core clock frequency
	 */
	if (config->frequency > (info->clock_frequency / DW_SPI_MIN_SCKDIV)) {
		LOG_ERR("(%s): Invalid bus frequency", dev->name);
		return -EINVAL;
	}

	/* Word size */
	if (!IS_ENABLED(CONFIG_SPI_DW_HSSI) && (info->max_xfer_size == 32)) {
		ctrlr0 |= DW_SPI_CTRLR0_DFS_32(SPI_WORD_SIZE_GET(config->operation));
	} else {
		ctrlr0 |= DW_SPI_CTRLR0_DFS_16(SPI_WORD_SIZE_GET(config->operation));
	}

	/* Determine how many bytes are required per-frame */
	spi->dfs = SPI_WS_TO_DFS(SPI_WORD_SIZE_GET(config->operation));

	/* SPI mode */
	if (SPI_MODE_GET(config->operation) & SPI_MODE_CPOL) {
		ctrlr0 |= DW_SPI_CTRLR0_SCPOL;
	}

	if (SPI_MODE_GET(config->operation) & SPI_MODE_CPHA) {
		ctrlr0 |= DW_SPI_CTRLR0_SCPH;
	}

	if (SPI_MODE_GET(config->operation) & SPI_MODE_LOOP) {
		ctrlr0 |= DW_SPI_CTRLR0_SRL;
	}

	/* Installing the configuration */
	write_ctrlr0(dev, ctrlr0);

	/* At this point, it's mandatory to set this on the context! */
	spi->ctx.config = config;

	if (!spi_dw_is_peripheral(spi)) {
		/* Baud rate and Slave select, for master only */
		if (info->timing_calibration_disabled) {
			write_baudr(dev, SPI_DW_CLK_DIVIDER(info->clock_frequency, config->frequency));
			write_rx_sample_dly(dev, 0);
		} else if (TIMING_CALIBRATION_INVALID != info->timing_calibration_delay_arr[config->peripheral]) {
			write_baudr(dev, SPI_DW_CLK_DIVIDER(info->clock_frequency, config->frequency));
			write_rx_sample_dly(dev, info->timing_calibration_delay_arr[config->peripheral]);
		} else {
			write_baudr(dev, SPI_DW_CLK_DIVIDER(info->clock_frequency, info->timing_calibration_clock_frequency));
			write_rx_sample_dly(dev, 0);
		}

		if ((info->clock_frequency % config->frequency)!=0) {
			LOG_INF("The hardware design results in the actual frequency not being equal to the set frequency,actual freq %u",
				   (info->clock_frequency)/(((SPI_DW_CLK_DIVIDER(info->clock_frequency,config->frequency)))&SCKDV_BIT));
		}
		write_ser(dev, 1 << config->peripheral);
	}

	if (spi_dw_is_peripheral(spi)) {
		LOG_DBG("Installed peripheral config %p:"
			    " ws/dfs %u/%u, mode %u/%u/%u",
			    config,
			    SPI_WORD_SIZE_GET(config->operation), spi->dfs,
			    (SPI_MODE_GET(config->operation) &
			     SPI_MODE_CPOL) ? 1 : 0,
			    (SPI_MODE_GET(config->operation) &
			     SPI_MODE_CPHA) ? 1 : 0,
			    (SPI_MODE_GET(config->operation) &
			     SPI_MODE_LOOP) ? 1 : 0);
	} else {
		LOG_DBG("Installed controller config %p: freq %uHz (div = %u),"
			    " ws/dfs %u/%u, mode %u/%u/%u, peripheral %u",
			    config, config->frequency,
			    SPI_DW_CLK_DIVIDER(info->clock_frequency,
					       config->frequency),
			    SPI_WORD_SIZE_GET(config->operation), spi->dfs,
			    (SPI_MODE_GET(config->operation) &
			     SPI_MODE_CPOL) ? 1 : 0,
			    (SPI_MODE_GET(config->operation) &
			     SPI_MODE_CPHA) ? 1 : 0,
			    (SPI_MODE_GET(config->operation) &
			     SPI_MODE_LOOP) ? 1 : 0,
			    config->peripheral);
	}

	return 0;
}

static int spi_dw_configure_support_all(const struct device *dev,
					struct spi_dw_data *spi,
					const struct spi_config *config)
{
	const struct spi_dw_config *info = dev->config;
	uint32_t ctrlr0 = 0U;

	LOG_DBG("%p (prev %p)", config, spi->ctx.config);


	if (config->operation & SPI_HALF_DUPLEX) {
		LOG_ERR("Half-duplex not supported");
		return -ENOTSUP;
	}

	/* Verify if requested op mode is relevant to this controller */
	if (config->operation & SPI_OP_MODE_PERIPHERAL) {
		if (!(info->serial_target)) {
			LOG_ERR("Peripheral mode not supported");
			return -ENOTSUP;
		}
	} else {
		if (info->serial_target) {
			LOG_ERR("Controller mode not supported");
			return -ENOTSUP;
		}
	}

	if (config->operation & SPI_TRANSFER_LSB) {
		LOG_ERR("LSB-first not supported");
		return -EINVAL;
	}

	if (!config->frequency) {
		LOG_ERR("(%s): Frequency must not be zero", dev->name);
		return -EINVAL;
	}

	/* return error if the expected bus frequency is
	 * greater than half of the input core clock frequency
	 */
	if (config->frequency > (info->clock_frequency / DW_SPI_MIN_SCKDIV)) {
		LOG_ERR("(%s): Invalid bus frequency", dev->name);
		return -EINVAL;
	}

	if (IS_ENABLED(CONFIG_SPI_EXTENDED_MODES)) {
		if ((config->operation & SPI_LINES_MASK) == SPI_LINES_QUAD) {
			ctrlr0 |= DW_SPI_CTRLR0_FRF_QUAD;
			LOG_DBG("Quad Line");
		}else if ((config->operation & SPI_LINES_MASK) == SPI_LINES_SINGLE) {
			ctrlr0 |= DW_SPI_CTRLR0_FRF_STD;
			LOG_DBG("Single Line");
		}else if((config->operation & SPI_LINES_MASK) == SPI_LINES_DUAL) {
			ctrlr0 |= DW_SPI_CTRLR0_FRF_DUAL;
			LOG_DBG("Dual Line");
		}else {
			LOG_DBG("  Unsupported configuration");
			return -EINVAL;
		}
	}else {
		return -EINVAL;

	}

	if (info->max_xfer_size < SPI_WORD_SIZE_GET(config->operation)) {
		LOG_ERR("Max xfer size is %u, word size of %u not allowed",
			info->max_xfer_size, SPI_WORD_SIZE_GET(config->operation));
		return -ENOTSUP;
	}

	/* Word size */
	if (info->max_xfer_size == 32) {
		ctrlr0 |= DW_SPI_CTRLR0_DFS_32(SPI_WORD_SIZE_GET(config->operation));
	} else {
		ctrlr0 |= DW_SPI_CTRLR0_DFS_16(SPI_WORD_SIZE_GET(config->operation));
	}

	/* Determine how many bytes are required per-frame */
	spi->dfs = SPI_WS_TO_DFS(SPI_WORD_SIZE_GET(config->operation));

	/* SPI mode */
	if (SPI_MODE_GET(config->operation) & SPI_MODE_CPOL) {
		ctrlr0 |= DW_SPI_CTRLR0_SCPOL;
	}

	if (SPI_MODE_GET(config->operation) & SPI_MODE_CPHA) {
		ctrlr0 |= DW_SPI_CTRLR0_SCPH;
	}

	if (SPI_MODE_GET(config->operation) & SPI_MODE_LOOP) {
		ctrlr0 |= DW_SPI_CTRLR0_SRL;
	}

	/* Installing the configuration */
	write_ctrlr0(dev, ctrlr0);

	/* At this point, it's mandatory to set this on the context! */
	spi->ctx.config = config;

	if (!spi_dw_is_peripheral(spi)) {
		/* Baud rate and chip select, for controller only */
		if (info->timing_calibration_disabled) {
			write_baudr(dev, SPI_DW_CLK_DIVIDER(info->clock_frequency, config->frequency));
			write_rx_sample_dly(dev, 0);
		} else if (TIMING_CALIBRATION_INVALID != info->timing_calibration_delay_arr[config->peripheral]) {
			write_baudr(dev, SPI_DW_CLK_DIVIDER(info->clock_frequency, config->frequency));
			write_rx_sample_dly(dev, info->timing_calibration_delay_arr[config->peripheral]);
		} else {
			write_baudr(dev, SPI_DW_CLK_DIVIDER(info->clock_frequency, info->timing_calibration_clock_frequency));
			write_rx_sample_dly(dev, 0);
		}
		if ((info->clock_frequency % config->frequency)!=0) {
			LOG_INF("The hardware design results in the actual frequency not being equal to the set frequency,actual freq %u",
				   (info->clock_frequency)/(((SPI_DW_CLK_DIVIDER(info->clock_frequency,config->frequency)))&SCKDV_BIT));
		}
		write_ser(dev, 0);
	}

	if (spi_dw_is_peripheral(spi)) {
		LOG_DBG("Installed peripheral config %p:"
			" ws/dfs %u/%u, mode %u/%u/%u",
			config,
			SPI_WORD_SIZE_GET(config->operation), spi->dfs,
			(SPI_MODE_GET(config->operation) &
			SPI_MODE_CPOL) ? 1 : 0,
			(SPI_MODE_GET(config->operation) &
			SPI_MODE_CPHA) ? 1 : 0,
			(SPI_MODE_GET(config->operation) &
			SPI_MODE_LOOP) ? 1 : 0);
	} else {
		LOG_DBG("Installed controller config %p: freq %uHz (div = %u),"
			    " ws/dfs %u/%u, mode %u/%u/%u, peripheral %u",
			    config, config->frequency,
			    SPI_DW_CLK_DIVIDER(info->clock_frequency,
				config->frequency),
			    SPI_WORD_SIZE_GET(config->operation), spi->dfs,
			    (SPI_MODE_GET(config->operation) &
			    SPI_MODE_CPOL) ? 1 : 0,
			    (SPI_MODE_GET(config->operation) &
			    SPI_MODE_CPHA) ? 1 : 0,
			    (SPI_MODE_GET(config->operation) &
			    SPI_MODE_LOOP) ? 1 : 0,
			    config->peripheral);
	}

	return 0;
}

static uint32_t spi_dw_compute_ndf(const struct spi_buf *rx_bufs,
				   size_t rx_count, uint8_t dfs)
{
	uint32_t len = 0U;

	for (; rx_count; rx_bufs++, rx_count--) {
		if (len > (UINT16_MAX - rx_bufs->len)) {
			goto error;
		}

		len += rx_bufs->len;
	}

	if (len) {
		return (len / dfs) - 1;
	}
error:
	return UINT32_MAX;
}

static void spi_dw_update_txftlr(const struct device *dev,
				 struct spi_dw_data *spi)
{
	const struct spi_dw_config *info = dev->config;
	uint32_t dw_spi_txftlr_dflt = (info->fifo_depth * 1) / 2;
	uint32_t reg_data = dw_spi_txftlr_dflt;

	if (spi_dw_is_peripheral(spi)) {
		if (!spi->ctx.tx_len) {
			reg_data = 0U;
		} else if (spi->ctx.tx_len < dw_spi_txftlr_dflt) {
			reg_data = spi->ctx.tx_len - 1;
		}
	} else {
#if defined(CONFIG_SPI_DW_HSSI) && defined(CONFIG_SPI_EXTENDED_MODES)
		/*
		 * TXFTLR field in the TXFTLR register is valid only for
		 * Controller mode operation
		 */
		if (!spi->ctx.tx_len) {
			reg_data = 0U;
		} else if (spi->ctx.tx_len < dw_spi_txftlr_dflt) {
			reg_data = (spi->ctx.tx_len - 1) << DW_SPI_TXFTLR_TXFTLR_SHIFT;
		}
#endif
	}

	LOG_DBG("TxFTLR: %u", reg_data);

	write_txftlr(dev, reg_data);
}

static int transceive(const struct device *dev,
		      const struct spi_config *config,
		      const struct spi_buf_set *tx_bufs,
		      const struct spi_buf_set *rx_bufs,
		      bool asynchronous,
		      spi_callback_t cb,
		      void *userdata)
{
	const struct spi_dw_config *info = dev->config;
	struct spi_dw_data *spi = dev->data;
	uint32_t tmod = DW_SPI_CTRLR0_TMOD_TX_RX;
	uint32_t dw_spi_rxftlr_dflt = (info->fifo_depth * 5) / 8;
	uint32_t reg_data;
	int ret;

	spi_context_lock(&spi->ctx, asynchronous, cb, userdata, config);

#ifdef CONFIG_PM_DEVICE
	if (!pm_device_is_busy(dev)) {
		pm_device_busy_set(dev);
	}
#endif /* CONFIG_PM_DEVICE */

	/* Configure */
	ret = spi_dw_configure(dev, spi, config);
	if (ret) {
		goto out;
	}

	if (!rx_bufs || !rx_bufs->buffers) {
		tmod = DW_SPI_CTRLR0_TMOD_TX;
	} else if (!tx_bufs || !tx_bufs->buffers) {
		tmod = DW_SPI_CTRLR0_TMOD_RX;
	}

	/* ToDo: add a way to determine EEPROM mode */

	if (tmod >= DW_SPI_CTRLR0_TMOD_RX &&
	    !spi_dw_is_peripheral(spi)) {
		reg_data = spi_dw_compute_ndf(rx_bufs->buffers,
					      rx_bufs->count,
					      spi->dfs);
		if (reg_data == UINT32_MAX) {
			ret = -EINVAL;
			goto out;
		}

		write_ctrlr1(dev, reg_data);
	} else {
		write_ctrlr1(dev, 0);
	}

	if (spi_dw_is_peripheral(spi)) {
		/* Enabling SDO line relevantly */
		if (tmod == DW_SPI_CTRLR0_TMOD_RX) {
			tmod |= DW_SPI_CTRLR0_SLV_OE;
		} else {
			tmod &= ~DW_SPI_CTRLR0_SLV_OE;
		}
	}

	/* Updating TMOD in CTRLR0 register */
	reg_data = read_ctrlr0(dev);
	reg_data &= ~DW_SPI_CTRLR0_TMOD_RESET;
	reg_data |= tmod;

	write_ctrlr0(dev, reg_data);

	/* Set buffers info */
	spi_context_buffers_setup(&spi->ctx, tx_bufs, rx_bufs, spi->dfs);

	spi->fifo_diff = 0U;

	/* Tx Threshold */
	spi_dw_update_txftlr(dev, spi);

	/* Does Rx thresholds needs to be lower? */
	reg_data = dw_spi_rxftlr_dflt;

	if (spi_dw_is_peripheral(spi)) {
		if (spi->ctx.rx_len &&
		    spi->ctx.rx_len < dw_spi_rxftlr_dflt) {
			reg_data = spi->ctx.rx_len - 1;
		}
	} else {
		if (spi->ctx.rx_len && spi->ctx.rx_len < info->fifo_depth) {
			reg_data = spi->ctx.rx_len - 1;
		}
	}

	/* Rx Threshold */
	write_rxftlr(dev, reg_data);

	/* Enable interrupts */
	reg_data = !rx_bufs ?
		DW_SPI_IMR_UNMASK & DW_SPI_IMR_MASK_RX :
		DW_SPI_IMR_UNMASK;
	write_imr(dev, reg_data);

	if (!spi_dw_is_peripheral(spi)) {
		/* GPIO CS still needs SER, or the controller never shifts. */
		if (spi_cs_is_gpio(config)) {
			spi_context_cs_control(&spi->ctx, true);
		}
		write_ser(dev, BIT(config->peripheral));
	}

	LOG_DBG("Enabling controller");
	set_bit_ssienr(dev);

	ret = spi_context_wait_for_completion(&spi->ctx);

#ifdef CONFIG_SPI_PERIPHERAL
	if (spi_context_is_peripheral(&spi->ctx) && !ret) {
		ret = spi->ctx.recv_frames;
	}
#endif /* CONFIG_SPI_PERIPHERAL */

out:
	spi_context_release(&spi->ctx, ret);

	pm_device_busy_clear(dev);

	return ret;
}

#define SPI_DMA_LLI_BLOCK_WORDS 2047
#define ALIGN_DOWN(x,a) ((uintptr_t)(x) & ~((uintptr_t)(a)-1))
#define ALIGN_UP(x,a)   (((uintptr_t)(x) + ((a)-1)) & ~((uintptr_t)(a)-1))
static int build_rx_lli_chain(struct spi_dw_data *spi,
		      struct dma_block_config *blk,
		      uint32_t *blk_cnt,
		      uintptr_t dr_addr,
		      uintptr_t dst_addr,
		      size_t len_bytes)
{
	if (len_bytes == 0) { *blk_cnt = 0; return 0; }
	if (len_bytes % spi->dfs) { return -EINVAL; }

	uint32_t words = len_bytes / spi->dfs;
	uint32_t wpb   = SPI_DMA_LLI_BLOCK_WORDS;

	uint32_t need  = (words + wpb - 1) / wpb;
	if (need > CONFIG_DMA_DW_LLI_POOL_SIZE) return -E2BIG;

	size_t step_bytes = (size_t)wpb * spi->dfs;
	uint32_t remain = words;

	for (uint32_t i = 0; i < need; i++) {
		uint32_t w = (remain > wpb) ? wpb : remain;
		memset(&blk[i], 0, sizeof(struct dma_block_config));
		blk[i].block_size      = w;
		blk[i].source_address  = (uint32_t)dr_addr;
		blk[i].dest_address    = (uint32_t)(dst_addr + (size_t)i * step_bytes);
		blk[i].source_addr_adj = DMA_ADDR_ADJ_NO_CHANGE;
		blk[i].dest_addr_adj   = DMA_ADDR_ADJ_INCREMENT;
		blk[i].next_block      = (i + 1 < need) ? &blk[i + 1] : NULL;
		remain -= w;
	}
	*blk_cnt = need;
	return 0;
}

static int transceive_read(const struct device *dev,
		      const struct spi_config *config,
		      struct spi_nor_op_info *op_info,
		      const struct spi_buf_set *tx_bufs,
		      const struct spi_buf_set *rx_bufs,
		      bool asynchronous,
		      spi_callback_t cb,
		      void *userdata,uint32_t opcode,uint32_t addr)
{
	const struct spi_dw_config *info = dev->config;
	struct spi_dw_data *spi = dev->data;
	uint32_t tmod = DW_SPI_CTRLR0_TMOD_TX_RX;

	uint32_t reg_data;
	int ret;

	spi_context_lock(&spi->ctx, asynchronous, cb, userdata, config);

#ifdef CONFIG_PM_DEVICE
	if (!pm_device_is_busy(dev)) {
		pm_device_busy_set(dev);
	}
#endif /* CONFIG_PM_DEVICE */

	/* Configure */
	ret = spi_dw_configure_support_all(dev, spi, config);
	if (ret) {
		goto out;
	}
	tmod = DW_SPI_CTRLR0_TMOD_RX;

	if (spi_dw_is_peripheral(spi)) {
		/* Enabling MISO line relevantly */

		tmod |= DW_SPI_CTRLR0_SLV_OE;
	}

	/* Updating TMOD in CTRLR0 register */
	reg_data = read_ctrlr0(dev);
	reg_data &= ~DW_SPI_CTRLR0_TMOD_RESET;
	reg_data |= tmod;

	write_ctrlr0(dev, reg_data);

	if (tmod >= DW_SPI_CTRLR0_TMOD_RX &&
			!spi_dw_is_peripheral(spi)) {
			reg_data = spi_dw_compute_ndf(rx_bufs->buffers,
					      rx_bufs->count,
					      spi->dfs);
			if (reg_data == UINT32_MAX) {
				ret = -EINVAL;
				goto out;
			}
			write_ctrlr1(dev,reg_data);
	} else {
		write_ctrlr1(dev, 0);
	}
	write_imr(dev, DW_SPI_ISR_ERRORS_MASK);
	clear_interrupts(dev);

	set_bit_ssienr(dev);

	if ((op_info->mode==JESD216_MODE_144)||(op_info->mode==JESD216_MODE_122)||((op_info->mode==JESD216_MODE_444) &&(op_info->addr_len!=0))) {
		if (op_info->addr_len==3) {
			uint32_t addr_bit =0;
			addr_bit=addr<<8;
			write_dr(dev, opcode);
			write_dr(dev, addr_bit);

		}else {
			write_dr(dev, opcode);
			write_dr(dev, addr);
			write_dr(dev, 0);
		}
	}else if (((op_info->mode==JESD216_MODE_444) &&(op_info->addr_len==0))) {
		write_dr(dev, opcode);
	}else{
		write_dr(dev, opcode);
		write_dr(dev, addr);
	}

	uintptr_t start = (uintptr_t)rx_bufs->buffers[0].buf;
	uintptr_t end   = start + rx_bufs->buffers[0].len;
	uintptr_t aligned_start = start & ~(SPI_DW_ALIGN_SIZE - 1);
	uintptr_t aligned_end   = (end + SPI_DW_ALIGN_SIZE - 1) & ~(SPI_DW_ALIGN_SIZE - 1);
	size_t aligned_size = aligned_end - aligned_start;
	if (info->dev_dma_rx == NULL || !device_is_ready(info->dev_dma_rx)) {
		LOG_ERR("RX DMA device not ready");
		ret = -ENODEV;
		goto end_xfer;
	}
	struct dma_block_config blk[CONFIG_DMA_DW_LLI_POOL_SIZE];
	uint32_t blk_cnt = 0;
	uintptr_t dr_addr  = (uintptr_t)(DEVICE_MMIO_GET(dev) + ((spi->dfs==4)?DW_SPI_DR_REVERSED:DW_SPI_REG_DR));
	uintptr_t dst_addr = (uintptr_t)rx_bufs->buffers[0].buf;
	size_t len_bytes   = rx_bufs->buffers[0].len;

	ret = build_rx_lli_chain(spi, blk, &blk_cnt, dr_addr, dst_addr, len_bytes);
	if (ret) {
		LOG_ERR("build_rx_lli_chain failed: %d (len=%u, dfs=%u)", ret, (unsigned)len_bytes, spi->dfs);
		goto end_xfer;
	}

	sys_cache_data_invd_range((void *)aligned_start, aligned_size);

	struct dma_config dma_cfg_rx;
	/* Config DMA Config */
	uint32_t burst_sz = (spi->dfs == 4) ? 8 : 1;
	uint32_t dmardl = (spi->dfs == 4) ? 7 : 0;
	memset(&dma_cfg_rx, 0, sizeof(dma_cfg_rx));
	dma_cfg_rx.dma_slot          = info->dma_handshake_rx;
	dma_cfg_rx.channel_direction = PERIPHERAL_TO_MEMORY;
	dma_cfg_rx.complete_callback_en=0;
	dma_cfg_rx.channel_priority = 0;
	dma_cfg_rx.source_data_size  = spi->dfs;
	dma_cfg_rx.dest_data_size    = spi->dfs;
	dma_cfg_rx.source_burst_length = burst_sz;
	dma_cfg_rx.dest_burst_length  = burst_sz;
	dma_cfg_rx.block_count       = blk_cnt;
	dma_cfg_rx.head_block        = &blk[0];
	dma_cfg_rx.user_data         = (void *)dev;
	dma_cfg_rx.dma_callback      = spi_dw_dma_rx_callback;

	k_sem_reset(&spi->dma_rx_sem);

	/* Config DMA controller */
	ret = dma_config(info->dev_dma_rx, info->dma_channel_rx, &dma_cfg_rx);
	if (ret < 0) {
		LOG_ERR("dma_config rx failed %d", ret);
		return ret;
	}

	/* Start DMA */
	ret = dma_start(info->dev_dma_rx, info->dma_channel_rx);
	if (ret < 0) {
		LOG_ERR("dma_start rx failed %d", ret);
		return ret;
	}

	/* Open SPI DMA */
	write_dmardlr(dev, dmardl);
	write_dmacr(dev, DW_SPI_RDMAE_BIT);  // Enable RX DMA

	if (!spi_dw_is_peripheral(spi)) {
		/* if cs is not defined as gpio, use hw cs */
		if (spi_cs_is_gpio(config)) {
			spi_context_cs_control(&spi->ctx, true);
			write_ser(dev, BIT(config->peripheral));
		} else {
			write_ser(dev, BIT(config->peripheral));
		}
	}

	/* Wait DMA finish */
	ret = k_sem_take(&spi->dma_rx_sem, K_MSEC(SPI_DW_DMA_WAIT_TIMEOUT_MS));
	if (ret < 0) {
		LOG_ERR("DMA RX timeout");
		ret = -ETIMEDOUT;
	} else {
		ret = 0;
	}
	if ((spi->dma_status < 0) && (ret == 0)) {
		ret = spi->dma_status;
	}

	write_dmacr(dev, 0);
	write_imr(dev, DW_SPI_IMR_MASK);
	clear_interrupts(dev);
	clear_bit_ssienr(dev);
end_xfer:
	if (!spi_dw_is_peripheral(spi)) {
		/* if cs is not defined as gpio, use hw cs */
		if (spi_cs_is_gpio(config)) {
			spi_context_cs_control(&spi->ctx, false);
			write_ser(dev, 0);
		} else {
			write_ser(dev, 0);
		}
	}

	sys_cache_data_invd_range((void *)aligned_start, aligned_size);
	spi_context_complete(&spi->ctx, dev, 0);
out:
	spi_context_release(&spi->ctx, ret);

#ifdef CONFIG_PM_DEVICE
    pm_device_busy_clear(dev);
#endif

	return ret;
}

static void spi_dw_dma_tx_callback(const struct device *dev_dma,
				   void *user, uint32_t channel, int status)
{
	const struct device *dev = (const struct device *)user;
	struct spi_dw_data *spi = dev->data;

	if (status == DMA_STATUS_COMPLETE || status < 0) {
		spi->dma_status = status;
		k_sem_give(&spi->dma_tx_sem);
		if (status < 0) {
			LOG_ERR("dma tx callback failed: %d", status);
		}
	}
}
static int build_tx_lli_chain(struct spi_dw_data *spi,
		      struct dma_block_config *blk,
		      uint32_t *blk_cnt,
		      uintptr_t src_addr,
		      uintptr_t dr_addr,
		      size_t len_bytes)
{
	if (len_bytes == 0) { *blk_cnt = 0; return 0; }
	if (len_bytes % spi->dfs) { return -EINVAL; }

	uint32_t words = len_bytes / spi->dfs;
	uint32_t wpb   = SPI_DMA_LLI_BLOCK_WORDS;
	uint32_t need  = (words + wpb - 1) / wpb;
	if (need > CONFIG_DMA_DW_LLI_POOL_SIZE) return -E2BIG;

	size_t step_bytes = (size_t)wpb * spi->dfs;
	uint32_t remain = words;

	for (uint32_t i = 0; i < need; i++) {
	uint32_t w = (remain > wpb) ? wpb : remain;
	memset(&blk[i], 0, sizeof(struct dma_block_config));
	blk[i].block_size      = w;
	blk[i].source_address  = (uint32_t)(src_addr + (size_t)i * step_bytes);
	blk[i].dest_address    = (uint32_t)dr_addr;
	blk[i].source_addr_adj = DMA_ADDR_ADJ_INCREMENT;
	blk[i].dest_addr_adj   = DMA_ADDR_ADJ_NO_CHANGE;
	blk[i].next_block      = (i + 1 < need) ? &blk[i + 1] : NULL;
	remain -= w;
	}

	*blk_cnt = need;
	return 0;
}

static void spi_dw_spi_ctrlr0_write_config(const struct device *dev,
			   struct spi_nor_op_info *op_info,
			   uint8_t trans_type)
{
	uint32_t spi_ctrlr0 = 0;

	spi_ctrlr0 |= DW_SPI_SPI_CTRLR0_TRANS_TYPE(trans_type);
	spi_ctrlr0 |= DW_SPI_SPI_CTRLR0_INST_L_8BIT;
	spi_ctrlr0 |= DW_SPI_SPI_CTRLR0_ADDR_L(op_info->addr_len);

	write_spi_ctrlr0(dev, spi_ctrlr0);
}


static int transceive_write_opcode_addr(const struct device *dev,
		      const struct spi_config *config,
		      struct spi_nor_op_info *op_info,
		      bool asynchronous,
		      spi_callback_t cb,
		      void *userdata)
{
	struct spi_dw_data *spi = dev->data;
	uint32_t tmod = DW_SPI_CTRLR0_TMOD_TX_RX;
	uint32_t reg_data;
	int ret;

	struct spi_config config_quad = *config;
	config_quad.operation &= ~SPI_LINES_MASK;
	config_quad.operation |= SPI_LINES_QUAD;
	config_quad.operation &= ~SPI_WORD_SIZE_MASK;
	config_quad.operation |= (8U << SPI_WORD_SIZE_SHIFT);
	spi_context_lock(&spi->ctx, asynchronous, cb, userdata, &config_quad);
#ifdef CONFIG_PM_DEVICE
	if (!pm_device_is_busy(dev)) {
		pm_device_busy_set(dev);
	}
#endif /* CONFIG_PM_DEVICE */


	/* Configure */
	ret = spi_dw_configure_support_all(dev, spi, &config_quad);
	if (ret) {
		goto out;
	}

	tmod = DW_SPI_CTRLR0_TMOD_TX;

	if (spi_dw_is_peripheral(spi)) {
		/* Enabling MISO line relevantly */
			tmod &= ~DW_SPI_CTRLR0_SLV_OE;
	}

	/* Updating TMOD in CTRLR0 register */
	reg_data = read_ctrlr0(dev);
	reg_data &= ~DW_SPI_CTRLR0_TMOD_RESET;
	reg_data |= tmod;

	write_ctrlr0(dev, reg_data);

	spi_dw_spi_ctrlr0_write_config(dev,op_info,Both_Specific_Mode);

	write_imr(dev, DW_SPI_ISR_ERRORS_MASK);

	while (read_txflr(dev) != 0);
	set_bit_ssienr(dev);

	write_dr(dev, op_info->opcode);
	if (op_info->addr_len!=0) {
		write_dr(dev, op_info->addr);
	}

	if (!spi_dw_is_peripheral(spi)) {
		/* if cs is not defined as gpio, use hw cs */
		if (spi_cs_is_gpio(config)) {
			spi_context_cs_control(&spi->ctx, true);
			write_ser(dev, BIT(config->peripheral));
		} else {
			write_ser(dev, BIT(config->peripheral));
		}
	}

	while (test_bit_sr_busy(dev) | (!test_bit_sr_tfe(dev))) {
	}

	if (!spi_dw_is_peripheral(spi)) {
		/* if cs is not defined as gpio, use hw cs */
		if (spi_cs_is_gpio(config)) {
			spi_context_cs_control(&spi->ctx, false);
			write_ser(dev, 0);
		} else {
			write_ser(dev, 0);
		}
	}
	clear_bit_ssienr(dev);
out:
	spi_context_release(&spi->ctx, ret);

#ifdef CONFIG_PM_DEVICE
	pm_device_busy_clear(dev);
#endif

	return ret;
}

static int transceive_write(const struct device *dev,
		      const struct spi_config *config,
		      const struct spi_buf_set *tx_bufs,
		      const struct spi_buf_set *rx_bufs,
		      bool asynchronous,
		      spi_callback_t cb,
		      void *userdata,uint32_t opcode,uint32_t addr)
{
	const struct spi_dw_config *info = dev->config;
	struct spi_dw_data *spi = dev->data;
	uint32_t tmod = DW_SPI_CTRLR0_TMOD_TX_RX;
	uint32_t reg_data;
	int ret;

	spi_context_lock(&spi->ctx, asynchronous, cb, userdata, config);

#ifdef CONFIG_PM_DEVICE
	if (!pm_device_is_busy(dev)) {
		pm_device_busy_set(dev);
	}
#endif /* CONFIG_PM_DEVICE */

	/* Configure */
	ret = spi_dw_configure_support_all(dev, spi, config);
	if (ret) {
		goto out;
	}

	tmod = DW_SPI_CTRLR0_TMOD_TX;

	if (spi_dw_is_peripheral(spi)) {
		/* Enabling MISO line relevantly */
			tmod &= ~DW_SPI_CTRLR0_SLV_OE;
	}

	/* Updating TMOD in CTRLR0 register */
	reg_data = read_ctrlr0(dev);
	reg_data &= ~DW_SPI_CTRLR0_TMOD_RESET;
	reg_data |= tmod;

	write_ctrlr0(dev, reg_data);

	write_imr(dev, DW_SPI_ISR_ERRORS_MASK);
	clear_interrupts(dev);

	set_bit_ssienr(dev);
	write_dr(dev, opcode);
	write_dr(dev, addr);

	uintptr_t start =(uintptr_t)tx_bufs->buffers[0].buf;
	uintptr_t end   = start + tx_bufs->buffers[0].len;
	uintptr_t aligned_start = start & ~(SPI_DW_ALIGN_SIZE - 1);
	uintptr_t aligned_end   = (end + SPI_DW_ALIGN_SIZE - 1) & ~(SPI_DW_ALIGN_SIZE - 1);
	size_t aligned_size = aligned_end - aligned_start;

	if (info->dev_dma_tx == NULL || !device_is_ready(info->dev_dma_tx)) {
		LOG_ERR("TX DMA device not ready");
		ret = -ENODEV;
		goto end_xfer;
	}
	struct dma_block_config blk[CONFIG_DMA_DW_LLI_POOL_SIZE];
	uint32_t blk_cnt = 0;
	uintptr_t dr_addr  = (uintptr_t)(DEVICE_MMIO_GET(dev) +
			     ((spi->dfs==4) ? DW_SPI_DR_REVERSED : DW_SPI_REG_DR));
	uintptr_t src_addr = (uintptr_t)tx_bufs->buffers[0].buf;
	size_t len_bytes= tx_bufs->buffers[0].len;
	sys_cache_data_flush_range((void *)aligned_start, aligned_size);

	ret = build_tx_lli_chain(spi, blk, &blk_cnt, src_addr, dr_addr, len_bytes);
	if (ret) {
		LOG_ERR("build_tx_lli_chain failed: %d (len=%u, dfs=%u)",
			      ret, (unsigned)len_bytes, spi->dfs);
	goto end_xfer;
	}

	struct dma_config dma_cfg_tx;
	/* Config DMA Config */
	memset(&dma_cfg_tx, 0, sizeof(dma_cfg_tx));
	dma_cfg_tx.dma_slot            = info->dma_handshake_tx;
	dma_cfg_tx.channel_direction   = MEMORY_TO_PERIPHERAL;
	dma_cfg_tx.complete_callback_en= 0;
	dma_cfg_tx.channel_priority    = 0;
	dma_cfg_tx.source_data_size    = spi->dfs;
	dma_cfg_tx.dest_data_size      = spi->dfs;
	dma_cfg_tx.source_burst_length = 1;
	dma_cfg_tx.dest_burst_length   = 1;
	dma_cfg_tx.block_count         = blk_cnt;
	dma_cfg_tx.head_block          = &blk[0];
	dma_cfg_tx.user_data           = (void *)dev;
	dma_cfg_tx.dma_callback        = spi_dw_dma_tx_callback;

	k_sem_reset(&spi->dma_tx_sem);

	/* Config DMA controller */
	ret = dma_config(info->dev_dma_tx, info->dma_channel_tx, &dma_cfg_tx);
	if (ret < 0) {
		LOG_ERR("dma_config tx failed %d", ret);
		goto end_xfer;
	}

	/* Start DMA */
	ret = dma_start(info->dev_dma_tx, info->dma_channel_tx);
	if (ret < 0) {
		LOG_ERR("dma_start tx failed %d", ret);
		goto end_xfer;
	}

	/* Open SPI DMA */
	write_dmatdlr(dev, 0);
	write_dmacr(dev, DW_SPI_TDMAE_BIT);    /* Enable TX DMA */

	if (!spi_dw_is_peripheral(spi)) {
		/* if cs is not defined as gpio, use hw cs */
		if (spi_cs_is_gpio(config)) {
			spi_context_cs_control(&spi->ctx, true);
			write_ser(dev, BIT(config->peripheral));
		} else {
			write_ser(dev, BIT(config->peripheral));
		}
	}
	/* Wait DMA finish */
	ret = k_sem_take(&spi->dma_tx_sem, K_MSEC(SPI_DW_DMA_WAIT_TIMEOUT_MS));
	if (ret < 0) {
		dma_stop(info->dev_dma_tx, info->dma_channel_tx);
		LOG_ERR("DMA TX timeout");
		ret = -ETIMEDOUT;
	} else {
		ret = 0;
	}
	if ((spi->dma_status < 0) && (ret == 0)) {
		ret = spi->dma_status;
	}

	write_dmacr(dev, 0);
	write_imr(dev, DW_SPI_IMR_MASK);
	clear_interrupts(dev);
	clear_bit_ssienr(dev);
end_xfer:
	if (!spi_dw_is_peripheral(spi)) {
		/* if cs is not defined as gpio, use hw cs */
		if (spi_cs_is_gpio(config)) {
			spi_context_cs_control(&spi->ctx, false);
			write_ser(dev, 0);
		} else {
			write_ser(dev, 0);
		}
	}
	spi_context_complete(&spi->ctx, dev, 0);

out:
	spi_context_release(&spi->ctx, ret);

#ifdef CONFIG_PM_DEVICE
	pm_device_busy_clear(dev);
#endif

	return ret;
}

static void spi_dw_wait_wip_and_wren(const struct device *dev,
			   const struct spi_config *config,
			   struct spi_nor_op_info *op_info);

/*
 * Split one user buffer into at most three pieces:
 *   head: bytes before the first cache line, copied through a bounce buffer
 *   mid:  whole cache lines, DMA uses the user buffer directly
 *   tail: bytes after the last cache line, copied through the same bounce buffer
 * head and tail are each shorter than one cache line.
 */
static void spi_dw_cacheline_split(uintptr_t start, size_t len,
				    size_t *head, size_t *mid, size_t *tail)
{
	size_t line = SPI_DW_ALIGN_SIZE;
	size_t off = start & (line - 1U);

	*head = 0U;
	if (off != 0U) {
		*head = MIN(line - off, len);
	}
	*tail = (len - *head) & (line - 1U);
	*mid = len - *head - *tail;
}

static int transceive_read_cacheline(const struct device *dev,
		      const struct spi_config *config,
		      struct spi_nor_op_info *op_info,
		      const struct spi_buf_set *tx_bufs,
		      const struct spi_buf_set *rx_bufs,
		      bool asynchronous,
		      spi_callback_t cb,
		      void *userdata, uint32_t opcode, uint32_t addr)
{
	struct spi_dw_data *spi = dev->data;
	uint8_t *user = rx_bufs->buffers[0].buf;
	size_t len = rx_bufs->buffers[0].len;
	size_t head;
	size_t mid;
	size_t tail;
	uint8_t *bounce;
	uint8_t *cur = user;
	uint32_t cur_addr = addr;
	int ret = 0;

	spi_dw_cacheline_split((uintptr_t)user, len, &head, &mid, &tail);
	if (head == 0U && tail == 0U) {
		return transceive_read(dev, config, op_info, tx_bufs, rx_bufs,
					asynchronous, cb, userdata, opcode, addr);
	}

	k_mutex_lock(&spi->bounce_lock, K_FOREVER);
	bounce = spi->bounce;

	if (head != 0U) {
		struct spi_buf b = { .buf = bounce, .len = head };
		struct spi_buf_set set = { .buffers = &b, .count = 1 };

		ret = transceive_read(dev, config, op_info, NULL, &set,
				       false, NULL, NULL, opcode, cur_addr);
		if (ret) {
			goto out;
		}
		memcpy(cur, bounce, head);
		cur += head;
		cur_addr += head;
	}

	if (mid != 0U) {
		struct spi_buf b = { .buf = cur, .len = mid };
		struct spi_buf_set set = { .buffers = &b, .count = 1 };

		ret = transceive_read(dev, config, op_info, NULL, &set,
				       false, NULL, NULL, opcode, cur_addr);
		if (ret) {
			goto out;
		}
		cur += mid;
		cur_addr += mid;
	}

	if (tail != 0U) {
		struct spi_buf b = { .buf = bounce, .len = tail };
		struct spi_buf_set set = { .buffers = &b, .count = 1 };

		ret = transceive_read(dev, config, op_info, NULL, &set,
				       false, NULL, NULL, opcode, cur_addr);
		if (ret) {
			goto out;
		}
		memcpy(cur, bounce, tail);
	}

out:
	k_mutex_unlock(&spi->bounce_lock);
	return ret;
}

static int transceive_write_cacheline(const struct device *dev,
		      const struct spi_config *config,
		      struct spi_nor_op_info *op_info,
		      const struct spi_buf_set *tx_bufs,
		      const struct spi_buf_set *rx_bufs,
		      bool asynchronous,
		      spi_callback_t cb,
		      void *userdata, uint32_t opcode, uint32_t addr)
{
	struct spi_dw_data *spi = dev->data;
	uint8_t *user = tx_bufs->buffers[0].buf;
	size_t len = tx_bufs->buffers[0].len;
	size_t head;
	size_t mid;
	size_t tail;
	uint8_t *bounce;
	uint8_t *cur = user;
	uint32_t cur_addr = addr;
	uint32_t saved_spi_ctrlr0 = 0U;
	bool started = false;
	int ret = 0;

	spi_dw_cacheline_split((uintptr_t)user, len, &head, &mid, &tail);
	if (head == 0U && tail == 0U) {
		return transceive_write(dev, config, tx_bufs, rx_bufs,
					 asynchronous, cb, userdata, opcode, addr);
	}

	bounce = spi->bounce;
	saved_spi_ctrlr0 = read_spi_ctrlr0(dev);

	if (head != 0U) {
		struct spi_buf b = { .buf = bounce, .len = head };
		struct spi_buf_set set = { .buffers = &b, .count = 1 };

		k_mutex_lock(&spi->bounce_lock, K_FOREVER);
		memcpy(bounce, cur, head);
		ret = transceive_write(dev, config, &set, NULL,
					false, NULL, NULL, opcode, cur_addr);
		k_mutex_unlock(&spi->bounce_lock);
		if (ret) {
			goto out;
		}
		cur += head;
		cur_addr += head;
		started = true;
	}

	if (mid != 0U) {
		struct spi_buf b = { .buf = cur, .len = mid };
		struct spi_buf_set set = { .buffers = &b, .count = 1 };

		if (started) {
			spi_dw_wait_wip_and_wren(dev, config, op_info);
			write_spi_ctrlr0(dev, saved_spi_ctrlr0);
		}
		ret = transceive_write(dev, config, &set, NULL,
					false, NULL, NULL, opcode, cur_addr);
		if (ret) {
			goto out;
		}
		cur += mid;
		cur_addr += mid;
		started = true;
	}

	if (tail != 0U) {
		struct spi_buf b = { .buf = bounce, .len = tail };
		struct spi_buf_set set = { .buffers = &b, .count = 1 };

		if (started) {
			spi_dw_wait_wip_and_wren(dev, config, op_info);
			write_spi_ctrlr0(dev, saved_spi_ctrlr0);
		}
		k_mutex_lock(&spi->bounce_lock, K_FOREVER);
		memcpy(bounce, cur, tail);
		ret = transceive_write(dev, config, &set, NULL,
					false, NULL, NULL, opcode, cur_addr);
		k_mutex_unlock(&spi->bounce_lock);
		if (ret) {
			goto out;
		}
	}

out:
	return ret;
}

static int spi_dw_transceive(const struct device *dev,
			     const struct spi_config *config,
			     const struct spi_buf_set *tx_bufs,
			     const struct spi_buf_set *rx_bufs)
{
	LOG_DBG("%p, %p, %p", dev, tx_bufs, rx_bufs);

	return transceive(dev, config, tx_bufs, rx_bufs, false, NULL, NULL);
}

#ifdef CONFIG_SPI_ASYNC
static int spi_dw_transceive_async(const struct device *dev,
				   const struct spi_config *config,
				   const struct spi_buf_set *tx_bufs,
				   const struct spi_buf_set *rx_bufs,
				   spi_callback_t cb,
				   void *userdata)
{
	LOG_DBG("%p, %p, %p, %p, %p", dev, tx_bufs, rx_bufs, cb, userdata);

	return transceive(dev, config, tx_bufs, rx_bufs, true, cb, userdata);
}
#endif /* CONFIG_SPI_ASYNC */

static int spi_dw_release(const struct device *dev,
			  const struct spi_config *config)
{
	struct spi_dw_data *spi = dev->data;

	if (!spi_context_configured(&spi->ctx, config)) {
		return -EINVAL;
	}

	spi_context_unlock_unconditionally(&spi->ctx);

	return 0;
}

void spi_dw_isr(const struct device *dev)
{
	uint32_t int_status;
	int error;

	int_status = read_isr(dev);

	LOG_DBG("SPI %p int_status 0x%x - (tx: %d, rx: %d)", dev, int_status,
		read_txflr(dev), read_rxflr(dev));

	if (int_status & DW_SPI_ISR_ERRORS_MASK) {
		DEV_ERR(dev, "Hardware Error Detected! ISR=0x%x. (Possible DMA Overflow/Underflow)", int_status);
		error = -EIO;
		goto out;
	}

	error = 0;

	if (int_status & DW_SPI_ISR_RXFIS) {
		pull_data(dev);
	}

	if (int_status & DW_SPI_ISR_TXEIS) {
		push_data(dev);
	}

out:
	clear_interrupts(dev);
	completed(dev, error);
}

static void spi_dw_spi_ctrlr0_config(const struct device *dev,
			   struct spi_nor_op_info *op_info,
			   uint8_t trans_type,
			   uint8_t wait_cycles)
{
	uint32_t spi_ctrlr0 = 0;

	spi_ctrlr0 |= DW_SPI_SPI_CTRLR0_TRANS_TYPE(trans_type);
	spi_ctrlr0 |= DW_SPI_SPI_CTRLR0_INST_L_8BIT;

	if ((op_info->mode==JESD216_MODE_144)||(op_info->mode==JESD216_MODE_122)||((op_info->mode==JESD216_MODE_444)&&(op_info->addr_len!=0))) {
		spi_ctrlr0 |= DW_SPI_SPI_CTRLR0_ADDR_L((op_info->addr_len+1));
	}else {
		spi_ctrlr0 |= DW_SPI_SPI_CTRLR0_ADDR_L(op_info->addr_len);
	}

	spi_ctrlr0 |= DW_SPI_SPI_CTRLR0_WAIT_CYCLES(wait_cycles);

	write_spi_ctrlr0(dev, spi_ctrlr0);
}

static int spi_dw_transceive_chunked(const struct device *dev,
				   const struct spi_config *config,
				   struct spi_nor_op_info *op_info,
				   const struct spi_buf_set *rx_bufs,
				   uint32_t opcode,
				   uint32_t flash_addr)
{
	const struct spi_dw_config *info = dev->config;
	uint32_t dfs_bytes  = SPI_WS_TO_DFS(SPI_WORD_SIZE_GET(config->operation));
	/* The LLI limit only applies to the maximum Block Words when DFS = 32 is enabled. */
	size_t lli_limit_bytes = (size_t)SPI_DMA_LLI_BLOCK_WORDS * dfs_bytes;

	size_t total_len = rx_bufs->buffers[0].len;

	/*Only channels 0 and 1 have lli*/
	if ((dfs_bytes == 4) && (info->dma_channel_rx >= 2) && (total_len > lli_limit_bytes)) {
		uint32_t rem = total_len;
		uint32_t cur_flash_addr = flash_addr;
		uint8_t *cur_buf_ptr = (uint8_t *)rx_bufs->buffers[0].buf;

		while (rem > 0) {
			uint32_t chunk = MIN(rem, lli_limit_bytes);
			struct spi_buf tmp_b = { .buf = cur_buf_ptr, .len = chunk };
			struct spi_buf_set tmp_s = { .buffers = &tmp_b, .count = 1 };

			/* Modify data_len to ensure NDF */
			struct spi_nor_op_info tmp_op = *op_info;
			tmp_op.data_len = chunk;

			int ret = transceive_read_cacheline(dev, config, &tmp_op, NULL, &tmp_s,
						false, NULL, NULL, opcode, cur_flash_addr);
			if (ret) return ret;

			rem -= chunk;
			cur_flash_addr += chunk;
			cur_buf_ptr += chunk;
		}
		return 0;
	}

	return transceive_read_cacheline(dev, config, op_info, NULL, rx_bufs,
				false, NULL, NULL, opcode, flash_addr);
}
static int spi_dw_read_multi_addr_align(const struct device *dev,
			   const struct spi_config *config,
			   const struct spi_dw_config *info,
			   struct spi_nor_op_info *op_info,
			   const struct spi_buf_set *set_main,
			   const struct spi_buf_set *set_front,
			   const struct spi_buf_set *set_behind,
			   uint32_t dr_addr,
			   uint32_t dr_addr_after,
			   uint32_t spi_lines)
{
	struct spi_config config_copy = *config;
	/* Set QUAD/DUAL lines (preserve other flags) */
	config_copy.operation &= ~SPI_LINES_MASK;
	config_copy.operation |= spi_lines;
	config_copy.operation &= ~SPI_WORD_SIZE_MASK;
	uint32_t dfs_bit = (op_info->data_len < info->fifo_depth) ? 8U : 32U;
	config_copy.operation |= (dfs_bit << SPI_WORD_SIZE_SHIFT);
	const struct spi_config *config_copy_const = &config_copy;

	if ((op_info->data_len > info->fifo_depth) && (op_info->data_len % DFS_4 != 0)) {

		// transceive_read(dev, config_copy_const, op_info,NULL, set_front,
		// 		false, NULL, NULL, op_info->opcode, dr_addr);
		int ret = spi_dw_transceive_chunked(dev, config_copy_const, op_info, set_front,op_info->opcode, dr_addr);
		if (ret) return ret;
		struct spi_config config_copy_after = *config_copy_const;
		config_copy_after.operation &= ~SPI_WORD_SIZE_MASK;
		config_copy_after.operation |= (8U << SPI_WORD_SIZE_SHIFT);
		const struct spi_config *config_copy_const_after = &config_copy_after;
		return transceive_read_cacheline(dev, config_copy_const_after,op_info, NULL, set_behind,
				false, NULL, NULL, op_info->opcode, dr_addr_after);
	}else{
		return spi_dw_transceive_chunked(dev, config_copy_const, op_info, set_main,
					op_info->opcode, dr_addr);
		// return transceive_read(dev, config_copy_const, op_info, NULL, set_main,
		// 		false, NULL, NULL, op_info->opcode, dr_addr);
	}

}

static int spi_dw_read_split_4align(const struct device *dev,
			   const struct spi_config *config,
			   struct spi_nor_op_info *op_info,
			   uint32_t opcode, uint32_t flash_addr,
			   void *dst0, size_t len0,uint32_t spi_lines)
{
	struct spi_config config_dfs4 = *config;
	config_dfs4.operation &= ~SPI_LINES_MASK;
	config_dfs4.operation |=  spi_lines;
	config_dfs4.operation &= ~SPI_WORD_SIZE_MASK;
	config_dfs4.operation |= (32U << SPI_WORD_SIZE_SHIFT);

	struct spi_config config_dfs1 = config_dfs4;
	config_dfs1.operation &= ~SPI_WORD_SIZE_MASK;
	config_dfs1.operation |= (8U  << SPI_WORD_SIZE_SHIFT);

	if (len0 == 0)
		return 0;

	uint8_t *dst = (uint8_t *)dst0;
	size_t len = len0;
	int ret = 0;

	size_t head = ((uintptr_t)dst) % 4;

	if (head) {
		head = MIN(4 - head, len);
		struct spi_buf b = { .buf = dst, .len = head };
		struct spi_buf_set r = { .buffers = &b, .count = 1 };
		ret = transceive_read_cacheline(dev, &config_dfs1, op_info, NULL, &r, false, NULL, NULL, opcode, flash_addr);

		if (ret) return ret;

		dst += head;
		flash_addr += head;
		len -= head;
	}

	size_t mid = len & ~0x3U;

	if (mid > 0) {
		struct spi_buf b = { .buf = dst, .len = mid };
		struct spi_buf_set r = { .buffers = &b, .count = 1 };
		ret = spi_dw_transceive_chunked(dev, &config_dfs4, op_info, &r, opcode, flash_addr);
		// ret = transceive_read(dev, &config_dfs4, op_info, NULL, &r, false, NULL, NULL, opcode, flash_addr);

		if (ret) return ret;

		dst += mid;
		flash_addr += mid;
		len -= mid;
	}

	if (len > 0) {
		struct spi_buf b = { .buf = dst, .len = len };
		struct spi_buf_set r = { .buffers = &b, .count = 1 };
		ret = transceive_read_cacheline(dev, &config_dfs1, op_info, NULL, &r, false, NULL, NULL, opcode, flash_addr);

		if (ret) return ret;
	}

	return 0;
}

static int spi_dw_read_multi_mode_any_addr(const struct device *dev,
			   const struct spi_config *config,
			   const struct spi_dw_config *info,
			   struct spi_nor_op_info *op_info,
			   const struct spi_buf_set *set_main,
			   const struct spi_buf_set *set_front,
			   const struct spi_buf_set *set_behind,
			   uint32_t dr_addr,
			   uint32_t dr_addr_after,
			   uint8_t trans_type,
			   uint8_t wait_cycles,
			   uint32_t spi_lines)
{
	spi_dw_spi_ctrlr0_config(dev, op_info, trans_type, wait_cycles);

	if (!((uintptr_t)op_info->buf % 4)) {
		return spi_dw_read_multi_addr_align(dev, config, info, op_info,
						set_main, set_front, set_behind,
						dr_addr, dr_addr_after, spi_lines);
	} else {
		return spi_dw_read_split_4align(dev, config, op_info, op_info->opcode,
						dr_addr, op_info->buf,
						op_info->data_len, spi_lines);
	}
}

static void spi_dw_wip_only(const struct device *dev,
			   const struct spi_config *config,
			   struct spi_nor_op_info *op_info)
{
	struct spi_config cfg_single = *config;
	cfg_single.operation &= ~SPI_LINES_MASK;
	cfg_single.operation |= SPI_LINES_SINGLE;
	cfg_single.operation &= ~SPI_WORD_SIZE_MASK;
	cfg_single.operation |= (8U << SPI_WORD_SIZE_SHIFT);

	const struct spi_driver_api *api =
		(const struct spi_driver_api *)dev->api;

	while (1) {
		uint8_t reg = 0;
		struct spi_nor_op_info op_info_rdsr =
		SPI_NOR_OP_INFO(((op_info->mode==JESD216_MODE_444)?JESD216_MODE_444:JESD216_MODE_111), SPI_NOR_CMD_RDSR,
				0, 0, 0, &reg, sizeof(reg), SPI_NOR_DATA_DIRECT_IN);

		int ret_rdsr = api->spi_nor_op->transceive(dev, &cfg_single, &op_info_rdsr);
		if (ret_rdsr == 0) {
			if (!(reg & SPI_NOR_WIP_BIT)) {
				break;
			}
		} else {
			LOG_ERR("Failed to read status register (RDSR), ret=%d", ret_rdsr);
			return;
		}
	}
}

static void spi_dw_wait_wip_and_wren(const struct device *dev,
			   const struct spi_config *config,
			   struct spi_nor_op_info *op_info)
{
	spi_dw_wip_only(dev,config,op_info);
	struct spi_config cfg_single = *config;
	cfg_single.operation &= ~SPI_LINES_MASK;
	cfg_single.operation |= SPI_LINES_SINGLE;
	cfg_single.operation &= ~SPI_WORD_SIZE_MASK;
	cfg_single.operation |= (8U << SPI_WORD_SIZE_SHIFT);
	const struct spi_driver_api *api =
		(const struct spi_driver_api *)dev->api;

	struct spi_nor_op_info op_info_wren =
		SPI_NOR_OP_INFO(((op_info->mode==JESD216_MODE_444)?JESD216_MODE_444:JESD216_MODE_111), SPI_NOR_CMD_WREN,
				0, 0, 0, NULL, 0, SPI_NOR_DATA_DIRECT_OUT);

	int ret_wren = api->spi_nor_op->transceive(dev, &cfg_single, &op_info_wren);
	if (ret_wren) {
		LOG_ERR("Failed to read status register (WREN), ret=%d", ret_wren);
		return;
	}
	spi_dw_wip_only(dev,config,op_info);
}

static int spi_dw_write_small_bytes_transceive(const struct device *dev,const struct spi_config*config,
			struct spi_nor_op_info *op_info,const struct spi_buf_set *tx_bufs,uint32_t dr_addr)
{
	const uint8_t *buf = tx_bufs->buffers[0].buf;
	size_t len = tx_bufs->buffers[0].len;
	/* Send only 1 byte each time */
	struct spi_buf txb;
	struct spi_buf_set one_set = {
		.buffers = &txb,
		.count   = 1,
	};

	for (size_t i = 0; i < len; i++) {
		txb.buf = (void *)&buf[i];
		txb.len = 1;
		/* Send 1 byte using transceive_write, with address increment */
		int ret = transceive_write_cacheline(dev,config, op_info, &one_set,NULL,false,NULL,NULL,op_info->opcode,dr_addr + i);
		if (ret < 0) {
			return ret;
		}
		if (i == len - 1) {
			spi_dw_wip_only(dev, config, op_info);
		}else {
			spi_dw_wait_wip_and_wren(dev, config, op_info);
		}
	}

	return 0;
}

static int spi_dw_write_split_4align(const struct device *dev,
			   const struct spi_config *config,
			   struct spi_nor_op_info *op_info,
			   uint32_t opcode, uint32_t addr,
			   const void *src0, size_t len0,
			   uint8_t trans_type,uint32_t spi_lines)
{
	struct spi_config config_dfs4 = *config;
	config_dfs4.operation &= ~SPI_LINES_MASK;
	config_dfs4.operation |=  spi_lines;
	config_dfs4.operation &= ~SPI_WORD_SIZE_MASK;
	config_dfs4.operation |= (32U << SPI_WORD_SIZE_SHIFT);

	struct spi_config config_dfs1 = config_dfs4;
	config_dfs1.operation &= ~SPI_WORD_SIZE_MASK;
	config_dfs1.operation |= (8U  << SPI_WORD_SIZE_SHIFT);


	if (len0 == 0)
		return 0;

	const uint8_t *src = (const uint8_t *)src0;
	size_t len = len0;
	int ret = 0;

	size_t head = ((uintptr_t)src) % 4;
	if (head) {
		head = MIN(4 - head, len);
		struct spi_buf b = { .buf = (void *)src, .len = head };
		struct spi_buf_set t = { .buffers = &b, .count = 1 };
		ret = spi_dw_write_small_bytes_transceive(dev,&config_dfs1,op_info,&t,addr);
		if (ret) return ret;

		src += head;
		addr += head;
		len -= head;
	}

	size_t mid = len & ~0x3U;
	if (mid > 0) {
		struct spi_buf b = { .buf = (void *)src, .len = mid };
		struct spi_buf_set t = { .buffers = &b, .count = 1 };
		spi_dw_wait_wip_and_wren(dev, config,op_info);
		spi_dw_spi_ctrlr0_write_config(dev,op_info,trans_type);
		ret = transceive_write_cacheline(dev, &config_dfs4, op_info, &t, NULL,
						 false, NULL, NULL, opcode, addr);
		if (ret) return ret;

		src += mid;
		addr += mid;
		len -= mid;
	}

	if (len > 0) {
		struct spi_buf b = { .buf = (void *)src, .len = len };
		struct spi_buf_set t = { .buffers = &b, .count = 1 };
		spi_dw_wait_wip_and_wren(dev, config,op_info);
		spi_dw_spi_ctrlr0_write_config(dev,op_info,trans_type);
		ret = spi_dw_write_small_bytes_transceive(dev,&config_dfs1,op_info,&t,addr);
		if (ret) return ret;
	}

	return 0;
}

static int spi_dw_write_multi_addr_align(const struct device *dev,
			   const struct spi_config *config,
			   const struct spi_dw_config *info,
			   struct spi_nor_op_info *op_info,
			   const struct spi_buf_set *set_main,
			   const struct spi_buf_set *set_front,
			   const struct spi_buf_set *set_behind,
			   uint32_t dr_addr,
			   uint32_t dr_addr_after,
			   uint8_t trans_type,
			   uint32_t spi_lines)
{
	struct spi_config config_copy = *config;
	config_copy.operation &= ~SPI_LINES_MASK;
	config_copy.operation |= spi_lines;
	config_copy.operation &= ~SPI_WORD_SIZE_MASK;
	uint32_t dfs_bit = (op_info->data_len < info->fifo_depth) ? 8U : 32U;
	config_copy.operation |= (dfs_bit << SPI_WORD_SIZE_SHIFT);
	const struct spi_config *config_copy_const = &config_copy;

	if ((op_info->data_len > info->fifo_depth) && (op_info->data_len % DFS_4 != 0)) {
		int ret;

		ret = transceive_write_cacheline(dev, config_copy_const, op_info, set_front, NULL, false,
				NULL, NULL, op_info->opcode, dr_addr);
		if (ret) {
			return ret;
		}

		spi_dw_wait_wip_and_wren(dev, config,op_info);

		struct spi_config config_copy_after = *config_copy_const;
		config_copy_after.operation &= ~SPI_WORD_SIZE_MASK;
		config_copy_after.operation |= (8U << SPI_WORD_SIZE_SHIFT);
		const struct spi_config *config_copy_const_after = &config_copy_after;
		spi_dw_spi_ctrlr0_write_config(dev,op_info,trans_type);
		return spi_dw_write_small_bytes_transceive(dev,config_copy_const_after,op_info,set_behind,dr_addr_after);
	}else if (op_info->data_len < info->fifo_depth) {
		 return spi_dw_write_small_bytes_transceive(dev,config_copy_const,op_info,set_main,dr_addr);
	} else {
		return transceive_write_cacheline(dev, config_copy_const, op_info, set_main, NULL,
				false, NULL, NULL, op_info->opcode, dr_addr);
	}


}
static int spi_dw_write_multi_mode_any_addr(const struct device *dev,
			   const struct spi_config *config,
			   const struct spi_dw_config *info,
			   struct spi_nor_op_info *op_info,
			   const struct spi_buf_set *set_main,
			   const struct spi_buf_set *set_front,
			   const struct spi_buf_set *set_behind,
			   uint32_t dr_addr,
			   uint32_t dr_addr_after,
			   uint8_t trans_type,
			   uint32_t spi_lines)
{
	spi_dw_spi_ctrlr0_write_config(dev,op_info,trans_type);

	if (!((uintptr_t)op_info->buf % 4)) {
		return spi_dw_write_multi_addr_align(dev, config, info, op_info,
						set_main, set_front, set_behind,
						dr_addr, dr_addr_after,trans_type,spi_lines);
	} else {
		return spi_dw_write_split_4align(dev, config,op_info,op_info->opcode,
						dr_addr, op_info->buf,
						op_info->data_len,trans_type,spi_lines);
	}
}

#define SPI_NOR_DUMMY_CYCLE_MAX 5
static int spi_dw_nor_transceive(const struct device *dev,
						const struct spi_config *config,
						struct spi_nor_op_info *op_info)
{
	const struct spi_dw_config *info = dev->config;
	bool is_addressed = (op_info->addr_len > 0);
	bool is_write = (SPI_NOR_DATA_DIRECT_OUT == op_info->data_direct);
	uint8_t buf[5 + SPI_NOR_DUMMY_CYCLE_MAX] = { 0 };
	uint32_t dr_addr_dual_quad=0;
	uint32_t dr_addr_dual_quad_after=0;
	struct spi_buf spi_buf[2] = {
		{
			.buf = buf,
			.len = 1,
		},
		{
			.buf = op_info->buf,
			.len = op_info->data_len,
		}
	};
	struct spi_buf spi_buf_dual_quad[1] = {
		{
			.buf = op_info->buf,
			.len = op_info->data_len,
		},

	};
	struct spi_buf spi_buf_dual_quad_front[1] = {
		{
			.buf = op_info->buf,
			.len = (op_info->data_len / DFS_4) * DFS_4,
		},

	};
	struct spi_buf spi_buf_dual_quad_behind[1] = {
		{
			.buf = (uint8_t*)op_info->buf + (op_info->data_len / DFS_4) * DFS_4,
			.len =  op_info->data_len % DFS_4,
		},

	};
	buf[0] = op_info->opcode;
	if (is_addressed) {
		bool access_24bit = (3 == op_info->addr_len);
		bool access_32bit = (4 == op_info->addr_len);
		bool use_32bit = (access_32bit || (!access_24bit));
		union {
			uint32_t u32;
			uint8_t u8[4];
		} addr32 = {
			.u32 = sys_cpu_to_be32(op_info->addr),
		};

		if (use_32bit) {
			memcpy(&buf[1], &addr32.u8[0], 4);
			dr_addr_dual_quad =buf[1]<<24|buf[2]<<16|buf[3]<<8|buf[4];
			dr_addr_dual_quad_after=dr_addr_dual_quad+( (op_info->data_len / DFS_4) * DFS_4);
			spi_buf[0].len += 4;
		} else {
			memcpy(&buf[1], &addr32.u8[1], 3);
			dr_addr_dual_quad =buf[1]<<16|buf[2]<<8|buf[3];
			dr_addr_dual_quad_after=dr_addr_dual_quad+( (op_info->data_len / DFS_4) * DFS_4);
			spi_buf[0].len += 3;
		}

		spi_buf[0].len +=
			(op_info->dummy_cycle / (8 / JESD216_GET_ADDR_BUSWIDTH(op_info->mode)));
	};

	const struct spi_buf_set tx_set = {
		.buffers = spi_buf,
		.count = (op_info->data_len != 0) ? 2 : 1,
	};
	const struct spi_buf_set rx_set = {
		.buffers = spi_buf,
		.count = 2,
	};
	const struct spi_buf_set set_dual_quad = {
		.buffers = spi_buf_dual_quad,
		.count = 1,
	};
	const struct spi_buf_set set_dual_quad_front = {
		.buffers = spi_buf_dual_quad_front,
		.count = 1,
	};
	const struct spi_buf_set set_dual_quad_behind = {
		.buffers = spi_buf_dual_quad_behind,
		.count = 1,
	};

	if (is_write) {
		if(op_info->mode == JESD216_MODE_144){
			return spi_dw_write_multi_mode_any_addr(dev, config, info, op_info,&set_dual_quad, &set_dual_quad_front, &set_dual_quad_behind,
				dr_addr_dual_quad, dr_addr_dual_quad_after,Single_And_Specific_Mode, SPI_LINES_QUAD);/*1:Instruction in Standard，Address in QUAD*/
		}else if (op_info->mode == JESD216_MODE_114) {
			return spi_dw_write_multi_mode_any_addr(dev, config, info, op_info,&set_dual_quad, &set_dual_quad_front, &set_dual_quad_behind,
				dr_addr_dual_quad, dr_addr_dual_quad_after,Both_Single_Mode, SPI_LINES_QUAD);/*0:Instruction in Standard，Address in Standard*/
		}else if (op_info->mode == JESD216_MODE_444) {
			if (op_info->data_len == 0) {//NO data(opcode only and opcode_addr)
				return transceive_write_opcode_addr(dev,config,op_info,false,NULL,NULL);
			}
			else {
				return spi_dw_write_multi_mode_any_addr(dev, config, info, op_info,&set_dual_quad, &set_dual_quad_front, &set_dual_quad_behind,
				dr_addr_dual_quad, dr_addr_dual_quad_after,Both_Specific_Mode, SPI_LINES_QUAD);/*2:Instruction in QUAD，Address in QUAD*/
			}
		}else{
			return transceive(dev, config, &tx_set, NULL, false, NULL, NULL);
		}

	}

	switch (op_info->mode) {
		case JESD216_MODE_144:
			return spi_dw_read_multi_mode_any_addr(dev, config, info, op_info,&set_dual_quad, &set_dual_quad_front, &set_dual_quad_behind,
				dr_addr_dual_quad, dr_addr_dual_quad_after,Single_And_Specific_Mode, (op_info->dummy_cycle-2), SPI_LINES_QUAD);
			/* 1: Instruction in Standard, Address in QUAD */
		case JESD216_MODE_114:
			return spi_dw_read_multi_mode_any_addr(dev, config, info, op_info,&set_dual_quad, &set_dual_quad_front, &set_dual_quad_behind,
				dr_addr_dual_quad, dr_addr_dual_quad_after,Both_Single_Mode, op_info->dummy_cycle, SPI_LINES_QUAD);
			/* 0: Standard, Standard */
		case JESD216_MODE_122:
			return spi_dw_read_multi_mode_any_addr(dev, config, info, op_info,&set_dual_quad, &set_dual_quad_front, &set_dual_quad_behind,
				dr_addr_dual_quad, dr_addr_dual_quad_after,Single_And_Specific_Mode, (op_info->dummy_cycle-4), SPI_LINES_DUAL);
			/* 1: Instruction in Standard, Address in DUAL */
		case JESD216_MODE_112:
			return spi_dw_read_multi_mode_any_addr(dev, config, info, op_info,&set_dual_quad, &set_dual_quad_front, &set_dual_quad_behind,
				dr_addr_dual_quad, dr_addr_dual_quad_after,Both_Single_Mode, op_info->dummy_cycle, SPI_LINES_DUAL);
			/* 0: Standard, Standard */
		case JESD216_MODE_444:
			if (op_info->addr_len==0) {
				return spi_dw_read_multi_mode_any_addr(dev, config, info, op_info,&set_dual_quad, &set_dual_quad_front, &set_dual_quad_behind,
				dr_addr_dual_quad, dr_addr_dual_quad_after,Both_Specific_Mode, 0, SPI_LINES_QUAD);
			}else {
				return spi_dw_read_multi_mode_any_addr(dev, config, info, op_info,&set_dual_quad, &set_dual_quad_front, &set_dual_quad_behind,
			 dr_addr_dual_quad, dr_addr_dual_quad_after,Both_Specific_Mode, op_info->dummy_cycle-2, SPI_LINES_QUAD);
			}
			/* 2: Quad, Quad */
		default:
			break;
		}
	return transceive(dev, config, &tx_set, &rx_set, false, NULL, NULL);;
}

static int spi_dw_nor_read_init(const struct device *dev,
						const struct spi_config *config,
						struct spi_nor_op_info *op_info)
{
	LOG_DBG("mode %08x, cmd: %x, dummy: %d, frequency: %d",
		op_info->mode, op_info->opcode, op_info->dummy_cycle,
		config->frequency);

	spi_timing_calibration(dev, config, op_info);

	return 0;
}

static int spi_dw_nor_write_init(const struct device *dev,
						const struct spi_config *config,
						struct spi_nor_op_info *op_info)
{
	int ret = 0;

	LOG_DBG("mode %08x, cmd: %x, dummy: %d, frequency: %d",
		op_info->mode, op_info->opcode, op_info->dummy_cycle,
		config->frequency);

	return ret;
}

static const struct spi_nor_ops spi_dw_nor_ops = {
	.transceive = spi_dw_nor_transceive,
	.read_init = spi_dw_nor_read_init,
	.write_init = spi_dw_nor_write_init,
};

static DEVICE_API(spi, dw_spi_api) = {
	.transceive = spi_dw_transceive,
#ifdef CONFIG_SPI_ASYNC
	.transceive_async = spi_dw_transceive_async,
#endif /* CONFIG_SPI_ASYNC */
#ifdef CONFIG_SPI_RTIO
	.iodev_submit = spi_rtio_iodev_default_submit,
#endif
	.release = spi_dw_release,
	.spi_nor_op = &spi_dw_nor_ops,
};

int spi_dw_init(const struct device *dev)
{
	int err;
	const struct spi_dw_config *info = dev->config;
	struct spi_dw_data *spi = dev->data;
    __maybe_unused int ret;

#if defined(CONFIG_CLOCK_CONTROL)
    if (info->ccfg.cctl_dev) {
        const struct device *clk_dev = info->ccfg.cctl_dev;
        if (!device_is_ready(clk_dev)) {
            LOG_DBG("%s device not ready", clk_dev->name);
            return -ENODEV;
        }
        clock_control_off(clk_dev, (clock_control_subsys_t)&info->ccfg);
    }
#endif

#if defined(CONFIG_RESET)
    if (info->reset.dev != NULL) {
        if (!device_is_ready(info->reset.dev)) {
            LOG_ERR("Reset controller device is not ready");
            return -ENODEV;
        }

        ret = reset_line_toggle(info->reset.dev, info->reset.id);
        if (ret != 0) {
            LOG_ERR("toggle reset line failed");
            return ret;
        }
    }
#endif

#if defined(CONFIG_CLOCK_CONTROL)
    if (info->ccfg.cctl_dev) {
        const struct device *clk_dev = info->ccfg.cctl_dev;
        clock_control_on(clk_dev, (clock_control_subsys_t)&info->ccfg);
    }
#endif

#if defined(CONFIG_PINCTRL)
    ret = pinctrl_apply_state(info->pcfg, PINCTRL_STATE_DEFAULT);
    if (ret < 0) {
        LOG_DBG("%s: Could not configure pins", dev->name);
    }
#endif

	DEVICE_MMIO_MAP(dev, K_MEM_CACHE_NONE);

	/* Masking interrupt and making sure controller is disabled */
	write_imr(dev, DW_SPI_IMR_MASK);
	clear_bit_ssienr(dev);

	k_sem_init(&spi->dma_rx_sem, 0, 1);
	k_sem_init(&spi->dma_tx_sem, 0, 1);
	k_mutex_init(&spi->bounce_lock);

	/*
	 * The initializer leaves slots without a child node at 0, which reads as
	 * a valid delay; mark every slot uncalibrated.
	 */
	memset(info->timing_calibration_delay_arr, TIMING_CALIBRATION_INVALID,
	       info->timing_calibration_delay_arr_size *
	       sizeof(info->timing_calibration_delay_arr[0]));


	LOG_DBG("Designware SPI driver initialized on device: %p", dev);

	err = spi_context_cs_configure_all(&spi->ctx);
	if (err < 0) {
		return err;
	}

	spi_context_unlock_unconditionally(&spi->ctx);

	info->config_func();

	return 0;
}

#define TIMING_CALIBRATION_INV_(node)  [DT_REG_ADDR(node)] = TIMING_CALIBRATION_INVALID

#define SPI_CFG_IRQS_SINGLE_ERR_LINE(inst)					\
		IRQ_CONNECT(DT_INST_IRQ_BY_NAME(inst, rx_avail, irq),		\
			    DT_INST_IRQ_BY_NAME(inst, rx_avail, priority),	\
			    spi_dw_isr, DEVICE_DT_INST_GET(inst),		\
			    0);							\
		IRQ_CONNECT(DT_INST_IRQ_BY_NAME(inst, tx_req, irq),		\
			    DT_INST_IRQ_BY_NAME(inst, tx_req, priority),	\
			    spi_dw_isr, DEVICE_DT_INST_GET(inst),		\
			    0);							\
		IRQ_CONNECT(DT_INST_IRQ_BY_NAME(inst, err_int, irq),		\
			    DT_INST_IRQ_BY_NAME(inst, err_int, priority),	\
			    spi_dw_isr, DEVICE_DT_INST_GET(inst),		\
			    0);							\
		irq_enable(DT_INST_IRQ_BY_NAME(inst, rx_avail, irq));		\
		irq_enable(DT_INST_IRQ_BY_NAME(inst, tx_req, irq));		\
		irq_enable(DT_INST_IRQ_BY_NAME(inst, err_int, irq));

#define SPI_CFG_IRQS_MULTIPLE_ERR_LINES(inst)					\
		IRQ_CONNECT(DT_INST_IRQ_BY_NAME(inst, rx_avail, irq),		\
			    DT_INST_IRQ_BY_NAME(inst, rx_avail, priority),	\
			    spi_dw_isr, DEVICE_DT_INST_GET(inst),		\
			    0);							\
		IRQ_CONNECT(DT_INST_IRQ_BY_NAME(inst, tx_req, irq),		\
			    DT_INST_IRQ_BY_NAME(inst, tx_req, priority),	\
			    spi_dw_isr, DEVICE_DT_INST_GET(inst),		\
			    0);							\
		IRQ_CONNECT(DT_INST_IRQ_BY_NAME(inst, txo_err, irq),		\
			    DT_INST_IRQ_BY_NAME(inst, txo_err, priority),	\
			    spi_dw_isr, DEVICE_DT_INST_GET(inst),		\
			    0);							\
		IRQ_CONNECT(DT_INST_IRQ_BY_NAME(inst, rxo_err, irq),		\
			    DT_INST_IRQ_BY_NAME(inst, rxo_err, priority),	\
			    spi_dw_isr, DEVICE_DT_INST_GET(inst),		\
			    0);							\
		IRQ_CONNECT(DT_INST_IRQ_BY_NAME(inst, rxu_err, irq),		\
			    DT_INST_IRQ_BY_NAME(inst, rxu_err, priority),	\
			    spi_dw_isr, DEVICE_DT_INST_GET(inst),		\
			    0);							\
		IRQ_CONNECT(DT_INST_IRQ_BY_NAME(inst, mst_err, irq),		\
			    DT_INST_IRQ_BY_NAME(inst, mst_err, priority),	\
			    spi_dw_isr, DEVICE_DT_INST_GET(inst),		\
			    0);							\
		irq_enable(DT_INST_IRQ_BY_NAME(inst, rx_avail, irq));		\
		irq_enable(DT_INST_IRQ_BY_NAME(inst, tx_req, irq));		\
		irq_enable(DT_INST_IRQ_BY_NAME(inst, txo_err, irq));		\
		irq_enable(DT_INST_IRQ_BY_NAME(inst, rxo_err, irq));		\
		irq_enable(DT_INST_IRQ_BY_NAME(inst, rxu_err, irq));		\
		irq_enable(DT_INST_IRQ_BY_NAME(inst, mst_err, irq));

#define SPI_DW_IRQ_HANDLER(inst)                                   \
void spi_dw_irq_config_##inst(void)                                \
{                                                                  \
COND_CODE_1(IS_EQ(DT_NUM_IRQS(DT_DRV_INST(inst)), 1),              \
	(IRQ_CONNECT(DT_INST_IRQN(inst),                           \
		DT_INST_IRQ(inst, priority),                       \
		spi_dw_isr, DEVICE_DT_INST_GET(inst),              \
		0);                                                \
	irq_enable(DT_INST_IRQN(inst));),                          \
	(COND_CODE_1(IS_EQ(DT_NUM_IRQS(DT_DRV_INST(inst)), 3),     \
		(SPI_CFG_IRQS_SINGLE_ERR_LINE(inst)),		   \
		(SPI_CFG_IRQS_MULTIPLE_ERR_LINES(inst)))))	   \
}

#define SPI_DW_INIT(inst)                                                                   \
	IF_ENABLED(CONFIG_PINCTRL, (PINCTRL_DT_INST_DEFINE(inst);))                         \
	SPI_DW_IRQ_HANDLER(inst);                                                           \
	uint8_t timing_calibration_delay_arr_##inst[] = {                                   \
		DT_INST_FOREACH_CHILD_STATUS_OKAY_SEP(inst, TIMING_CALIBRATION_INV_, (,))   \
	};                                                                                  \
	static struct spi_dw_data spi_dw_data_##inst = {                                    \
		SPI_CONTEXT_INIT_LOCK(spi_dw_data_##inst, ctx),                             \
		SPI_CONTEXT_INIT_SYNC(spi_dw_data_##inst, ctx),                             \
		SPI_CONTEXT_CS_GPIOS_INITIALIZE(DT_DRV_INST(inst), ctx)                     \
	};                                                                                  \
	static const struct spi_dw_config spi_dw_config_##inst = {                          \
		DEVICE_MMIO_ROM_INIT(DT_DRV_INST(inst)),                                    \
		.clock_frequency = COND_CODE_1(                                             \
			DT_NODE_HAS_PROP(DT_INST_PHANDLE(inst, clocks), clock_frequency),   \
			(DT_INST_PROP_BY_PHANDLE(inst, clocks, clock_frequency)),           \
			(DT_INST_PROP(inst, clock_frequency))),                             \
		.config_func = spi_dw_irq_config_##inst,                                    \
		.serial_target = DT_INST_PROP(inst, serial_target),                         \
		IF_ENABLED(DT_INST_NODE_HAS_PROP(inst, dmas),                            \
			(.dev_dma_rx = DEVICE_DT_GET(DT_INST_DMAS_CTLR_BY_NAME(inst, rx)),))    \
		IF_ENABLED(DT_INST_NODE_HAS_PROP(inst, dmas),                            \
			(.dma_channel_rx = DT_INST_DMAS_CELL_BY_NAME(inst, rx, channel),))           \
		IF_ENABLED(DT_INST_NODE_HAS_PROP(inst, dmas),                            \
			(.dma_handshake_rx = DT_INST_DMAS_CELL_BY_NAME(inst, rx, handshake),))       \
		IF_ENABLED(DT_INST_NODE_HAS_PROP(inst, dmas),                            \
			(.dev_dma_tx = DEVICE_DT_GET(DT_INST_DMAS_CTLR_BY_NAME(inst, tx)),))       \
		IF_ENABLED(DT_INST_NODE_HAS_PROP(inst, dmas),                            \
			(.dma_channel_tx = DT_INST_DMAS_CELL_BY_NAME(inst, tx, channel),))       \
		IF_ENABLED(DT_INST_NODE_HAS_PROP(inst, dmas),                            \
			(.dma_handshake_tx = DT_INST_DMAS_CELL_BY_NAME(inst, tx, handshake),))       \
		.fifo_depth = DT_INST_PROP(inst, fifo_depth),                               \
		.max_xfer_size = DT_INST_PROP(inst, max_xfer_size),                         \
		.timing_calibration_delay_arr = timing_calibration_delay_arr_##inst,                                \
		.timing_calibration_delay_arr_size = ARRAY_SIZE(timing_calibration_delay_arr_##inst), \
		.timing_calibration_clock_frequency = DT_INST_PROP_OR(inst, timing_calibration_clock_frequency, 10000000), \
		.timing_calibration_disabled = DT_INST_PROP_OR(inst, timing_calibration_disabled, false),           \
		COND_CODE_1(DT_INST_PROP(inst, aux_reg),                                    \
			(.read_func = aux_reg_read,                                         \
			.write_func = aux_reg_write,                                        \
			.set_bit_func = aux_reg_set_bit,                                    \
			.clear_bit_func = aux_reg_clear_bit,                                \
			.test_bit_func = aux_reg_test_bit,),                                \
			(.read_func = reg_read,                                             \
			.write_func = reg_write,                                            \
			.set_bit_func = reg_set_bit,                                        \
			.clear_bit_func = reg_clear_bit,                                    \
			.test_bit_func = reg_test_bit,))                                    \
		IF_ENABLED(CONFIG_PINCTRL, (.pcfg = PINCTRL_DT_INST_DEV_CONFIG_GET(inst), ))                 \
		IF_ENABLED(DT_HAS_CLOCKS(inst), (.ccfg = LS_DT_CLK_CFG_ITEM(inst), ))                       \
		IF_ENABLED(DT_INST_NODE_HAS_PROP(inst, resets), (.reset = RESET_DT_SPEC_INST_GET(inst), ))  \
	};                                                                                  \
	SPI_DEVICE_DT_INST_DEFINE(inst,                                                         \
		spi_dw_init,                                                                \
		NULL,                                                                       \
		&spi_dw_data_##inst,                                                        \
		&spi_dw_config_##inst,                                                      \
		POST_KERNEL,                                                                \
		CONFIG_SPI_INIT_PRIORITY,                                                   \
		&dw_spi_api);

DT_INST_FOREACH_STATUS_OKAY(SPI_DW_INIT)
