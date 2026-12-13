/*
 * Copyright The Zephyr Project Contributors
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Linkedsemi DWC PCIe endpoint controller driver.
 *
 * The controller is configured with eight physical functions.  Each function
 * owns a 64 KiB window in the DBI address space; the actual PCIe
 * configuration space occupies the first 4 KiB of that window.
 */

#include <errno.h>
#include <stdint.h>

#include <zephyr/device.h>
#include <zephyr/drivers/pcie/endpoint/pcie_ep_dwc.h>
#include <zephyr/drivers/pcie/endpoint/pcie_ep_func.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/sys/util.h>

#include "pcie_ep_dwc_priv.h"

LOG_MODULE_REGISTER(dwc_pcie_ep, CONFIG_PCIE_EP_LOG_LEVEL);

#define DT_DRV_COMPAT linkedsemi_dwc_pcie_ep

#define DWC_PCIE_EP_INBOUND_WORDS DIV_ROUND_UP(DWC_PCIE_EP_MAX_INBOUND_REGIONS, 32U)

#define DWC_PCIE_EP_BAR_FLAGS_MASK                                                                 \
	(PCIE_EP_FUNC_BAR_IO | PCIE_EP_FUNC_BAR_MEM_64BIT | PCIE_EP_FUNC_BAR_MEM_PREFETCH)

struct dwc_pcie_ep_region {
	uint64_t local_base;
	uint64_t size;
	uint8_t function;
	bool in_use;
};

struct dwc_pcie_ep_config {
	mm_reg_t dbi;
	uint32_t outbound_base;
	uint32_t outbound_size;
	uint32_t min_region_size;
	uint8_t num_functions;
};

struct dwc_pcie_ep_bar {
	uint8_t atu;
	uint32_t flags;
	uint64_t size;
};

struct dwc_pcie_ep_rom {
	uint8_t atu;
	uint32_t size;
};

struct dwc_pcie_ep_data {
	struct k_mutex lock;
	struct dwc_pcie_ep_region regions[DWC_PCIE_EP_MAX_OUTBOUND_REGIONS];
	uint32_t inbound_used[DWC_PCIE_EP_INBOUND_WORDS];
	struct dwc_pcie_ep_bar bars[DWC_PCIE_EP_MAX_FUNCTIONS][PCIE_EP_FUNC_NUM_BARS];
	struct dwc_pcie_ep_rom rom[DWC_PCIE_EP_MAX_FUNCTIONS];
	uint8_t msgd_atu;
};

static int dwc_find_outbound_extent(const struct dwc_pcie_ep_config *cfg,
				    const struct dwc_pcie_ep_data *data, uint32_t request_pages,
				    uint64_t *local_base, uint32_t *map_pages)
{
	uint64_t window_end = (uint64_t)cfg->outbound_base + cfg->outbound_size;
	uint64_t cursor = cfg->outbound_base;
	uint64_t best_base = 0U;
	uint32_t best_pages = 0U;

	while (cursor < window_end) {
		const struct dwc_pcie_ep_region *next_region = NULL;
		uint64_t next = window_end;
		uint32_t gap_pages;

		for (uint8_t idx = 0U; idx < DWC_PCIE_EP_MAX_OUTBOUND_REGIONS; idx++) {
			const struct dwc_pcie_ep_region *region = &data->regions[idx];

			if (!region->in_use || region->local_base < cursor) {
				continue;
			}

			if (region->local_base < next) {
				next = region->local_base;
				next_region = region;
			}
		}

		gap_pages = (uint32_t)((next - cursor) / cfg->min_region_size);
		if (gap_pages >= request_pages) {
			*local_base = cursor;
			*map_pages = request_pages;
			return 0;
		}

		if (gap_pages > best_pages) {
			best_pages = gap_pages;
			best_base = cursor;
		}

		if (next_region == NULL) {
			break;
		}

		cursor = next_region->local_base + next_region->size;
	}

	if (best_pages == 0U) {
		return -ENOMEM;
	}

	*local_base = best_base;
	*map_pages = best_pages;

	return 0;
}

static bool dwc_inbound_window_used(const struct dwc_pcie_ep_data *data, uint32_t window)
{
	return (data->inbound_used[window / 32U] & BIT(window % 32U)) != 0U;
}

static int dwc_alloc_inbound_window(struct dwc_pcie_ep_data *data)
{
	for (uint32_t window = 0U; window < DWC_PCIE_EP_MAX_INBOUND_REGIONS; window++) {
		if (!dwc_inbound_window_used(data, window)) {
			data->inbound_used[window / 32U] |= BIT(window % 32U);
			return (int)window;
		}
	}

	return -EBUSY;
}

static void dwc_free_inbound_window(struct dwc_pcie_ep_data *data, uint32_t window)
{
	data->inbound_used[window / 32U] &= ~BIT(window % 32U);
}

static void dwc_dbi_ro_wr_enable(const struct dwc_pcie_ep_config *cfg)
{
	uint32_t misc = sys_read32(cfg->dbi + DWC_PCIE_EP_MISC_CONTROL_1_OFF);

	sys_write32(misc | DWC_PCIE_EP_DBI_RO_WR_EN, cfg->dbi + DWC_PCIE_EP_MISC_CONTROL_1_OFF);
}

static void dwc_dbi_ro_wr_disable(const struct dwc_pcie_ep_config *cfg)
{
	uint32_t misc = sys_read32(cfg->dbi + DWC_PCIE_EP_MISC_CONTROL_1_OFF);

	sys_write32(misc & ~DWC_PCIE_EP_DBI_RO_WR_EN, cfg->dbi + DWC_PCIE_EP_MISC_CONTROL_1_OFF);
}

static int dwc_conf_read(const struct device *dev, uint8_t function, uint32_t offset,
			 uint32_t *data)
{
	const struct dwc_pcie_ep_config *cfg = dev->config;

	if (function >= cfg->num_functions || offset >= DWC_PCIE_EP_CONF_SIZE ||
	    (offset & 0x3U) != 0U) {
		return -EINVAL;
	}

	*data = sys_read32(cfg->dbi + ((uint32_t)function * DWC_PCIE_EP_PF_STRIDE) + offset);

	return 0;
}

static int dwc_conf_write(const struct device *dev, uint8_t function, uint32_t offset,
			  uint32_t data)
{
	const struct dwc_pcie_ep_config *cfg = dev->config;
	struct dwc_pcie_ep_data *ctx = dev->data;
	uint32_t misc;

	if (function >= cfg->num_functions || offset >= DWC_PCIE_EP_CONF_SIZE ||
	    (offset & 0x3U) != 0U) {
		return -EINVAL;
	}

	k_mutex_lock(&ctx->lock, K_FOREVER);

	misc = sys_read32(cfg->dbi + DWC_PCIE_EP_MISC_CONTROL_1_OFF);
	sys_write32(misc | DWC_PCIE_EP_DBI_RO_WR_EN, cfg->dbi + DWC_PCIE_EP_MISC_CONTROL_1_OFF);

	sys_write32(data, cfg->dbi + ((uint32_t)function * DWC_PCIE_EP_PF_STRIDE) + offset);

	sys_write32(misc, cfg->dbi + DWC_PCIE_EP_MISC_CONTROL_1_OFF);

	k_mutex_unlock(&ctx->lock);

	return 0;
}

static int dwc_alloc_outbound_region(const struct dwc_pcie_ep_config *cfg,
				     const struct dwc_pcie_ep_data *ctx, uint64_t local_addr,
				     uint64_t size, uint32_t *region)
{
	int free_region = -1;

	for (uint32_t idx = 0U; idx < DWC_PCIE_EP_MAX_OUTBOUND_REGIONS; idx++) {
		const struct dwc_pcie_ep_region *used = &ctx->regions[idx];

		if (used->in_use) {
			if (local_addr < used->local_base + used->size &&
			    used->local_base < local_addr + size) {
				return -EADDRINUSE;
			}

			continue;
		}

		if (free_region < 0 && (sys_read32(cfg->dbi + DWC_PCIE_EP_IATU_OUT_CTRL2(idx)) &
					DWC_PCIE_EP_IATU_REGION_EN) == 0U) {
			free_region = (int)idx;
		}
	}

	if (free_region < 0) {
		return -EBUSY;
	}

	*region = (uint32_t)free_region;

	return 0;
}

static void dwc_program_outbound_atu(const struct dwc_pcie_ep_config *cfg,
				     struct dwc_pcie_ep_data *ctx, uint8_t function,
				     enum pcie_ep_dwc_atu_type type, uint8_t code, uint32_t region,
				     uint64_t local_addr, uint64_t pcie_addr, uint64_t size)
{
	uint64_t limit = local_addr + size - 1U;
	uint32_t ctrl2 = DWC_PCIE_EP_IATU_REGION_EN;

	sys_write32(0U, cfg->dbi + DWC_PCIE_EP_IATU_OUT_CTRL2(region));
	sys_write32((uint32_t)local_addr, cfg->dbi + DWC_PCIE_EP_IATU_OUT_LWR_BASE(region));
	sys_write32((uint32_t)(local_addr >> 32), cfg->dbi + DWC_PCIE_EP_IATU_OUT_UP_BASE(region));
	sys_write32((uint32_t)limit, cfg->dbi + DWC_PCIE_EP_IATU_OUT_LIMIT(region));
	sys_write32((uint32_t)pcie_addr, cfg->dbi + DWC_PCIE_EP_IATU_OUT_LWR_TARGET(region));
	sys_write32((uint32_t)(pcie_addr >> 32), cfg->dbi + DWC_PCIE_EP_IATU_OUT_UP_TARGET(region));
	sys_write32((uint32_t)(limit >> 32), cfg->dbi + DWC_PCIE_EP_IATU_OUT_UP_LIMIT(region));
	sys_write32((uint32_t)type | ((uint32_t)function << DWC_PCIE_EP_IATU_FUNC_NUM_SHIFT),
		    cfg->dbi + DWC_PCIE_EP_IATU_OUT_CTRL1(region));

	if (type == PCIE_EP_DWC_ATU_TYPE_MSG) {
		ctrl2 |= DWC_PCIE_EP_IATU_HEADER_SUBSTITUTE_EN | code;
	} else {
		ctrl2 |= DWC_PCIE_EP_IATU_DMA_BYPASS;
	}

	sys_write32(ctrl2, cfg->dbi + DWC_PCIE_EP_IATU_OUT_CTRL2(region));

	ctx->regions[region].local_base = local_addr;
	ctx->regions[region].size = size;
	ctx->regions[region].function = function;
	ctx->regions[region].in_use = true;
}

static int dwc_set_outbound_atu_locked(const struct dwc_pcie_ep_config *cfg,
				       struct dwc_pcie_ep_data *ctx, uint8_t function,
				       enum pcie_ep_dwc_atu_type type, uint8_t code,
				       uint64_t local_addr, uint64_t pcie_addr, uint64_t size)
{
	uint32_t region;
	int ret;

	ret = dwc_alloc_outbound_region(cfg, ctx, local_addr, size, &region);
	if (ret != 0) {
		return ret;
	}

	dwc_program_outbound_atu(cfg, ctx, function, type, code, region, local_addr, pcie_addr,
				 size);

	return 0;
}

static int dwc_map_addr(const struct device *dev, uint8_t function, uint64_t pcie_addr,
			uint64_t *mapped_addr, uint32_t size)
{
	const struct dwc_pcie_ep_config *cfg = dev->config;
	struct dwc_pcie_ep_data *ctx = dev->data;
	uint64_t pcie_start;
	uint64_t local_base = 0U;
	uint64_t map_size;
	uint64_t mapped_size;
	uint32_t offset;
	uint32_t request_pages;
	uint32_t map_pages = 0U;
	uint32_t max_pages;
	int ret;

	if (function >= cfg->num_functions || size == 0U) {
		return -EINVAL;
	}

	if (cfg->outbound_size < cfg->min_region_size) {
		return -ENOTSUP;
	}

	if (pcie_addr > (UINT64_MAX - size)) {
		return -EINVAL;
	}

	pcie_start = pcie_addr & ~((uint64_t)cfg->min_region_size - 1U);
	offset = (uint32_t)(pcie_addr - pcie_start);

	max_pages = cfg->outbound_size / cfg->min_region_size;
	request_pages = (uint32_t)DIV_ROUND_UP((uint64_t)size + offset, cfg->min_region_size);
	request_pages = MIN(request_pages, max_pages);

	if (request_pages == 0U) {
		return -ENOMEM;
	}

	k_mutex_lock(&ctx->lock, K_FOREVER);

	if (dwc_find_outbound_extent(cfg, ctx, request_pages, &local_base, &map_pages) != 0) {
		k_mutex_unlock(&ctx->lock);
		return -ENOMEM;
	}

	map_size = (uint64_t)map_pages * cfg->min_region_size;
	ret = dwc_set_outbound_atu_locked(cfg, ctx, function, PCIE_EP_DWC_ATU_TYPE_MEM, 0U,
					  local_base, pcie_start, map_size);

	k_mutex_unlock(&ctx->lock);

	if (ret != 0) {
		return ret;
	}

	mapped_size = MIN((uint64_t)size, map_size - offset);
	*mapped_addr = local_base + offset;

	LOG_DBG("function %u mapped host 0x%llx to local 0x%llx (%u bytes)", function, pcie_addr,
		*mapped_addr, (uint32_t)mapped_size);

	return (int)mapped_size;
}

static void dwc_unmap_addr(const struct device *dev, uint8_t function, uint64_t mapped_addr)
{
	const struct dwc_pcie_ep_config *cfg = dev->config;
	struct dwc_pcie_ep_data *ctx = dev->data;
	bool found = false;

	if (function >= cfg->num_functions) {
		return;
	}

	k_mutex_lock(&ctx->lock, K_FOREVER);

	for (uint8_t idx = 0U; idx < DWC_PCIE_EP_MAX_OUTBOUND_REGIONS; idx++) {
		struct dwc_pcie_ep_region *region = &ctx->regions[idx];

		if (!region->in_use || region->function != function ||
		    mapped_addr < region->local_base ||
		    mapped_addr >= region->local_base + region->size) {
			continue;
		}

		sys_write32(0U, cfg->dbi + DWC_PCIE_EP_IATU_OUT_CTRL2(idx));
		region->in_use = false;
		found = true;
		break;
	}

	k_mutex_unlock(&ctx->lock);

	if (!found) {
		LOG_WRN("no mapping for 0x%llx", mapped_addr);
	}
}

static uint32_t dwc_log2(uint64_t value)
{
	uint32_t log = 0U;

	while (value > 1U) {
		value >>= 1;
		log++;
	}

	return log;
}

static int dwc_rebar_cap(uint64_t size, uint32_t *cap)
{
	uint32_t log;

	if (size < 0x100000ULL || size > (128ULL << 40)) {
		return -EINVAL;
	}

	log = dwc_log2(size);
	*cap = BIT(log - DWC_PCIE_EP_REBAR_SIZE_SHIFT + DWC_PCIE_EP_REBAR_CAP_SHIFT);

	return 0;
}

static int dwc_find_rebar(const struct device *dev, uint8_t function, uint8_t bar, uint32_t *offset)
{
	uint32_t pos = DWC_PCIE_EP_EXT_CAP_START;
	uint32_t header;
	uint32_t next;
	int ret;

	while (pos + 0x10U <= DWC_PCIE_EP_CONF_SIZE) {
		ret = dwc_conf_read(dev, function, pos, &header);
		if (ret != 0) {
			return ret;
		}

		if ((header & 0xFFFFU) == DWC_PCIE_EP_EXT_CAP_ID_REBAR) {
			uint32_t ctrl;
			uint32_t nbars;

			ret = dwc_conf_read(dev, function, pos + DWC_PCIE_EP_REBAR_CTRL, &ctrl);
			if (ret != 0) {
				return ret;
			}

			nbars = (ctrl & DWC_PCIE_EP_REBAR_NBAR_MASK) >>
				DWC_PCIE_EP_REBAR_NBAR_SHIFT;
			for (uint32_t idx = 0U; idx < nbars; idx++) {
				uint32_t entry = pos + (idx * DWC_PCIE_EP_REBAR_CTRL);

				ret = dwc_conf_read(dev, function, entry + DWC_PCIE_EP_REBAR_CTRL,
						    &ctrl);
				if (ret != 0) {
					return ret;
				}

				if ((ctrl & DWC_PCIE_EP_REBAR_BAR_IDX_MASK) == bar) {
					*offset = entry;
					return 0;
				}
			}
		}

		next = DWC_PCIE_EP_EXT_CAP_NEXT(header);
		if (next <= pos) {
			break;
		}

		pos = next;
	}

	return -ENOENT;
}

static int dwc_set_bar(const struct device *dev, uint8_t function, uint8_t bar, uint64_t phys_addr,
		       uint64_t size, uint32_t flags)
{
	const struct dwc_pcie_ep_config *cfg = dev->config;
	struct dwc_pcie_ep_data *ctx = dev->data;
	struct dwc_pcie_ep_bar *bar_state;
	mm_reg_t dbi2;
	uint32_t conf_bar;
	uint32_t func_offset;
	uint32_t type;
	uint32_t window;
	int ret;

	if (function >= cfg->num_functions || bar >= PCIE_EP_FUNC_NUM_BARS || size == 0U ||
	    (size & (size - 1U)) != 0U) {
		return -EINVAL;
	}

	if ((flags & ~DWC_PCIE_EP_BAR_FLAGS_MASK) != 0U ||
	    ((flags & PCIE_EP_FUNC_BAR_IO) != 0U && (flags & PCIE_EP_FUNC_BAR_MEM_64BIT) != 0U) ||
	    ((flags & PCIE_EP_FUNC_BAR_MEM_64BIT) != 0U && (bar & 1U) != 0U)) {
		return -EINVAL;
	}

	if ((phys_addr & (size - 1U)) != 0U ||
	    (phys_addr & ((uint64_t)cfg->min_region_size - 1U)) != 0U) {
		return -EINVAL;
	}

	bar_state = &ctx->bars[function][bar];
	func_offset = (uint32_t)function * DWC_PCIE_EP_PF_STRIDE;
	conf_bar = DWC_PCIE_EP_CONF_BAR0 + (4U * bar);
	dbi2 = cfg->dbi + DWC_PCIE_EP_DBI2_OFFSET + func_offset;

	k_mutex_lock(&ctx->lock, K_FOREVER);

	if (bar_state->atu != 0U) {
		if (bar_state->size != size || bar_state->flags != flags) {
			k_mutex_unlock(&ctx->lock);
			return -EINVAL;
		}

		window = bar_state->atu - 1U;
	} else {
		uint32_t rebar_offset = 0U;
		uint32_t rebar_cap = 0U;
		bool resizable = false;

		ret = dwc_find_rebar(dev, function, bar, &rebar_offset);
		if (ret == 0) {
			ret = dwc_rebar_cap(size, &rebar_cap);
			if (ret != 0) {
				k_mutex_unlock(&ctx->lock);
				return ret;
			}

			resizable = true;
		} else if (ret != -ENOENT) {
			k_mutex_unlock(&ctx->lock);
			return ret;
		}

		ret = dwc_alloc_inbound_window(ctx);
		if (ret < 0) {
			k_mutex_unlock(&ctx->lock);
			return ret;
		}

		window = (uint32_t)ret;

		dwc_dbi_ro_wr_enable(cfg);
		sys_write32(resizable ? BIT(0) : (uint32_t)(size - 1U), dbi2 + conf_bar);
		sys_write32(flags, cfg->dbi + func_offset + conf_bar);

		if ((flags & PCIE_EP_FUNC_BAR_MEM_64BIT) != 0U) {
			sys_write32(resizable ? 0U : (uint32_t)((size - 1U) >> 32),
				    dbi2 + conf_bar + 4U);
			sys_write32(0U, cfg->dbi + func_offset + conf_bar + 4U);
		}

		if (resizable) {
			uint32_t ctrl;

			ctrl = sys_read32(cfg->dbi + func_offset + rebar_offset +
					  DWC_PCIE_EP_REBAR_CTRL);
			sys_write32(ctrl & ~DWC_PCIE_EP_REBAR_CTRL_UPPER_MASK,
				    cfg->dbi + func_offset + rebar_offset + DWC_PCIE_EP_REBAR_CTRL);
			sys_write32(rebar_cap,
				    cfg->dbi + func_offset + rebar_offset + DWC_PCIE_EP_REBAR_CAP);
		}

		dwc_dbi_ro_wr_disable(cfg);

		bar_state->size = size;
		bar_state->flags = flags;
	}

	sys_write32(0U, cfg->dbi + DWC_PCIE_EP_IATU_IN_CTRL2(window));
	sys_write32((uint32_t)phys_addr, cfg->dbi + DWC_PCIE_EP_IATU_IN_LWR_TARGET(window));
	sys_write32((uint32_t)(phys_addr >> 32), cfg->dbi + DWC_PCIE_EP_IATU_IN_UP_TARGET(window));

	type = ((flags & PCIE_EP_FUNC_BAR_IO) != 0U) ? DWC_PCIE_EP_IATU_TYPE_IO
						     : DWC_PCIE_EP_IATU_TYPE_MEM;
	sys_write32(type | ((uint32_t)function << DWC_PCIE_EP_IATU_FUNC_NUM_SHIFT),
		    cfg->dbi + DWC_PCIE_EP_IATU_IN_CTRL1(window));
	sys_write32(DWC_PCIE_EP_IATU_REGION_EN | DWC_PCIE_EP_IATU_FUNC_NUM_MATCH_EN |
			    DWC_PCIE_EP_IATU_BAR_MODE_EN |
			    ((uint32_t)bar << DWC_PCIE_EP_IATU_BAR_NUM_SHIFT),
		    cfg->dbi + DWC_PCIE_EP_IATU_IN_CTRL2(window));

	bar_state->atu = window + 1U;

	k_mutex_unlock(&ctx->lock);

	return 0;
}

static int dwc_clear_bar(const struct device *dev, uint8_t function, uint8_t bar)
{
	const struct dwc_pcie_ep_config *cfg = dev->config;
	struct dwc_pcie_ep_data *ctx = dev->data;
	struct dwc_pcie_ep_bar *bar_state;
	uint32_t conf_bar;
	uint32_t func_offset;
	uint32_t window;

	if (function >= cfg->num_functions || bar >= PCIE_EP_FUNC_NUM_BARS) {
		return -EINVAL;
	}

	bar_state = &ctx->bars[function][bar];
	func_offset = (uint32_t)function * DWC_PCIE_EP_PF_STRIDE;
	conf_bar = DWC_PCIE_EP_CONF_BAR0 + (4U * bar);

	k_mutex_lock(&ctx->lock, K_FOREVER);

	if (bar_state->atu == 0U) {
		k_mutex_unlock(&ctx->lock);
		return 0;
	}

	window = bar_state->atu - 1U;
	sys_write32(0U, cfg->dbi + DWC_PCIE_EP_IATU_IN_CTRL2(window));
	dwc_free_inbound_window(ctx, window);

	dwc_dbi_ro_wr_enable(cfg);
	sys_write32(0U, cfg->dbi + DWC_PCIE_EP_DBI2_OFFSET + func_offset + conf_bar);
	sys_write32(0U, cfg->dbi + func_offset + conf_bar);

	if ((bar_state->flags & PCIE_EP_FUNC_BAR_MEM_64BIT) != 0U) {
		sys_write32(0U, cfg->dbi + DWC_PCIE_EP_DBI2_OFFSET + func_offset + conf_bar + 4U);
		sys_write32(0U, cfg->dbi + func_offset + conf_bar + 4U);
	}

	dwc_dbi_ro_wr_disable(cfg);

	bar_state->atu = 0U;
	bar_state->flags = 0U;
	bar_state->size = 0U;

	k_mutex_unlock(&ctx->lock);

	return 0;
}

static int dwc_set_rom_bar(const struct device *dev, uint8_t function, uint64_t phys_addr,
			   uint32_t size)
{
	const struct dwc_pcie_ep_config *cfg = dev->config;
	struct dwc_pcie_ep_data *ctx = dev->data;
	struct dwc_pcie_ep_rom *rom_state;
	mm_reg_t dbi2;
	uint32_t func_offset;
	uint32_t window;
	int ret;

	if (function >= cfg->num_functions || size == 0U || (size & (size - 1U)) != 0U) {
		return -EINVAL;
	}

	if ((phys_addr & (size - 1U)) != 0U ||
	    (phys_addr & ((uint64_t)cfg->min_region_size - 1U)) != 0U) {
		return -EINVAL;
	}

	func_offset = (uint32_t)function * DWC_PCIE_EP_PF_STRIDE;
	dbi2 = cfg->dbi + DWC_PCIE_EP_DBI2_OFFSET + func_offset;
	rom_state = &ctx->rom[function];

	k_mutex_lock(&ctx->lock, K_FOREVER);

	if (rom_state->atu != 0U) {
		if (rom_state->size != size) {
			k_mutex_unlock(&ctx->lock);
			return -EINVAL;
		}

		window = rom_state->atu - 1U;
	} else {
		ret = dwc_alloc_inbound_window(ctx);
		if (ret < 0) {
			k_mutex_unlock(&ctx->lock);
			return ret;
		}

		window = (uint32_t)ret;

		dwc_dbi_ro_wr_enable(cfg);
		sys_write32(size - 1U, dbi2 + DWC_PCIE_EP_CONF_ROM_BAR);
		sys_write32(DWC_PCIE_EP_ROM_BAR_EN,
			    cfg->dbi + func_offset + DWC_PCIE_EP_CONF_ROM_BAR);
		dwc_dbi_ro_wr_disable(cfg);

		rom_state->size = size;
	}

	sys_write32(0U, cfg->dbi + DWC_PCIE_EP_IATU_IN_CTRL2(window));
	sys_write32((uint32_t)phys_addr, cfg->dbi + DWC_PCIE_EP_IATU_IN_LWR_TARGET(window));
	sys_write32((uint32_t)(phys_addr >> 32), cfg->dbi + DWC_PCIE_EP_IATU_IN_UP_TARGET(window));
	sys_write32(DWC_PCIE_EP_IATU_TYPE_MEM |
			    ((uint32_t)function << DWC_PCIE_EP_IATU_FUNC_NUM_SHIFT),
		    cfg->dbi + DWC_PCIE_EP_IATU_IN_CTRL1(window));
	sys_write32(DWC_PCIE_EP_IATU_REGION_EN | DWC_PCIE_EP_IATU_FUNC_NUM_MATCH_EN |
			    DWC_PCIE_EP_IATU_BAR_MODE_EN |
			    (DWC_PCIE_EP_IATU_ROM_BAR_NUM << DWC_PCIE_EP_IATU_BAR_NUM_SHIFT),
		    cfg->dbi + DWC_PCIE_EP_IATU_IN_CTRL2(window));

	rom_state->atu = window + 1U;

	k_mutex_unlock(&ctx->lock);

	return 0;
}

static int dwc_register_reset_cb(const struct device *dev, uint8_t function, enum pcie_reset reset,
				 pcie_ep_func_reset_callback_t cb, void *arg)
{
	const struct dwc_pcie_ep_config *cfg = dev->config;

	ARG_UNUSED(reset);
	ARG_UNUSED(cb);
	ARG_UNUSED(arg);

	if (function >= cfg->num_functions) {
		return -EINVAL;
	}

	/* CX_FLR_ENABLE is 0 in this controller configuration and the SoC
	 * integration does not route a PERST interrupt to the CPU.
	 */
	return -ENOTSUP;
}

static int dwc_pcie_ep_init(const struct device *dev)
{
	const struct dwc_pcie_ep_config *cfg = dev->config;
	struct dwc_pcie_ep_data *ctx = dev->data;
	uint32_t header;
	int ret;

	k_mutex_init(&ctx->lock);

	if (cfg->num_functions == 0U || cfg->num_functions > DWC_PCIE_EP_MAX_FUNCTIONS) {
		LOG_ERR("invalid number of functions: %u", cfg->num_functions);
		return -EINVAL;
	}

	if (cfg->min_region_size < DWC_PCIE_EP_ATU_REGION_SIZE_MIN ||
	    cfg->min_region_size > DWC_PCIE_EP_ATU_REGION_SIZE_MAX ||
	    !is_power_of_two(cfg->min_region_size)) {
		LOG_ERR("invalid iATU minimum region size: %u", cfg->min_region_size);
		return -EINVAL;
	}

	if (cfg->outbound_size != 0U) {
		if ((cfg->outbound_base & (cfg->min_region_size - 1U)) != 0U ||
		    (cfg->outbound_size & (cfg->min_region_size - 1U)) != 0U) {
			LOG_ERR("outbound window is not region aligned");
			return -EINVAL;
		}

		if ((uint64_t)cfg->outbound_base + cfg->outbound_size > (uint64_t)UINT32_MAX + 1U) {
			LOG_ERR("outbound window does not fit in 32 bits");
			return -EINVAL;
		}
	}

	if (cfg->num_functions > 1U) {
		ret = dwc_conf_read(dev, 0U, DWC_PCIE_EP_CONF_HEADER_TYPE, &header);
		if (ret != 0) {
			LOG_ERR("failed to read function 0 header type");
			return ret;
		}

		if ((header & DWC_PCIE_EP_CONF_HEADER_TYPE_MF) == 0U) {
			LOG_WRN("function 0 does not advertise multifunction");
			ret = dwc_conf_write(dev, 0U, DWC_PCIE_EP_CONF_HEADER_TYPE,
					     header | DWC_PCIE_EP_CONF_HEADER_TYPE_MF);
			if (ret != 0) {
				LOG_ERR("failed to set multifunction bit");
			}
		}
	}

	LOG_INF("DWC PCIe EP initialized with %u function(s)", cfg->num_functions);

	return 0;
}

/* clang-format off */
static DEVICE_API(pcie_ep_func, dwc_pcie_ep_api) = {
	.conf_read = dwc_conf_read,
	.conf_write = dwc_conf_write,
	.map_addr = dwc_map_addr,
	.unmap_addr = dwc_unmap_addr,
	.set_bar = dwc_set_bar,
	.clear_bar = dwc_clear_bar,
	.set_rom_bar = dwc_set_rom_bar,
	.register_reset_cb = dwc_register_reset_cb,
};
/* clang-format on */

int pcie_ep_dwc_set_outbound_atu(const struct device *dev, uint8_t function,
				 enum pcie_ep_dwc_atu_type type, uint8_t code, uint64_t local_addr,
				 uint64_t pcie_addr, uint64_t size)
{
	const struct dwc_pcie_ep_config *cfg;
	struct dwc_pcie_ep_data *ctx;
	int ret;

	if (dev == NULL || dev->api != &dwc_pcie_ep_api) {
		return -ENOTSUP;
	}

	cfg = dev->config;
	ctx = dev->data;

	if (function >= cfg->num_functions || size == 0U) {
		return -EINVAL;
	}

	switch (type) {
	case PCIE_EP_DWC_ATU_TYPE_MEM:
	case PCIE_EP_DWC_ATU_TYPE_IO:
	case PCIE_EP_DWC_ATU_TYPE_CFG0:
	case PCIE_EP_DWC_ATU_TYPE_CFG1:
	case PCIE_EP_DWC_ATU_TYPE_MSG:
		break;
	default:
		return -EINVAL;
	}

	if ((local_addr & ((uint64_t)cfg->min_region_size - 1U)) != 0U ||
	    (pcie_addr & ((uint64_t)cfg->min_region_size - 1U)) != 0U ||
	    (size & (cfg->min_region_size - 1U)) != 0U) {
		return -EINVAL;
	}

	if (local_addr > (UINT64_MAX - size + 1U) || pcie_addr > (UINT64_MAX - size + 1U)) {
		return -EINVAL;
	}

	k_mutex_lock(&ctx->lock, K_FOREVER);
	ret = dwc_set_outbound_atu_locked(cfg, ctx, function, type, code, local_addr, pcie_addr,
					  size);
	k_mutex_unlock(&ctx->lock);

	return ret;
}

static int dwc_set_msgd_inbound_atu_locked(const struct dwc_pcie_ep_config *cfg,
					   struct dwc_pcie_ep_data *ctx, uint64_t target_addr,
					   uint32_t cbuf_size, uint8_t cbuf_incr)
{
	uint64_t limit = target_addr + cbuf_size - 1U;
	uint32_t window;
	int ret;

	if (ctx->msgd_atu == 0U) {
		ret = dwc_alloc_inbound_window(ctx);
		if (ret < 0) {
			return ret;
		}

		window = (uint32_t)ret;
		ctx->msgd_atu = (uint8_t)(window + 1U);
	} else {
		window = ctx->msgd_atu - 1U;
	}

	sys_write32(0U, cfg->dbi + DWC_PCIE_EP_IATU_IN_CTRL2(window));
	sys_write32(0U, cfg->dbi + DWC_PCIE_EP_IATU_IN_LWR_BASE(window));
	sys_write32(0U, cfg->dbi + DWC_PCIE_EP_IATU_IN_UP_BASE(window));
	sys_write32((uint32_t)target_addr, cfg->dbi + DWC_PCIE_EP_IATU_IN_LWR_TARGET(window));
	sys_write32((uint32_t)(target_addr >> 32),
		    cfg->dbi + DWC_PCIE_EP_IATU_IN_UP_TARGET(window));
	sys_write32((uint32_t)(limit >> 32), cfg->dbi + DWC_PCIE_EP_IATU_IN_UP_LIMIT(window));
	sys_write32(((uint32_t)limit & ~DWC_PCIE_EP_IATU_CBUF_INCR_MASK) | cbuf_incr,
		    cfg->dbi + DWC_PCIE_EP_IATU_IN_LIMIT(window));
	sys_write32(PCIE_EP_DWC_ATU_TYPE_MSG, cfg->dbi + DWC_PCIE_EP_IATU_IN_CTRL1(window));
	sys_write32(DWC_PCIE_EP_IATU_REGION_EN | DWC_PCIE_EP_IATU_IN_FUZZY_TYPE_MATCH_EN |
			    DWC_PCIE_EP_IATU_IN_SINGLE_ADDR_LOC_TRANS_EN |
			    DWC_PCIE_EP_IATU_IN_MSG_TYPE_MATCH_EN,
		    cfg->dbi + DWC_PCIE_EP_IATU_IN_CTRL2(window));

	return 0;
}

int pcie_ep_dwc_set_msgd_inbound_atu(const struct device *dev, uint64_t target_addr,
				     uint32_t cbuf_size, enum pcie_ep_dwc_cbuf_incr cbuf_incr)
{
	const struct dwc_pcie_ep_config *cfg;
	struct dwc_pcie_ep_data *ctx;
	int ret;

	if (dev == NULL || dev->api != &dwc_pcie_ep_api) {
		return -ENOTSUP;
	}

	if (cbuf_size == 0U || target_addr > (UINT64_MAX - cbuf_size + 1U) ||
	    (uint32_t)cbuf_incr > DWC_PCIE_EP_CBUF_INCR_MAX) {
		return -EINVAL;
	}

	cfg = dev->config;
	ctx = dev->data;

	k_mutex_lock(&ctx->lock, K_FOREVER);
	ret = dwc_set_msgd_inbound_atu_locked(cfg, ctx, target_addr, cbuf_size, (uint8_t)cbuf_incr);
	k_mutex_unlock(&ctx->lock);

	return ret;
}

int pcie_ep_dwc_clear_msgd_inbound_atu(const struct device *dev)
{
	const struct dwc_pcie_ep_config *cfg;
	struct dwc_pcie_ep_data *ctx;

	if (dev == NULL || dev->api != &dwc_pcie_ep_api) {
		return -ENOTSUP;
	}

	cfg = dev->config;
	ctx = dev->data;

	k_mutex_lock(&ctx->lock, K_FOREVER);

	if (ctx->msgd_atu != 0U) {
		uint32_t window = ctx->msgd_atu - 1U;

		sys_write32(0U, cfg->dbi + DWC_PCIE_EP_IATU_IN_CTRL2(window));
		dwc_free_inbound_window(ctx, window);
		ctx->msgd_atu = 0U;
	}

	k_mutex_unlock(&ctx->lock);

	return 0;
}

#define DWC_PCIE_EP_INIT(inst)                                                                     \
	static struct dwc_pcie_ep_data dwc_pcie_ep_data_##inst;                                    \
	static const struct dwc_pcie_ep_config dwc_pcie_ep_config_##inst = {                       \
		.dbi = DT_INST_REG_ADDR(inst),                                                     \
		.outbound_base = DT_INST_PROP_OR(inst, outbound_base, 0),                          \
		.outbound_size = DT_INST_PROP_OR(inst, outbound_size, 0),                          \
		.min_region_size = DT_INST_PROP(inst, atu_min_region_size),                        \
		.num_functions = DT_INST_PROP_OR(inst, num_functions, 1),                          \
	};                                                                                         \
	DEVICE_DT_INST_DEFINE(inst, dwc_pcie_ep_init, NULL, &dwc_pcie_ep_data_##inst,              \
			      &dwc_pcie_ep_config_##inst, POST_KERNEL,                             \
			      CONFIG_KERNEL_INIT_PRIORITY_DEVICE, &dwc_pcie_ep_api);

DT_INST_FOREACH_STATUS_OKAY(DWC_PCIE_EP_INIT)
