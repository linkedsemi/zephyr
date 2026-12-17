/*
 * Copyright The Zephyr Project Contributors
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/device.h>
#include <zephyr/drivers/pcie/endpoint/pci_epf.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(pci_epf, CONFIG_PCIE_EP_LOG_LEVEL);

#define DT_DRV_COMPAT zephyr_pci_epf

struct pci_epf_config {
	const struct device *epc;
	struct pci_epf_header header;
	uint8_t function;
};

static int pci_epf_apply_bar(const struct device *epc, uint8_t function,
			     const struct pci_epf_bar *bar)
{
	int ret;

	if (bar->bar == PCI_EPF_ROM_BAR) {
		ret = pcie_ep_func_set_rom_bar(epc, function, bar->phys_addr, (uint32_t)bar->size);
	} else {
		ret = pci_epf_set_bar(epc, function, bar);
	}

	if (ret != 0) {
		LOG_ERR("failed to configure BAR %u: %d", (unsigned int)bar->bar, ret);
	}

	return ret;
}

static int pci_epf_init_common(const struct device *dev, const struct pci_epf_bar *bars,
			       size_t num_bars)
{
	const struct pci_epf_config *cfg = dev->config;
	int ret;

	if (!device_is_ready(cfg->epc)) {
		LOG_ERR("endpoint controller is not ready");
		return -ENODEV;
	}

	if (!pcie_ep_func_is_supported(cfg->epc)) {
		LOG_ERR("endpoint controller does not implement pcie_ep_func");
		return -ENOTSUP;
	}

	for (uint8_t bar = 0U; bar < PCIE_EP_FUNC_NUM_BARS; bar++) {
		ret = pcie_ep_func_clear_bar(cfg->epc, cfg->function, bar);
		if (ret != 0) {
			LOG_ERR("failed to clear BAR %u: %d", (unsigned int)bar, ret);
			return ret;
		}
	}

	ret = pci_epf_write_header(cfg->epc, cfg->function, &cfg->header);
	if (ret != 0) {
		LOG_ERR("failed to write configuration header: %d", ret);
		return ret;
	}

	for (size_t i = 0U; i < num_bars; i++) {
		ret = pci_epf_apply_bar(cfg->epc, cfg->function, &bars[i]);
		if (ret != 0) {
			return ret;
		}
	}

	return 0;
}

/*
 * The endpoint controller is initialized at the default device priority.
 * Use a slightly later priority so that the controller is ready when the
 * configuration header and BARs are programmed.
 */
BUILD_ASSERT(CONFIG_KERNEL_INIT_PRIORITY_DEVICE < 51,
	     "PCI endpoint function must be initialized after the controller");

#define PCI_EPF_BAR_DECL(child)                                                                    \
	{                                                                                          \
		.bar = DT_PROP(child, bar),                                                        \
		.flags = DT_PROP(child, flags),                                                    \
		.phys_addr = DT_PROP(child, phys_addr),                                            \
		.size = DT_PROP(child, size),                                                      \
	},

#define PCI_EPF_INIT(inst)                                                                         \
	static const struct pci_epf_bar pci_epf_bars_##inst[] = {                                  \
		DT_INST_FOREACH_CHILD(inst, PCI_EPF_BAR_DECL)};                                    \
                                                                                                   \
	static int pci_epf_init_##inst(const struct device *dev)                                   \
	{                                                                                          \
		return pci_epf_init_common(dev, pci_epf_bars_##inst,                               \
					   ARRAY_SIZE(pci_epf_bars_##inst));                       \
	}                                                                                          \
                                                                                                   \
	static const struct pci_epf_config pci_epf_config_##inst = {                               \
		.epc = DEVICE_DT_GET(DT_INST_PHANDLE(inst, epc)),                                  \
		.header =                                                                          \
			{                                                                          \
				.vendor_id = DT_INST_PROP(inst, vendor_id),                        \
				.device_id = DT_INST_PROP(inst, device_id),                        \
				.revision = DT_INST_PROP(inst, revision),                          \
				.prog_if = DT_INST_PROP(inst, prog_if),                            \
				.subclass = DT_INST_PROP(inst, subclass),                          \
				.base_class = DT_INST_PROP(inst, base_class),                      \
				.cache_line_size = DT_INST_PROP(inst, cache_line_size),            \
				.subsys_vendor_id = DT_INST_PROP(inst, subsystem_vendor_id),       \
				.subsys_id = DT_INST_PROP(inst, subsystem_id),                     \
				.interrupt_pin = DT_INST_PROP(inst, interrupt_pin),                \
			},                                                                         \
		.function = DT_INST_PROP(inst, function),                                          \
	};                                                                                         \
                                                                                                   \
	DEVICE_DT_INST_DEFINE(inst, pci_epf_init_##inst, NULL, NULL, &pci_epf_config_##inst,       \
			      POST_KERNEL, 51, NULL);

DT_INST_FOREACH_STATUS_OKAY(PCI_EPF_INIT)
