/*
 * Copyright The Zephyr Project Contributors
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Configuration helpers for PCIe endpoint functions.
 *
 * An endpoint function is described by its type 0 configuration header and
 * its BAR mappings.  The helpers in this file apply that description through
 * a device implementing the pcie_ep_func API.
 */

#ifndef ZEPHYR_INCLUDE_DRIVERS_PCIE_ENDPOINT_PCI_EPF_H_
#define ZEPHYR_INCLUDE_DRIVERS_PCIE_ENDPOINT_PCI_EPF_H_

#include <zephyr/device.h>
#include <zephyr/drivers/pcie/endpoint/pcie_ep_func.h>
#include <stdint.h>

/** BAR number used for the Expansion ROM BAR. */
#define PCI_EPF_ROM_BAR 6U

/** Type 0 configuration header fields of a PCIe endpoint function. */
struct pci_epf_header {
	/** Vendor ID */
	uint16_t vendor_id;
	/** Device ID */
	uint16_t device_id;
	/** Revision ID */
	uint8_t revision;
	/** Programming interface */
	uint8_t prog_if;
	/** Subclass code */
	uint8_t subclass;
	/** Base class code */
	uint8_t base_class;
	/** Cache line size in 32-bit words */
	uint8_t cache_line_size;
	/** Subsystem vendor ID */
	uint16_t subsys_vendor_id;
	/** Subsystem ID */
	uint16_t subsys_id;
	/** Interrupt pin, 0 for none, 1 to 4 for INTA to INTD */
	uint8_t interrupt_pin;
};

/** BAR mapping of a PCIe endpoint function. */
struct pci_epf_bar {
	/** BAR number, 0 to PCIE_EP_FUNC_NUM_BARS - 1 */
	uint8_t bar;
	/** BAR flags, a combination of PCIE_EP_FUNC_BAR_* */
	uint32_t flags;
	/** Local address that accesses to the BAR are translated to */
	uint64_t phys_addr;
	/** BAR size in bytes */
	uint64_t size;
};

/**
 * @brief Write the type 0 configuration header of an endpoint function.
 *
 * The command and status registers and the header type field are left
 * unchanged.  The device must implement the pcie_ep_func API.
 *
 * @param dev    Endpoint controller function device
 * @param function Physical function number
 * @param header Configuration header fields
 *
 * @retval 0 Successful
 * @retval -EINVAL Invalid function or header offset
 * @retval -ENOTSUP Configuration space access is not supported
 */
static inline int pci_epf_write_header(const struct device *dev, uint8_t function,
				       const struct pci_epf_header *header)
{
	uint32_t val;
	int ret;

	ret = pcie_ep_func_conf_write(dev, function, 0x00U,
				      (uint32_t)header->vendor_id |
					      ((uint32_t)header->device_id << 16U));
	if (ret != 0) {
		return ret;
	}

	ret = pcie_ep_func_conf_write(dev, function, 0x08U,
				      (uint32_t)header->revision |
					      ((uint32_t)header->prog_if << 8U) |
					      ((uint32_t)header->subclass << 16U) |
					      ((uint32_t)header->base_class << 24U));
	if (ret != 0) {
		return ret;
	}

	ret = pcie_ep_func_conf_read(dev, function, 0x0CU, &val);
	if (ret != 0) {
		return ret;
	}

	val = (val & ~0xFFU) | header->cache_line_size;
	ret = pcie_ep_func_conf_write(dev, function, 0x0CU, val);
	if (ret != 0) {
		return ret;
	}

	ret = pcie_ep_func_conf_write(dev, function, 0x2CU,
				      (uint32_t)header->subsys_vendor_id |
					      ((uint32_t)header->subsys_id << 16U));
	if (ret != 0) {
		return ret;
	}

	ret = pcie_ep_func_conf_read(dev, function, 0x3CU, &val);
	if (ret != 0) {
		return ret;
	}

	val = (val & ~0xFF00U) | ((uint32_t)header->interrupt_pin << 8U);

	return pcie_ep_func_conf_write(dev, function, 0x3CU, val);
}

/**
 * @brief Configure a BAR of an endpoint function.
 *
 * @param dev      Endpoint controller function device
 * @param function Physical function number
 * @param bar      BAR description
 *
 * @retval 0 Successful
 * @retval -EINVAL Invalid function, BAR, size, alignment, or flags
 * @retval -ENOTSUP BAR configuration is not supported
 * @retval -EBUSY No inbound iATU region is available
 */
static inline int pci_epf_set_bar(const struct device *dev, uint8_t function,
				  const struct pci_epf_bar *bar)
{
	return pcie_ep_func_set_bar(dev, function, bar->bar, bar->phys_addr, bar->size, bar->flags);
}

#endif /* ZEPHYR_INCLUDE_DRIVERS_PCIE_ENDPOINT_PCI_EPF_H_ */
