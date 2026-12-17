/*
 * Copyright The Zephyr Project Contributors
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Public APIs for multi-function PCIe endpoint drivers.
 *
 * Every operation in this API is scoped to one PCIe physical function.  The
 * API is independent of the single-function pcie_ep_*() API; the common
 * enumeration and data types are shared with
 * <zephyr/drivers/pcie/endpoint/pcie_ep.h>, but no single-function driver
 * operations are exposed through this interface.
 */

#ifndef ZEPHYR_INCLUDE_DRIVERS_PCIE_ENDPOINT_PCIE_EP_FUNC_H_
#define ZEPHYR_INCLUDE_DRIVERS_PCIE_ENDPOINT_PCIE_EP_FUNC_H_

#include <zephyr/device.h>
#include <zephyr/drivers/pcie/endpoint/pcie_ep.h>
#include <zephyr/sys/util.h>
#include <stdint.h>

/**
 * @def_driverbackendgroup{PCIe Endpoint Function,pcie_interface}
 * @{
 */

/**
 * @brief Maximum number of functions addressable by this API.
 *
 * PCIe encodes the physical function number in three bits.  Alternative
 * Routing-ID Interpretation (ARI) is not covered by this API.
 */
#define PCIE_EP_FUNC_MAX 8U

/**
 * @brief Number of BARs in a PCIe type 0 configuration header.
 */
#define PCIE_EP_FUNC_NUM_BARS 6U

/**
 * @brief BAR flags for pcie_ep_func_set_bar().
 *
 * The values match the type bits of the PCI BAR configuration register.
 */
enum pcie_ep_func_bar_flags {
	/** I/O BAR instead of a memory BAR. */
	PCIE_EP_FUNC_BAR_IO = BIT(0),
	/** 64-bit memory BAR. */
	PCIE_EP_FUNC_BAR_MEM_64BIT = BIT(2),
	/** Prefetchable memory BAR. */
	PCIE_EP_FUNC_BAR_MEM_PREFETCH = BIT(3),
};

/**
 * @brief Callback API for a per-function PCIe reset interrupt.
 *
 * @param function PCIe function number that was reset
 * @param arg Pointer provided at registration time
 */
typedef void (*pcie_ep_func_reset_callback_t)(uint8_t function, void *arg);

/**
 * @brief Type definition of PCIe EP API function for reading the configuration
 *        space of one function.
 * See pcie_ep_func_conf_read() for argument descriptions.
 */
typedef int (*pcie_ep_func_api_conf_read)(const struct device *dev, uint8_t function,
					  uint32_t offset, uint32_t *data);

/**
 * @brief Type definition of PCIe EP API function for writing the configuration
 *        space of one function.
 * See pcie_ep_func_conf_write() for argument descriptions.
 */
typedef int (*pcie_ep_func_api_conf_write)(const struct device *dev, uint8_t function,
					   uint32_t offset, uint32_t data);

/**
 * @brief Type definition of PCIe EP API function for mapping a Host address
 *        for one function.
 * See pcie_ep_func_map_addr() for argument descriptions.
 */
typedef int (*pcie_ep_func_api_map_addr)(const struct device *dev, uint8_t function,
					 uint64_t pcie_addr, uint64_t *mapped_addr, uint32_t size);

/**
 * @brief Type definition of PCIe EP API function for unmapping a Host address
 *        for one function.
 * See pcie_ep_func_unmap_addr() for argument descriptions.
 */
typedef void (*pcie_ep_func_api_unmap_addr)(const struct device *dev, uint8_t function,
					    uint64_t mapped_addr);

/**
 * @brief Type definition of PCIe EP API function for configuring a BAR of one
 *        function and its inbound iATU mapping.
 * See pcie_ep_func_set_bar() for argument descriptions.
 */
typedef int (*pcie_ep_func_api_set_bar)(const struct device *dev, uint8_t function, uint8_t bar,
					uint64_t phys_addr, uint64_t size, uint32_t flags);

/**
 * @brief Type definition of PCIe EP API function for disabling a BAR of one
 *        function and its inbound iATU mapping.
 * See pcie_ep_func_clear_bar() for argument descriptions.
 */
typedef int (*pcie_ep_func_api_clear_bar)(const struct device *dev, uint8_t function, uint8_t bar);

/**
 * @brief Type definition of PCIe EP API function for configuring the
 *        Expansion ROM BAR of one function.
 * See pcie_ep_func_set_rom_bar() for argument descriptions.
 */
typedef int (*pcie_ep_func_api_set_rom_bar)(const struct device *dev, uint8_t function,
					    uint64_t phys_addr, uint32_t size);

/**
 * @brief Type definition of PCIe EP API function for raising an interrupt from
 *        one function.
 * See pcie_ep_func_raise_irq() for argument descriptions.
 */
typedef int (*pcie_ep_func_api_raise_irq)(const struct device *dev, uint8_t function,
					  enum pci_ep_irq_type irq_type, uint32_t irq_num);

/**
 * @brief Type definition of PCIe EP API function for registering a per-function
 *        reset callback.
 * See pcie_ep_func_register_reset_cb() for argument descriptions.
 */
typedef int (*pcie_ep_func_api_register_reset_cb)(const struct device *dev, uint8_t function,
						  enum pcie_reset reset,
						  pcie_ep_func_reset_callback_t cb, void *arg);

/**
 * @brief Type definition of PCIe EP API function for a per-function system DMA
 *        transfer.
 * See pcie_ep_func_dma_xfer() for argument descriptions.
 */
typedef int (*pcie_ep_func_api_dma_xfer)(const struct device *dev, uint8_t function,
					 uint64_t mapped_addr, uintptr_t local_addr, uint32_t size,
					 enum xfer_direction dir);

/**
 * @driver_ops{PCIe Endpoint Function}
 */
__subsystem struct pcie_ep_func_driver_api {
	/** @driver_ops_optional @copybrief pcie_ep_func_conf_read */
	pcie_ep_func_api_conf_read conf_read;
	/** @driver_ops_optional @copybrief pcie_ep_func_conf_write */
	pcie_ep_func_api_conf_write conf_write;
	/** @driver_ops_optional @copybrief pcie_ep_func_map_addr */
	pcie_ep_func_api_map_addr map_addr;
	/** @driver_ops_optional @copybrief pcie_ep_func_unmap_addr */
	pcie_ep_func_api_unmap_addr unmap_addr;
	/** @driver_ops_optional @copybrief pcie_ep_func_set_bar */
	pcie_ep_func_api_set_bar set_bar;
	/** @driver_ops_optional @copybrief pcie_ep_func_clear_bar */
	pcie_ep_func_api_clear_bar clear_bar;
	/** @driver_ops_optional @copybrief pcie_ep_func_set_rom_bar */
	pcie_ep_func_api_set_rom_bar set_rom_bar;
	/** @driver_ops_optional @copybrief pcie_ep_func_raise_irq */
	pcie_ep_func_api_raise_irq raise_irq;
	/** @driver_ops_optional @copybrief pcie_ep_func_register_reset_cb */
	pcie_ep_func_api_register_reset_cb register_reset_cb;
	/** @driver_ops_optional @copybrief pcie_ep_func_dma_xfer */
	pcie_ep_func_api_dma_xfer dma_xfer;
};

/** @} */

/**
 * @brief Check whether a device implements the multi-function endpoint API.
 *
 * @param dev Pointer to the device structure for the driver instance
 *
 * @return true if the device can be used with the pcie_ep_func_*() API
 */
static inline bool pcie_ep_func_is_supported(const struct device *dev)
{
	return (dev != NULL) && DEVICE_API_IS(pcie_ep_func, dev);
}

/**
 * @brief Read the configuration space of one PCIe function.
 *
 * @param dev    Pointer to the device structure for the driver instance
 * @param function PCIe function number
 * @param offset Offset within the 4 KiB configuration space
 * @param data   Pointer to data read from the offset
 *
 * @retval 0 Successful
 * @retval -EINVAL Invalid function or offset
 * @retval -ENOTSUP Function is not implemented by the driver
 * @retval -EIO Configuration access failed
 */
static inline int pcie_ep_func_conf_read(const struct device *dev, uint8_t function,
					 uint32_t offset, uint32_t *data)
{
	const struct pcie_ep_func_driver_api *api;

	if (function >= PCIE_EP_FUNC_MAX) {
		return -EINVAL;
	}

	if (!pcie_ep_func_is_supported(dev)) {
		return -ENOTSUP;
	}

	api = DEVICE_API_GET(pcie_ep_func, dev);

	if (api->conf_read != NULL) {
		return api->conf_read(dev, function, offset, data);
	}

	return -ENOTSUP;
}

/**
 * @brief Write the configuration space of one PCIe function.
 *
 * @param dev    Pointer to the device structure for the driver instance
 * @param function PCIe function number
 * @param offset Offset within the 4 KiB configuration space
 * @param data   Data to be written at the offset
 *
 * @retval 0 Successful
 * @retval -EINVAL Invalid function or offset
 * @retval -ENOTSUP Function is not implemented by the driver
 * @retval -EIO Configuration access failed
 */
static inline int pcie_ep_func_conf_write(const struct device *dev, uint8_t function,
					  uint32_t offset, uint32_t data)
{
	const struct pcie_ep_func_driver_api *api;

	if (function >= PCIE_EP_FUNC_MAX) {
		return -EINVAL;
	}

	if (!pcie_ep_func_is_supported(dev)) {
		return -ENOTSUP;
	}

	api = DEVICE_API_GET(pcie_ep_func, dev);

	if (api->conf_write != NULL) {
		return api->conf_write(dev, function, offset, data);
	}

	return -ENOTSUP;
}

/**
 * @brief Map a Host memory buffer to the outbound region of one function.
 *
 * The returned mapped address can be used by the CPU or by a system DMA
 * controller that cannot generate PCIe addresses directly.  The mapping is
 * owned by @p function and must be released with pcie_ep_func_unmap_addr().
 *
 * @param dev         Pointer to the device structure for the driver instance
 * @param function    PCIe function number used as requester ID
 * @param pcie_addr   Host memory buffer address to be mapped
 * @param mapped_addr Mapped local address
 * @param size        Host memory buffer size in bytes
 *
 * @return Mapped size on success, which may be smaller than @p size because of
 *         alignment or window exhaustion, or a negative errno code.
 */
static inline int pcie_ep_func_map_addr(const struct device *dev, uint8_t function,
					uint64_t pcie_addr, uint64_t *mapped_addr, uint32_t size)
{
	const struct pcie_ep_func_driver_api *api;

	if (function >= PCIE_EP_FUNC_MAX) {
		return -EINVAL;
	}

	if (!pcie_ep_func_is_supported(dev)) {
		return -ENOTSUP;
	}

	api = DEVICE_API_GET(pcie_ep_func, dev);

	if (api->map_addr != NULL) {
		return api->map_addr(dev, function, pcie_addr, mapped_addr, size);
	}

	return -ENOTSUP;
}

/**
 * @brief Remove a mapping previously created with pcie_ep_func_map_addr().
 *
 * @param dev         Pointer to the device structure for the driver instance
 * @param function    PCIe function number
 * @param mapped_addr Mapped local address
 */
static inline void pcie_ep_func_unmap_addr(const struct device *dev, uint8_t function,
					   uint64_t mapped_addr)
{
	const struct pcie_ep_func_driver_api *api;

	if (function >= PCIE_EP_FUNC_MAX || !pcie_ep_func_is_supported(dev)) {
		return;
	}

	api = DEVICE_API_GET(pcie_ep_func, dev);

	if (api->unmap_addr != NULL) {
		api->unmap_addr(dev, function, mapped_addr);
	}
}

/**
 * @brief Configure a BAR of one PCIe function and map it to local memory.
 *
 * The BAR size is advertised to the Host through the BAR mask register and
 * accesses received on the BAR are translated to @p phys_addr through an
 * inbound iATU region.  The Host assigns the PCI address of the BAR during
 * enumeration.
 *
 * A 64-bit memory BAR occupies its BAR number and the following one.  A BAR
 * implemented as a resizable BAR by the controller accepts sizes from 1 MiB
 * to 128 TiB.
 *
 * @param dev       Pointer to the device structure for the driver instance
 * @param function  PCIe function number
 * @param bar       BAR number, 0 to PCIE_EP_FUNC_NUM_BARS - 1
 * @param phys_addr Local address that accesses to the BAR are translated to
 * @param size      BAR size in bytes, must be a power of two
 * @param flags     BAR flags, a combination of PCIE_EP_FUNC_BAR_*
 *
 * @retval 0 Successful
 * @retval -EINVAL Invalid function, BAR, size, alignment, or flags
 * @retval -ENOTSUP BAR configuration is not supported by the driver
 * @retval -EBUSY No inbound iATU region is available
 */
static inline int pcie_ep_func_set_bar(const struct device *dev, uint8_t function, uint8_t bar,
				       uint64_t phys_addr, uint64_t size, uint32_t flags)
{
	const struct pcie_ep_func_driver_api *api;

	if (function >= PCIE_EP_FUNC_MAX || bar >= PCIE_EP_FUNC_NUM_BARS) {
		return -EINVAL;
	}

	if (!pcie_ep_func_is_supported(dev)) {
		return -ENOTSUP;
	}

	api = DEVICE_API_GET(pcie_ep_func, dev);

	if (api->set_bar != NULL) {
		return api->set_bar(dev, function, bar, phys_addr, size, flags);
	}

	return -ENOTSUP;
}

/**
 * @brief Disable a BAR of one PCIe function and release its inbound mapping.
 *
 * The BAR mask and configuration registers are cleared and any inbound
 * mapping of the BAR is disabled.
 *
 * @param dev      Pointer to the device structure for the driver instance
 * @param function PCIe function number
 * @param bar      BAR number, 0 to PCIE_EP_FUNC_NUM_BARS - 1
 *
 * @retval 0 Successful
 * @retval -EINVAL Invalid function or BAR
 * @retval -ENOTSUP BAR configuration is not supported by the driver
 */
static inline int pcie_ep_func_clear_bar(const struct device *dev, uint8_t function, uint8_t bar)
{
	const struct pcie_ep_func_driver_api *api;

	if (function >= PCIE_EP_FUNC_MAX || bar >= PCIE_EP_FUNC_NUM_BARS) {
		return -EINVAL;
	}

	if (!pcie_ep_func_is_supported(dev)) {
		return -ENOTSUP;
	}

	api = DEVICE_API_GET(pcie_ep_func, dev);

	if (api->clear_bar != NULL) {
		return api->clear_bar(dev, function, bar);
	}

	return -ENOTSUP;
}

/**
 * @brief Configure the Expansion ROM BAR of one PCIe function.
 *
 * The ROM BAR size is advertised to the Host through the Expansion ROM BAR
 * mask register and accesses received on the ROM BAR are translated to
 * @p phys_addr through an inbound iATU region.  The Host assigns the PCI
 * address of the ROM BAR during enumeration.
 *
 * @param dev       Pointer to the device structure for the driver instance
 * @param function  PCIe function number
 * @param phys_addr Local address that accesses to the ROM BAR are translated to
 * @param size      ROM BAR size in bytes, must be a power of two
 *
 * @retval 0 Successful
 * @retval -EINVAL Invalid function, size, or alignment
 * @retval -ENOTSUP ROM BAR configuration is not supported by the driver
 * @retval -EBUSY No inbound iATU region is available
 */
static inline int pcie_ep_func_set_rom_bar(const struct device *dev, uint8_t function,
					   uint64_t phys_addr, uint32_t size)
{
	const struct pcie_ep_func_driver_api *api;

	if (function >= PCIE_EP_FUNC_MAX) {
		return -EINVAL;
	}

	if (!pcie_ep_func_is_supported(dev)) {
		return -ENOTSUP;
	}

	api = DEVICE_API_GET(pcie_ep_func, dev);

	if (api->set_rom_bar != NULL) {
		return api->set_rom_bar(dev, function, phys_addr, size);
	}

	return -ENOTSUP;
}

/**
 * @brief Raise an interrupt to the Host from one PCIe function.
 *
 * @param dev      Pointer to the device structure for the driver instance
 * @param function PCIe function number
 * @param irq_type Type of interrupt to raise
 * @param irq_num  MSI or MSI-X interrupt number
 *
 * @retval 0 Successful
 * @retval -EINVAL Invalid function or interrupt number
 * @retval -ENOTSUP Interrupt type is not supported
 * @retval -EAGAIN Interrupt is not enabled by the Host
 * @retval -ETIMEDOUT The controller did not accept the interrupt request
 */
static inline int pcie_ep_func_raise_irq(const struct device *dev, uint8_t function,
					 enum pci_ep_irq_type irq_type, uint32_t irq_num)
{
	const struct pcie_ep_func_driver_api *api;

	if (function >= PCIE_EP_FUNC_MAX) {
		return -EINVAL;
	}

	if (!pcie_ep_func_is_supported(dev)) {
		return -ENOTSUP;
	}

	api = DEVICE_API_GET(pcie_ep_func, dev);

	if (api->raise_irq != NULL) {
		return api->raise_irq(dev, function, irq_type, irq_num);
	}

	return -ENOTSUP;
}

/**
 * @brief Register a callback for reset events of one PCIe function.
 *
 * A Function Level Reset (FLR) callback is invoked only for the function that
 * was reset.  For device-wide resets (PERST and in-band PERST), the driver
 * invokes the callback of every function that registered one.
 *
 * @param dev      Pointer to the device structure for the driver instance
 * @param function PCIe function number
 * @param reset    Reset event type
 * @param cb       Callback function being registered
 * @param arg      Argument to be passed back to the callback
 *
 * @retval 0 Successful
 * @retval -EINVAL Invalid function or reset type
 * @retval -ENOTSUP Reset event is not supported by the driver
 */
static inline int pcie_ep_func_register_reset_cb(const struct device *dev, uint8_t function,
						 enum pcie_reset reset,
						 pcie_ep_func_reset_callback_t cb, void *arg)
{
	const struct pcie_ep_func_driver_api *api;

	if (function >= PCIE_EP_FUNC_MAX) {
		return -EINVAL;
	}

	if (!pcie_ep_func_is_supported(dev)) {
		return -ENOTSUP;
	}

	api = DEVICE_API_GET(pcie_ep_func, dev);

	if (api->register_reset_cb != NULL) {
		return api->register_reset_cb(dev, function, reset, cb, arg);
	}

	return -ENOTSUP;
}

/**
 * @brief Transfer data between a mapped Host buffer and local memory with DMA.
 *
 * @param dev         Pointer to the device structure for the driver instance
 * @param function    PCIe function number
 * @param mapped_addr Mapped Host memory address
 * @param local_addr  Device memory address
 * @param size        Transfer length in bytes
 * @param dir         Direction of the transfer
 *
 * @retval 0 Successful
 * @retval -EINVAL Invalid function
 * @retval -ENOTSUP DMA is not supported by the driver
 */
static inline int pcie_ep_func_dma_xfer(const struct device *dev, uint8_t function,
					uint64_t mapped_addr, uintptr_t local_addr, uint32_t size,
					enum xfer_direction dir)
{
	const struct pcie_ep_func_driver_api *api;

	if (function >= PCIE_EP_FUNC_MAX) {
		return -EINVAL;
	}

	if (!pcie_ep_func_is_supported(dev)) {
		return -ENOTSUP;
	}

	api = DEVICE_API_GET(pcie_ep_func, dev);

	if (api->dma_xfer != NULL) {
		return api->dma_xfer(dev, function, mapped_addr, local_addr, size, dir);
	}

	return -ENOTSUP;
}

#endif /* ZEPHYR_INCLUDE_DRIVERS_PCIE_ENDPOINT_PCIE_EP_FUNC_H_ */
