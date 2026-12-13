/*
 * Copyright The Zephyr Project Contributors
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Public APIs for the Linkedsemi DWC PCIe endpoint controller.
 */

#ifndef ZEPHYR_INCLUDE_DRIVERS_PCIE_ENDPOINT_PCIE_EP_DWC_H_
#define ZEPHYR_INCLUDE_DRIVERS_PCIE_ENDPOINT_PCIE_EP_DWC_H_

#include <zephyr/device.h>
#include <stdint.h>

/**
 * @def_driverbackendgroup{PCIe DWC Endpoint,pcie_interface}
 * @{
 */

/** Outbound iATU region type. */
enum pcie_ep_dwc_atu_type {
	/** Memory request */
	PCIE_EP_DWC_ATU_TYPE_MEM = 0x0,
	/** I/O request */
	PCIE_EP_DWC_ATU_TYPE_IO = 0x2,
	/** Type 0 configuration request */
	PCIE_EP_DWC_ATU_TYPE_CFG0 = 0x4,
	/** Type 1 configuration request */
	PCIE_EP_DWC_ATU_TYPE_CFG1 = 0x5,
	/** Message request */
	PCIE_EP_DWC_ATU_TYPE_MSG = 0x10,
};

/** Inbound message circular buffer increment.  The increment size is
 *  2 << value bytes.
 */
enum pcie_ep_dwc_cbuf_incr {
	PCIE_EP_DWC_CBUF_INCR_0 = 0,
	PCIE_EP_DWC_CBUF_INCR_4 = 1,
	PCIE_EP_DWC_CBUF_INCR_8 = 2,
	PCIE_EP_DWC_CBUF_INCR_16 = 3,
	PCIE_EP_DWC_CBUF_INCR_32 = 4,
	PCIE_EP_DWC_CBUF_INCR_64 = 5,
	PCIE_EP_DWC_CBUF_INCR_128 = 6,
	PCIE_EP_DWC_CBUF_INCR_256 = 7,
	PCIE_EP_DWC_CBUF_INCR_512 = 8,
	PCIE_EP_DWC_CBUF_INCR_1024 = 9,
	PCIE_EP_DWC_CBUF_INCR_2048 = 10,
	PCIE_EP_DWC_CBUF_INCR_4096 = 11,
	PCIE_EP_DWC_CBUF_INCR_8192 = 12,
};

/**
 * @brief Program an outbound iATU region.
 *
 * The driver allocates a free outbound iATU region and records the mapping,
 * so pcie_ep_func_map_addr() does not reuse the local range until it is
 * unmapped with pcie_ep_func_unmap_addr().  Both addresses and the size must
 * be aligned to the iATU minimum region size of the controller.
 *
 * The call is serialized with pcie_ep_func_map_addr() by the driver and must
 * be made from thread context.
 *
 * @param dev        DWC endpoint controller device
 * @param function   PCIe function number used as the requester ID
 * @param type       Outbound region type
 * @param code       Message code, used only with PCIE_EP_DWC_ATU_TYPE_MSG
 * @param local_addr Local base address of the outbound window
 * @param pcie_addr  Host address the window is translated to
 * @param size       Outbound window size in bytes
 *
 * @retval 0 Successful
 * @retval -EINVAL Invalid function, type, size, or alignment
 * @retval -ENOTSUP Device is not a DWC endpoint controller
 * @retval -EBUSY No outbound iATU region is available
 * @retval -EADDRINUSE The local range overlaps an existing mapping
 */
int pcie_ep_dwc_set_outbound_atu(const struct device *dev, uint8_t function,
				 enum pcie_ep_dwc_atu_type type, uint8_t code, uint64_t local_addr,
				 uint64_t pcie_addr, uint64_t size);

/**
 * @brief Set up the inbound message circular buffer region.
 *
 * Programs an inbound iATU region in message mode to translate received
 * messages into a circular buffer at @p target_addr.  A subsequent call
 * updates the existing region.
 *
 * Must be called from thread context.
 *
 * @param dev         DWC endpoint controller device
 * @param target_addr Local base address of the circular buffer
 * @param cbuf_size   Circular buffer size in bytes
 * @param cbuf_incr   Circular buffer increment code
 *
 * @retval 0 Successful
 * @retval -EINVAL Invalid size, address, or increment
 * @retval -ENOTSUP Device is not a DWC endpoint controller
 * @retval -EBUSY No inbound iATU region is available
 */
int pcie_ep_dwc_set_msgd_inbound_atu(const struct device *dev, uint64_t target_addr,
				     uint32_t cbuf_size, enum pcie_ep_dwc_cbuf_incr cbuf_incr);

/**
 * @brief Disable the inbound message circular buffer region.
 *
 * Must be called from thread context.
 *
 * @param dev DWC endpoint controller device
 *
 * @retval 0 Successful
 * @retval -ENOTSUP Device is not a DWC endpoint controller
 */
int pcie_ep_dwc_clear_msgd_inbound_atu(const struct device *dev);

/** @} */

#endif /* ZEPHYR_INCLUDE_DRIVERS_PCIE_ENDPOINT_PCIE_EP_DWC_H_ */
