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
 * @param local_addr Local base address of the outbound window
 * @param pcie_addr  Host address the window is translated to
 * @param size       Outbound window size in bytes
 *
 * @retval 0 Successful
 * @retval -EINVAL Invalid function, size, or alignment
 * @retval -ENOTSUP Device is not a DWC endpoint controller
 * @retval -EBUSY No outbound iATU region is available
 * @retval -EADDRINUSE The local range overlaps an existing mapping
 */
int pcie_ep_dwc_set_outbound_atu(const struct device *dev, uint8_t function, uint64_t local_addr,
				 uint64_t pcie_addr, uint64_t size);

/** @} */

#endif /* ZEPHYR_INCLUDE_DRIVERS_PCIE_ENDPOINT_PCIE_EP_DWC_H_ */
