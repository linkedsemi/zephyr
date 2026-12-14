/*
 * Copyright The Zephyr Project Contributors
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Register definitions for the Linkedsemi DWC PCIe endpoint controller.
 *
 * The controller exposes one 64 KiB DBI window per physical function.  The
 * iATU and the optional embedded DMA block are located at fixed offsets from
 * the first DBI window.
 */

#ifndef ZEPHYR_DRIVERS_PCIE_ENDPOINT_PCIE_EP_DWC_PRIV_H_
#define ZEPHYR_DRIVERS_PCIE_ENDPOINT_PCIE_EP_DWC_PRIV_H_

#include <stdint.h>

#include <zephyr/sys/util.h>

/** Number of functions supported by the controller instantiation. */
#define DWC_PCIE_EP_MAX_FUNCTIONS 8U

/** Number of outbound iATU regions managed by the driver. */
#define DWC_PCIE_EP_MAX_OUTBOUND_REGIONS CONFIG_PCIE_EP_DWC_OUTBOUND_REGIONS

/** Number of inbound iATU regions managed by the driver. */
#define DWC_PCIE_EP_MAX_INBOUND_REGIONS CONFIG_PCIE_EP_DWC_INBOUND_REGIONS

/** Supported range of the iATU minimum region size. */
#define DWC_PCIE_EP_ATU_REGION_SIZE_MIN 0x1000U
#define DWC_PCIE_EP_ATU_REGION_SIZE_MAX 0x10000U

/** DBI offset between two consecutive physical functions. */
#define DWC_PCIE_EP_PF_STRIDE 0x10000U

/** Offset of the DBI2 (BAR mask) view from the DBI base. */
#define DWC_PCIE_EP_DBI2_OFFSET 0x100000U

/** Offset of the port logic block inside function 0's DBI window. */
#define DWC_PCIE_EP_PORT_LOGIC_OFFSET 0x700U

/** MISC_CONTROL_1, contains DBI_RO_WR_EN. */
#define DWC_PCIE_EP_MISC_CONTROL_1_OFF (DWC_PCIE_EP_PORT_LOGIC_OFFSET + 0x1BCU)

/** Allow writes to DBI read-only fields. */
#define DWC_PCIE_EP_DBI_RO_WR_EN BIT(0)

/** iATU outbound region base offset. */
#define DWC_PCIE_EP_IATU_OFFSET 0x300000U

/** Stride between two consecutive iATU regions (outbound or inbound). */
#define DWC_PCIE_EP_IATU_REGION_STRIDE 0x200U

/** iATU outbound region N control 1 register. */
#define DWC_PCIE_EP_IATU_OUT_CTRL1(n)                                                              \
	(DWC_PCIE_EP_IATU_OFFSET + (DWC_PCIE_EP_IATU_REGION_STRIDE * (n)))

/** iATU outbound region N control 2 register. */
#define DWC_PCIE_EP_IATU_OUT_CTRL2(n) (DWC_PCIE_EP_IATU_OUT_CTRL1(n) + 0x004U)

/** iATU outbound region N lower base address register. */
#define DWC_PCIE_EP_IATU_OUT_LWR_BASE(n) (DWC_PCIE_EP_IATU_OUT_CTRL1(n) + 0x008U)

/** iATU outbound region N upper base address register. */
#define DWC_PCIE_EP_IATU_OUT_UP_BASE(n) (DWC_PCIE_EP_IATU_OUT_CTRL1(n) + 0x00CU)

/** iATU outbound region N limit address register. */
#define DWC_PCIE_EP_IATU_OUT_LIMIT(n) (DWC_PCIE_EP_IATU_OUT_CTRL1(n) + 0x010U)

/** iATU outbound region N lower target address register. */
#define DWC_PCIE_EP_IATU_OUT_LWR_TARGET(n) (DWC_PCIE_EP_IATU_OUT_CTRL1(n) + 0x014U)

/** iATU outbound region N upper target address register. */
#define DWC_PCIE_EP_IATU_OUT_UP_TARGET(n) (DWC_PCIE_EP_IATU_OUT_CTRL1(n) + 0x018U)

/** iATU outbound region N upper limit address register. */
#define DWC_PCIE_EP_IATU_OUT_UP_LIMIT(n) (DWC_PCIE_EP_IATU_OUT_CTRL1(n) + 0x020U)

/** Inbound iATU region base offset inside the iATU block. */
#define DWC_PCIE_EP_IATU_IN_OFFSET 0x100U

/** iATU inbound region N control 1 register. */
#define DWC_PCIE_EP_IATU_IN_CTRL1(n)                                                               \
	(DWC_PCIE_EP_IATU_OFFSET + DWC_PCIE_EP_IATU_IN_OFFSET +                                    \
	 (DWC_PCIE_EP_IATU_REGION_STRIDE * (n)))

/** iATU inbound region N control 2 register. */
#define DWC_PCIE_EP_IATU_IN_CTRL2(n) (DWC_PCIE_EP_IATU_IN_CTRL1(n) + 0x004U)

/** iATU inbound region N lower base address register. */
#define DWC_PCIE_EP_IATU_IN_LWR_BASE(n) (DWC_PCIE_EP_IATU_IN_CTRL1(n) + 0x008U)

/** iATU inbound region N upper base address register. */
#define DWC_PCIE_EP_IATU_IN_UP_BASE(n) (DWC_PCIE_EP_IATU_IN_CTRL1(n) + 0x00CU)

/** iATU inbound region N limit address register. */
#define DWC_PCIE_EP_IATU_IN_LIMIT(n) (DWC_PCIE_EP_IATU_IN_CTRL1(n) + 0x010U)

/** iATU inbound region N lower target address register. */
#define DWC_PCIE_EP_IATU_IN_LWR_TARGET(n) (DWC_PCIE_EP_IATU_IN_CTRL1(n) + 0x014U)

/** iATU inbound region N upper target address register. */
#define DWC_PCIE_EP_IATU_IN_UP_TARGET(n) (DWC_PCIE_EP_IATU_IN_CTRL1(n) + 0x018U)

/** iATU inbound region N upper limit address register. */
#define DWC_PCIE_EP_IATU_IN_UP_LIMIT(n) (DWC_PCIE_EP_IATU_IN_CTRL1(n) + 0x020U)

/** iATU control 1 type: memory request. */
#define DWC_PCIE_EP_IATU_TYPE_MEM 0x0U

/** iATU control 1 type: I/O request. */
#define DWC_PCIE_EP_IATU_TYPE_IO 0x2U

/** iATU control 1: allow a region larger than 4 GB. */
#define DWC_PCIE_EP_IATU_INCREASE_REGION_SIZE BIT(13)

/** iATU control 1 function number shift. */
#define DWC_PCIE_EP_IATU_FUNC_NUM_SHIFT 20U

/** iATU control 1 function number mask. */
#define DWC_PCIE_EP_IATU_FUNC_NUM_MASK (0x7U << DWC_PCIE_EP_IATU_FUNC_NUM_SHIFT)

/** iATU control 2 BAR number shift. */
#define DWC_PCIE_EP_IATU_BAR_NUM_SHIFT 8U

/** iATU BAR number of the Expansion ROM BAR. */
#define DWC_PCIE_EP_IATU_ROM_BAR_NUM 6U

/** iATU control 2 function number match enable. */
#define DWC_PCIE_EP_IATU_FUNC_NUM_MATCH_EN BIT(19)

/** iATU control 2 BAR match mode enable. */
#define DWC_PCIE_EP_IATU_BAR_MODE_EN BIT(30)

/** iATU control 2 region enable. */
#define DWC_PCIE_EP_IATU_REGION_EN BIT(31)

/** iATU control 2 outbound header substitution enable. */
#define DWC_PCIE_EP_IATU_HEADER_SUBSTITUTE_EN BIT(23)

/** iATU control 2 outbound DMA bypass. */
#define DWC_PCIE_EP_IATU_DMA_BYPASS BIT(27)

/** iATU control 2 inbound fuzzy type match enable. */
#define DWC_PCIE_EP_IATU_IN_FUZZY_TYPE_MATCH_EN BIT(27)

/** iATU control 2 inbound single address location translation enable. */
#define DWC_PCIE_EP_IATU_IN_SINGLE_ADDR_LOC_TRANS_EN BIT(23)

/** iATU control 2 inbound message type match enable. */
#define DWC_PCIE_EP_IATU_IN_MSG_TYPE_MATCH_EN BIT(13)

/** iATU inbound limit: circular buffer increment mask. */
#define DWC_PCIE_EP_IATU_CBUF_INCR_MASK 0xFU

/** Maximum circular buffer increment code. */
#define DWC_PCIE_EP_CBUF_INCR_MAX 12U

/** Type 0 configuration header offsets. */
#define DWC_PCIE_EP_CONF_VENDOR_DEVICE  0x00U
#define DWC_PCIE_EP_CONF_COMMAND_STATUS 0x04U
#define DWC_PCIE_EP_CONF_CLASS_REVISION 0x08U
#define DWC_PCIE_EP_CONF_HEADER_TYPE    0x0CU
#define DWC_PCIE_EP_CONF_BAR0           0x10U
#define DWC_PCIE_EP_CONF_ROM_BAR        0x30U

/** Expansion ROM BAR: address decode enable. */
#define DWC_PCIE_EP_ROM_BAR_EN BIT(0)

/** Header type bit 7: multifunction device. */
#define DWC_PCIE_EP_CONF_HEADER_TYPE_MF BIT(23)

/** MSI capability, fixed location in this controller configuration. */
#define DWC_PCIE_EP_CONF_MSI_CAP     0x70U
#define DWC_PCIE_EP_CONF_MSI_ADDR_LO 0x74U
#define DWC_PCIE_EP_CONF_MSI_ADDR_HI 0x78U
#define DWC_PCIE_EP_CONF_MSI_DATA    0x7CU

/** MSI message control: MSI enable. */
#define DWC_PCIE_EP_MSI_ENABLE BIT(16)

/** Size of the 4 KiB PCIe configuration space per function. */
#define DWC_PCIE_EP_CONF_SIZE 0x1000U

/** Start of the extended capability list in configuration space. */
#define DWC_PCIE_EP_EXT_CAP_START 0x100U

/** Extended capability ID: Resizable BAR. */
#define DWC_PCIE_EP_EXT_CAP_ID_REBAR 0x0015U

/** Extended capability header: next capability offset. */
#define DWC_PCIE_EP_EXT_CAP_NEXT(header) (((header) >> 20) & 0xFFCU)

/** Resizable BAR capability and control registers in a capability. */
#define DWC_PCIE_EP_REBAR_CAP  0x004U
#define DWC_PCIE_EP_REBAR_CTRL 0x008U

/** Resizable BAR control: BAR index and number of BARs. */
#define DWC_PCIE_EP_REBAR_BAR_IDX_MASK 0x7U
#define DWC_PCIE_EP_REBAR_NBAR_MASK    0xE0U
#define DWC_PCIE_EP_REBAR_NBAR_SHIFT   5U

/** Resizable BAR control: supported sizes of 256 TB and above. */
#define DWC_PCIE_EP_REBAR_CTRL_UPPER_MASK 0xFFFF0000U

/** Resizable BAR size encoding: 1 MiB is BIT(4). */
#define DWC_PCIE_EP_REBAR_SIZE_SHIFT 20U
#define DWC_PCIE_EP_REBAR_CAP_SHIFT  4U

#endif /* ZEPHYR_DRIVERS_PCIE_ENDPOINT_PCIE_EP_DWC_PRIV_H_ */
