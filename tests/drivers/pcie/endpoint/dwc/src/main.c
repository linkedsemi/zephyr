/*
 * Copyright The Zephyr Project Contributors
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/device.h>
#include <zephyr/drivers/pcie/endpoint/pcie_ep_func.h>
#include <zephyr/ztest.h>

#define PCIE_EP_NODE DT_NODELABEL(pcie0_ep)

ZTEST(dwc_pcie_ep, test_api_supported)
{
	const struct device *dev = DEVICE_DT_GET(PCIE_EP_NODE);

	zassert_true(device_is_ready(dev), "DWC PCIe endpoint is not ready");
	zassert_true(pcie_ep_func_is_supported(dev),
		     "device does not expose the multi-function API");
}

ZTEST(dwc_pcie_ep, test_config_access_range)
{
	const struct device *dev = DEVICE_DT_GET(PCIE_EP_NODE);
	uint32_t data;

	zassert_equal(pcie_ep_func_conf_read(dev, 8, 0, &data), -EINVAL,
		      "invalid function was accepted");
	zassert_equal(pcie_ep_func_conf_read(dev, 0, 0x1000, &data), -EINVAL,
		      "invalid config offset was accepted");
}

ZTEST(dwc_pcie_ep, test_map_addr_validation)
{
	const struct device *dev = DEVICE_DT_GET(PCIE_EP_NODE);
	uint64_t mapped;

	zassert_equal(pcie_ep_func_map_addr(dev, 8, 0, &mapped, 4096), -EINVAL,
		      "invalid function was accepted");
	zassert_equal(pcie_ep_func_map_addr(dev, 0, 0, &mapped, 0), -EINVAL,
		      "zero-sized mapping was accepted");
}

ZTEST(dwc_pcie_ep, test_bar_validation)
{
	const struct device *dev = DEVICE_DT_GET(PCIE_EP_NODE);

	zassert_equal(pcie_ep_func_set_bar(dev, 8, 0, 0x100000, 0x10000, 0), -EINVAL,
		      "invalid function was accepted");
	zassert_equal(pcie_ep_func_set_bar(dev, 0, PCIE_EP_FUNC_NUM_BARS, 0x100000, 0x10000, 0),
		      -EINVAL, "invalid BAR was accepted");
	zassert_equal(pcie_ep_func_set_bar(dev, 0, 0, 0x100000, 0, 0), -EINVAL,
		      "zero-sized BAR was accepted");
	zassert_equal(pcie_ep_func_set_bar(dev, 0, 0, 0x100800, 0x10000, 0), -EINVAL,
		      "unaligned BAR target was accepted");
	zassert_equal(pcie_ep_func_clear_bar(dev, 8, 0), -EINVAL, "invalid function was accepted");
	zassert_equal(pcie_ep_func_set_rom_bar(dev, 8, 0x100000, 0x1000), -EINVAL,
		      "invalid function was accepted");
	zassert_equal(pcie_ep_func_set_rom_bar(dev, 0, 0x100000, 0), -EINVAL,
		      "zero-sized ROM BAR was accepted");
}

ZTEST_SUITE(dwc_pcie_ep, NULL, NULL, NULL, NULL, NULL);
