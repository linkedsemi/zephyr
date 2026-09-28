/* SPDX-License-Identifier: Apache-2.0 */

#include <stdint.h>
#include <zephyr/arch/cpu.h>
#include <zephyr/init.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/sys/util.h>

/* CMU910 PIN_MUX and CPU0_SYS_CFG register addresses. */
#define CPU0_SYS_UART8_RESET_N 0x01300140u
#define CPU0_SYS_CLK_GATE      0x01300184u
#define PIN_FUNC1_MNOP         0xA000302Cu
#define PIN_FUNC3_MNOP         0xA0003074u
#define PIN_IE_MNOP            0xA0003140u
#define UART811_RX_MUX         0xA0003538u
#define UART811_TX_MUX         0xA0003548u

#define GPION6_7_MASK (BIT(14) | BIT(15))
#define UART8_MUX_SEL 0x08u

static void update_bits(uintptr_t addr, uint32_t mask, uint32_t value)
{
	uint32_t reg = sys_read32(addr);

	sys_write32((reg & ~mask) | (value & mask), addr);
}

static int uart8_route_init(void)
{
	/* The CPU0_SYS UART8 APB clock is gated at reset. Deassert its reset. */
	update_bits(CPU0_SYS_CLK_GATE, BIT(12), BIT(12));
	sys_write32(BIT(1), CPU0_SYS_UART8_RESET_N);

	/* GPIO N6/N7: clear SPI0 func1, select UART8 func3. */
	update_bits(PIN_FUNC1_MNOP, GPION6_7_MASK, 0);
	update_bits(PIN_FUNC3_MNOP, GPION6_7_MASK, GPION6_7_MASK);
	update_bits(PIN_IE_MNOP, BIT(15), BIT(15)); /* N7 RX input */

	/* UART8 RX listens to pad_uart8; UART8 TX drives the UART8 pad net. */
	update_bits(UART811_RX_MUX, 0xFFu, UART8_MUX_SEL);
	update_bits(UART811_TX_MUX, 0xFFu, UART8_MUX_SEL);

	return 0;
}

/* Run before the NS16550 device (CONFIG_SERIAL_INIT_PRIORITY=50). */
SYS_INIT(uart8_route_init, PRE_KERNEL_1, 1);
