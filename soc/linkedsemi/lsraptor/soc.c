#include <zephyr/irq.h>
#include <zephyr/arch/riscv/csr.h>
#include <zephyr/platform/hooks.h>
#include "platform.h"
#include "soc.h"
#include "core_rv32.h"
/*
 * The boot ROM hands control to us with a single mret: MIE=1, and mtvec/mtvt
 * still pointing at the ROM's own exception_entry / interrupt_vector table,
 * and with a handful of CLIC per-IRQ enables left set (OTBN EDN, DWUART).
 * A pending CLIC interrupt can therefore fire at the mret boundary and vector
 * through the ROM's stale handler before Zephyr installs its own vectors.
 *
 * soc_prep_hook() runs at the top of z_prep_c(), before z_bss_zero(), i.e.
 * the earliest SoC-owned point in startup. We kill every CLIC IRQ here and
 * reset mtvt so the mnxti-based IRQ dispatch stays correct.
 *
 * Note: the CLIC per-IRQ enable bits live in the CLICINT[] MMIO registers,
 * controlled via csi_vic_disable_irq(). Clearing the mie/mip CSRs does NOT
 * gate them, which is why an earlier csr_write(mie, 0) attempt had no effect.
 */
void soc_prep_hook(void)
{
	(void)arch_irq_lock();
	csi_sysmap_config_region(0,0x00400000,SYSMAP_SYSMAPCFG_SO_Msk);
	csi_sysmap_config_region(1,0x00600000,SYSMAP_SYSMAPCFG_B_Msk|SYSMAP_SYSMAPCFG_C_Msk);
	csi_sysmap_config_region(2,0x00608000,0);
	csi_sysmap_config_region(3,0x00700000,SYSMAP_SYSMAPCFG_B_Msk|SYSMAP_SYSMAPCFG_C_Msk);
	csi_sysmap_config_region(4,0xb0000000,SYSMAP_SYSMAPCFG_SO_Msk);
	csi_sysmap_config_region(5,0xe0000000,0);
	csi_sysmap_config_region(6,0xf0000000,SYSMAP_SYSMAPCFG_SO_Msk);
	csi_sysmap_config_region(7,0xfffff000,0);

	for (int irq = 0; irq < CONFIG_NUM_IRQS; irq++) {
		csi_vic_disable_irq(irq);
		csi_vic_clear_pending_irq(irq);
	}

	__set_MTVT((uint32_t)0);
}

/*
 * Late second line of defence. On the E906 CLIC mnxti returns a vector
 * address (mtvt + irq * 4), while __soc_handle_all_irqs() computes the irq
 * number as "mnxti >> 2"; that is only valid when mtvt == 0.
 */
void soc_interrupt_init(void)
{
	(void)arch_irq_lock();

	__set_MTVT((uint32_t)0);
}

uint8_t mbox_initiator_is_peer_working(void)
{
	return 0;
}
