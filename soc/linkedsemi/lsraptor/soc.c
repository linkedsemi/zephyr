#include <zephyr/irq.h>
#include <zephyr/arch/riscv/csr.h>
#include <zephyr/platform/hooks.h>
#include "platform.h"
#include "soc.h"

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
