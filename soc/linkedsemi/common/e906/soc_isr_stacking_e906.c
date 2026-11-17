#include <stdint.h>
#include <string.h>
#include <stdio.h>
#include <zephyr/init.h>
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/flash.h>
#include <zephyr/arch/riscv/csr.h>
#include "soc.h"
#include <platform.h>

uint32_t irq_nested_level[CONFIG_MP_MAX_NUM_CPUS];
static uint32_t irq_nested_mcause[CONFIG_MP_MAX_NUM_CPUS][IRQ_NESTED_MAX];
static struct device zephyr_flash_controller_ram_struct;
const struct device *const zephyr_flash_controller = DEVICE_DT_GET_OR_NULL(DT_CHOSEN(zephyr_flash_controller));

int zephyr_flash_controller_ram_struct_init()
{
    if (zephyr_flash_controller) {
        zephyr_flash_controller_ram_struct = *zephyr_flash_controller;
    }
    return 0;
}
SYS_INIT(zephyr_flash_controller_ram_struct_init, PRE_KERNEL_1, CONFIG_KERNEL_INIT_PRIORITY_DEFAULT);

__attribute__((weak)) int flash_ls_ex_op(const struct device *dev, uint16_t code, const uintptr_t in, void *out){return 0;}

__ramfunc void isr_stacking_mcause(void)
{
	uint32_t _cpu_id = get_cur_cpu_id();
    flash_ls_ex_op(&zephyr_flash_controller_ram_struct,FLASH_DRIVER_SUSPEND_OPCODE,_cpu_id,NULL);
    if(irq_nested_level[_cpu_id] < IRQ_NESTED_MAX)
    {
        irq_nested_mcause[_cpu_id][irq_nested_level[_cpu_id]] = csr_read(mcause);
        irq_nested_level[_cpu_id]++;
    }
    else
    {
        while(1);
    }
}

#define MCAUSE_MPP_MASK (3UL << 28)
#define MCAUSE_MPIE_MASK (1UL << 27)

__ramfunc void isr_unstacking_mcause(void)
{
    uint32_t current_mcause;
    uint32_t restore_mcause;
	/* get current cpu number */
	uint32_t _cpu_id = get_cur_cpu_id();
    if(irq_nested_level[_cpu_id] > 0 && irq_nested_level[_cpu_id] <= IRQ_NESTED_MAX)
    {
        irq_nested_level[_cpu_id]--;
        restore_mcause = irq_nested_mcause[_cpu_id][irq_nested_level[_cpu_id]];
        current_mcause = csr_read(mcause);

        current_mcause &=  (MCAUSE_MPP_MASK | MCAUSE_MPIE_MASK);
        MODIFY_REG(restore_mcause,(MCAUSE_MPP_MASK | MCAUSE_MPIE_MASK),current_mcause);

        csr_write(mcause,restore_mcause);
    }
    else
    {
        while(1);
    }
    flash_ls_ex_op(&zephyr_flash_controller_ram_struct,FLASH_DRIVER_RESUME_OPCODE,_cpu_id,NULL);
}

#if defined(CONFIG_RISCV_SOC_HAS_CUSTOM_IRQ_HANDLING)
#ifdef CONFIG_TRACING_ISR
#include <zephyr/tracing/tracing.h>
#include <ctf_top.h>
#else
static inline void ctf_top_isr_enter_id(uint8_t cpu, uint8_t id) {}
static inline void ctf_top_isr_exit_id(uint8_t cpu) {}
#endif
static inline uint32_t mnxti_get_no_set_mie(void)
{
    uint32_t mnxti;

    __asm__ volatile (
        "csrrsi %0, mnxti, 1"
        : "=r"(mnxti)
        :
        : "memory"
    );

    return mnxti;
}

void __soc_handle_all_irqs(void)
{
	while (1) {
        uint32_t mnxti = mnxti_get_no_set_mie();
        uint32_t irq_num = mnxti >> 2;
        struct _isr_table_entry *entry;
        uint32_t _cpu_id = get_cur_cpu_id();
        if (0 == mnxti) {
            break;
        }
        if (irq_num >= CONFIG_NUM_IRQS) {
            /* Safety net: a bogus mnxti would index _sw_isr_table out of bounds. */
            break;
        }
        entry = &_sw_isr_table[irq_num];
        ctf_top_isr_enter_id(_cpu_id, irq_num);
        __enable_irq();
        (entry->isr)(entry->arg);
        __disable_irq();
        ctf_top_isr_exit_id(_cpu_id);
        csr_write(mcause,irq_nested_mcause[_cpu_id][irq_nested_level[_cpu_id]-1]);
    }
}

#endif
