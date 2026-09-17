/*
 * CMU910 / lsraptor_evb — MailBox 上板第一步
 *
 * 两模式（Kconfig choice，结构上互斥）：
 *   probe — 中断寄存器探测。CONFIG_MBOX=n，直连 IRQ118/119 自己数中断，
 *           用来把【方向选错 / 未使能 / 寄存器语义错】三者分开。
 *   self  — ch0 FIFO 单侧写入自检。无对端，只验证"E906 侧能正确初始化并写入"。
 *
 * 本轮验收措辞（不要拔高）：
 *   通过 = "E906 ch0 初始化及 FIFO 写入验证通过"
 *   通过 ≠ "MailBox 通了"——没碰过对端就不能说通信。
 *
 * 三元组：Zephyr commit + HAL commit / ELF sha256 / bitstream 标识。
 */

#include <zephyr/kernel.h>
#include <zephyr/irq.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/sys/printk.h>
#include <string.h>

/* ============================================================
 * CLIC 地址（两模式共用）
 *
 *   CLIC base  = CONFIG_TCIP_BASE(0xE0000000) + 0x800000   (core_rv_clic.h:139)
 *   CLICINT[0] = base + 0x1000
 *        —— CLIC_Type 结构体里 CLICCFG(4) + CLICINFO(4) + MINTTHRESH(4)
 *           + RESERVED[1021]*4 正好占满 0x000..0x1000
 *   每项 4 字节：+0 IP(pending) / +1 IE(enable) / +2 ATTR / +3 CTL
 *
 *   自洽校验：IRQ85 的 ATTR = 0xE0801000 + 85*4 + 2 = 0xE0801156，
 *   与 M3_PLAN.md 里对 CLICINT[85].ATTR 推出的地址一致。
 * ============================================================ */
#define CLIC_BASE       0xE0800000UL
#define CLICINT(i)      (CLIC_BASE + 0x1000UL + (unsigned long)(i) * 4UL)
#define CLICINT_IP(i)   (*(volatile uint8_t *)(CLICINT(i) + 0))
#define CLICINT_IE(i)   (*(volatile uint8_t *)(CLICINT(i) + 1))
#define CLICINT_ATTR(i) (*(volatile uint8_t *)(CLICINT(i) + 2))

/* E906 侧编号，出自手册中断表（第二列；第一列是 C908）：
 *   cpu_soft1_e906_intr = 116      cpu_soft1_c908_intr = 117
 *   cpu_soft0_e906_intr = 118      cpu_soft0_c908_intr = 119
 * 定标验证：periph_uart0_intr = 71/85，而板上实测 dwuart12 就是 IRQ 85。
 */
#define IRQ_SOFT1_E906  116
#define IRQ_SOFT1_C908  117
#define IRQ_SOFT0_E906  118
#define IRQ_SOFT0_C908  119

/*
 * 核间 soft 中断寄存器。
 *
 * 偏移出自 HAL reg_cpu{0,1}_sys.h；交叉验证：手册 3.1.5.1 把 dma0_ctl_csr0
 * 标在同一个块的 0x01300000+0x1bc，与头文件同源。
 *
 * ⚠️ 这套地址与语义曾经【全是 ASSUMED】。2026-09-17 由 probe-auto 序列
 *    上板实测确认（EXP-20260917-01），实测结论：
 *      写 1 = 对应 CLIC pending 置位；写 0 = 清除；读回可见（非只读）
 *      soft0_e906 ↔ CLIC118   soft1_e906 ↔ CLIC116
 *      soft0_c908 ↔ CLIC119   soft1_c908 ↔ CLIC117     （互不串扰）
 *      且 E906 写 cpu1_sys 块的 soft0_c908 【成功】——跨块可达性成立
 *    详细证据见 bringup/EXPERIMENTS.md 的 EXP-20260917-01。
 */
#define REG_SOFT0_E906  0x013001f8UL
#define REG_SOFT1_E906  0x013001fcUL
#define REG_SOFT0_C908  0x605002c4UL
#define REG_SOFT1_C908  0x605002c8UL

/* 链接脚本由 zephyr,memory-region="MBOX" 生成（linker.ld:441 LINKER_DT_SECTIONS()） */
extern char __MBOX_start[];
extern char __MBOX_end[];

/* ============================================================
 *                        probe 模式
 * ============================================================ */
#if defined(CONFIG_MBOX_MODE_PROBE)

/* ⚠️ 这三个只在 probe 模式用，必须放在本 #if 之内。
 *    放在外面会让 self 模式也编进去（未使用），白白改变 self 的 ELF——
 *    2026-09-17 踩到过：self 的 sha256 因此从 bf9edcf0 变成 4cedc45f。 */
#define PROBE_STEP_MS   200
#define PROBE_STEP()    k_sleep(K_MSEC(PROBE_STEP_MS))

static inline void probe_wr(uintptr_t reg, uint32_t v)
{
	*(volatile uint32_t *)reg = v;
}

static inline uint32_t probe_rd(uintptr_t reg)
{
	return *(volatile uint32_t *)reg;
}

static void probe_dump_clic(unsigned int irq)
{
	printk("       CLIC%u IP=%u IE=%u ATTR=0x%02x\n", irq,
	       CLICINT_IP(irq), CLICINT_IE(irq), CLICINT_ATTR(irq));
}

/*
 * 【为什么改成固件自序列，而不是 GDB 指挥】
 *
 * 原设计靠 GDB 翻 probe_enable[] 并写对端寄存器，需要"让它跑一会儿再叫停"。
 * 2026-09-16 上板实测：批量 GDB 下 【interrupt 停不住目标】
 *   interrupt → 返回；紧接着 info registers pc → "Selected thread is running"
 * （三种 async 配置都试过，detach 也不行）。只有拆成两次调用、靠"连接断开
 * → 目标 halt"才能拿回控制——而那是副作用，不是契约。
 * 固件自序列完全绕开这条路：烧一次，看串口。
 *
 * 【序列为什么要分三段】直接写寄存器然后看"进没进中断"，失败时分不清是
 * 方向选错 / 没使能 / 寄存器语义错 / 投递路径不通。分段才可归因：
 *   阶段1 不使能，单看 IP 位      → 寄存器/信号本身work吗
 *   阶段2 使能，看 IE 回读        → 使能路径生效吗（顺带看 ATTR 有没有被改写）
 *   阶段3 直接置 CLIC pending 位  → 绕开寄存器，单验 CLIC→CPU 投递
 *
 * 【本模式测不到的】C908 是从【它那边】写 SOFT0_E906 拉铃的。E906 写自己
 * 这块的语义可能不同，"受理对端写"完全可能。所以阶段2 没进 ISR，
 * 【不能判"方向选错"】——还得用 JTAG 从外部写一次才算数。
 * 好在 JTAG 写不需要"跑一会儿再停"，单次 GDB 调用即可，没有上面那个坑。
 *
 * 下面这些量仍保留按符号名用 GDB 读写的能力，作为手动覆盖手段。
 */
volatile uint32_t probe_isr_count[2];    /* [0]=IRQ118  [1]=IRQ119 */
volatile uint32_t probe_ip_at_entry[2];  /* 进 ISR 那一刻的 CLIC IP */
volatile uint32_t probe_ie_at_entry[2];  /* 进 ISR 那一刻的 CLIC IE */
volatile uint32_t probe_attr_seen[2];    /* 进 ISR 那一刻的 CLIC ATTR */
/* GDB 写这个数组来【单独】使能某一路；main 循环跟随它 */
volatile uint32_t probe_enable[2];
volatile uint32_t probe_enable_applied[2] = {0xFFFFFFFFu, 0xFFFFFFFFu};

static void probe_isr_common(int idx, unsigned int irq)
{
	probe_isr_count[idx]++;
	probe_ip_at_entry[idx] = CLICINT_IP(irq);
	probe_ie_at_entry[idx] = CLICINT_IE(irq);
	probe_attr_seen[idx] = CLICINT_ATTR(irq);

	/*
	 * 【故意】在 ISR 里自禁用。
	 * 中断是电平还是边沿、以及怎么清 pending，此时【都还不知道】——
	 * 电平触发且不清 pending 的话会变成中断风暴，把板子打死，
	 * 后面什么也测不到。自禁用保证"一次使能 = 至多一次进入"，
	 * 由 GDB 决定何时重新使能，序列完全可控。
	 */
	irq_disable(irq);

	printk("PROBE irq=%u count=%u IP=%u IE=%u ATTR=0x%02x\n",
	       irq, probe_isr_count[idx], probe_ip_at_entry[idx],
	       probe_ie_at_entry[idx], probe_attr_seen[idx]);
}

static void probe_isr_118(const void *arg)
{
	ARG_UNUSED(arg);
	probe_isr_common(0, IRQ_SOFT0_E906);
}

static void probe_isr_119(const void *arg)
{
	ARG_UNUSED(arg);
	probe_isr_common(1, IRQ_SOFT0_C908);
}

/*
 * ⚠️ IRQ_CONNECT 必须放在【函数体内】：riscv 的 ARCH_IRQ_CONNECT
 * （arch/riscv/irq.h:71-76）展开成 `{ Z_ISR_DECLARE(...); z_riscv_irq_priority_set(...); }`
 * —— 是【语句块】，文件作用域编译不过（驱动也是这么用的：
 * mbox_linkedsemi.c 的信箱 IRQ 配置在 config_func 里）。实测踩到过。
 *
 * 另外：IRQ_CONNECT 只装向量、【不使能】中断——使能由 main 显式做。
 * 漏掉使能会让"中断不来"与"寄存器语义错"完全混淆，正是本模式要避免的。
 */
static void probe_irq_config(void)
{
	IRQ_CONNECT(IRQ_SOFT0_E906, 3, probe_isr_118, NULL, 0);
	IRQ_CONNECT(IRQ_SOFT0_C908, 3, probe_isr_119, NULL, 0);
}

static void probe_run(void)
{
	printk("\n=== CMU910 E906 bringup_mbox [probe-auto] ===\n");
	printk("序列自动执行，步间 %d ms。下面全是【原始读数】，不是结论。\n", PROBE_STEP_MS);
	printk("CLIC base=0x%08lx\n", (unsigned long)CLIC_BASE);
	printk("MBOX 段 0x%08lx..0x%08lx size=%u"
	       "  （probe 模式 CONFIG_MBOX=n，无 mbox_fifo，段为空属【预期】）\n",
	       (unsigned long)__MBOX_start, (unsigned long)__MBOX_end,
	       (unsigned int)(__MBOX_end - __MBOX_start));

	/* ---------------- 阶段0: 基线 ---------------- */
	printk("\n--- 阶段0: 基线（什么都还没做）---\n");
	probe_dump_clic(IRQ_SOFT1_E906);
	probe_dump_clic(IRQ_SOFT1_C908);
	probe_dump_clic(IRQ_SOFT0_E906);
	probe_dump_clic(IRQ_SOFT0_C908);
	printk("       REG soft0_e906(0x%08lx)=0x%08x   soft0_c908(0x%08lx)=0x%08x\n",
	       (unsigned long)REG_SOFT0_E906, probe_rd(REG_SOFT0_E906),
	       (unsigned long)REG_SOFT0_C908, probe_rd(REG_SOFT0_C908));
	printk("       REG soft1_e906(0x%08lx)=0x%08x   soft1_c908(0x%08lx)=0x%08x\n",
	       (unsigned long)REG_SOFT1_E906, probe_rd(REG_SOFT1_E906),
	       (unsigned long)REG_SOFT1_C908, probe_rd(REG_SOFT1_C908));

	/* ------------- 阶段1: 只写寄存器，不使能 ------------- */
	printk("\n--- 阶段1: 只写寄存器、【不使能】—— 单看 IP 位 ---\n");
	printk("    （两路都没使能，信号即使到了也不会进 ISR）\n");

	probe_wr(REG_SOFT0_E906, 1);
	PROBE_STEP();
	printk("[1a] w soft0_e906=1  -> IP118=%u IP119=%u\n",
	       CLICINT_IP(IRQ_SOFT0_E906), CLICINT_IP(IRQ_SOFT0_C908));

	probe_wr(REG_SOFT0_E906, 0);
	PROBE_STEP();
	printk("[1b] w soft0_e906=0  -> IP118=%u\n", CLICINT_IP(IRQ_SOFT0_E906));

	probe_wr(REG_SOFT0_C908, 1);
	PROBE_STEP();
	printk("[1c] w soft0_c908=1  -> IP118=%u IP119=%u   <- 可达性 + 会不会串到 119\n",
	       CLICINT_IP(IRQ_SOFT0_E906), CLICINT_IP(IRQ_SOFT0_C908));
	printk("[1d] r soft0_c908    =  0x%08x             <- 写进去了，还是只读？\n",
	       probe_rd(REG_SOFT0_C908));

	probe_wr(REG_SOFT0_C908, 0);
	PROBE_STEP();
	printk("[1e] w soft0_c908=0  -> IP119=%u\n", CLICINT_IP(IRQ_SOFT0_C908));

	probe_wr(REG_SOFT1_E906, 1);
	PROBE_STEP();
	printk("[1f] w soft1_e906=1  -> IP116=%u IP117=%u\n",
	       CLICINT_IP(IRQ_SOFT1_E906), CLICINT_IP(IRQ_SOFT1_C908));

	probe_wr(REG_SOFT1_C908, 1);
	PROBE_STEP();
	printk("[1g] w soft1_c908=1  -> IP116=%u IP117=%u  r=0x%08x\n",
	       CLICINT_IP(IRQ_SOFT1_E906), CLICINT_IP(IRQ_SOFT1_C908),
	       probe_rd(REG_SOFT1_C908));

	/* -------------- 阶段2: 使能 + 触发 -------------- */
	printk("\n--- 阶段2: 使能 + 触发 —— 看进不进 ISR ---\n");

	irq_enable(IRQ_SOFT0_E906);
	PROBE_STEP();
	printk("[2a] enable 118  ->  IE 应变 1；顺带看 ATTR 有没有被改写\n");
	probe_dump_clic(IRQ_SOFT0_E906);

	probe_wr(REG_SOFT0_E906, 1);
	PROBE_STEP();
	printk("[2b] w soft0_e906=1 -> isr118=%u\n", probe_isr_count[0]);
	probe_dump_clic(IRQ_SOFT0_E906);

	irq_disable(IRQ_SOFT0_E906);
	printk("[2c] disable 118\n");

	irq_enable(IRQ_SOFT0_C908);
	PROBE_STEP();
	printk("[2d] enable 119  ->\n");
	probe_dump_clic(IRQ_SOFT0_C908);

	probe_wr(REG_SOFT0_C908, 1);
	PROBE_STEP();
	printk("[2e] w soft0_c908=1 -> isr119=%u\n", probe_isr_count[1]);
	probe_dump_clic(IRQ_SOFT0_C908);

	irq_disable(IRQ_SOFT0_C908);
	printk("[2f] disable 119\n");

	/* ------- 阶段3: 直接置 CLIC pending，单验投递 ------- */
	printk("\n--- 阶段3: 直接置 CLIC pending 位 —— 绕开 soft 寄存器，单验【投递】---\n");
	printk("    ⚠️ 必须先【清源】再测，否则测不出东西：\n");
	printk("       阶段2 结束时 soft 寄存器还是 1（ISR 只 irq_disable、没清源），\n");
	printk("       pending 也还挂着。此时一 irq_enable 就会【立刻】重进中断，\n");
	printk("       count 涨了却跟下面写的 IP 位毫无关系。\n");
	printk("       2026-09-17 首轮正是栽在这里（count=2 被误归因给 IP 写入），\n");
	printk("       见 EXP-20260917-01 的更正。下面加了 3p 前置把变量隔离干净。\n");

	/* --- 3p: 清源 + 使能，确认没有残留触发 --- */
	probe_wr(REG_SOFT0_E906, 0);
	PROBE_STEP();
	printk("[3p] w soft0_e906=0 清源 -> IP118=%u（应为 0）\n",
	       CLICINT_IP(IRQ_SOFT0_E906));
	irq_enable(IRQ_SOFT0_E906);
	PROBE_STEP();
	printk("[3p] enable 118 后 isr118=%u（应与阶段2 结束时【相同】= 没被残留触发）\n",
	       probe_isr_count[0]);

	/* --- 3a: 现在 IP 才是唯一变量 --- */
	CLICINT_IP(IRQ_SOFT0_E906) = 1;
	PROBE_STEP();
	printk("[3a] set IP118=1 -> isr118=%u（应比 3p 大 1，这才归因于 IP 写入）\n",
	       probe_isr_count[0]);
	probe_dump_clic(IRQ_SOFT0_E906);
	irq_disable(IRQ_SOFT0_E906);

	/* --- 119 同理 --- */
	probe_wr(REG_SOFT0_C908, 0);
	PROBE_STEP();
	printk("[3q] w soft0_c908=0 清源 -> IP119=%u（应为 0）\n",
	       CLICINT_IP(IRQ_SOFT0_C908));
	irq_enable(IRQ_SOFT0_C908);
	PROBE_STEP();
	printk("[3q] enable 119 后 isr119=%u（应不变）\n", probe_isr_count[1]);

	CLICINT_IP(IRQ_SOFT0_C908) = 1;
	PROBE_STEP();
	printk("[3b] set IP119=1 -> isr119=%u（应比 3q 大 1）\n", probe_isr_count[1]);
	probe_dump_clic(IRQ_SOFT0_C908);
	irq_disable(IRQ_SOFT0_C908);

	printk("\n=== 序列结束  isr118=%u isr119=%u ===\n",
	       probe_isr_count[0], probe_isr_count[1]);
	printk("原始值而已，别直接当结论；按上面三段分开读。\n");
}

int main(void)
{
	unsigned int irqs[2] = {IRQ_SOFT0_E906, IRQ_SOFT0_C908};

	/* 先装向量（IRQ_CONNECT），再把两路都关掉——序列从确定状态出发。
	 * probe_enable_applied 同步置 0，免得下面循环一上来打一串 DISABLE 噪声。 */
	probe_irq_config();
	for (int i = 0; i < 2; i++) {
		irq_disable(irqs[i]);
		probe_enable[i] = 0;
		probe_enable_applied[i] = 0;
	}

	probe_run();

	/* 序列跑完仍保留 GDB 手动覆盖的能力（可选，不影响上面的结果） */
	printk("\n[手动] 写 probe_enable[0]/[1] 可单独使能；计数见 probe_isr_count[]\n");
	while (1) {
		for (int i = 0; i < 2; i++) {
			if (probe_enable[i] != probe_enable_applied[i]) {
				if (probe_enable[i]) {
					irq_enable(irqs[i]);
				} else {
					irq_disable(irqs[i]);
				}
				printk("%s irq=%u (IP=%u IE=%u)\n",
				       probe_enable[i] ? "ENABLE " : "DISABLE", irqs[i],
				       CLICINT_IP(irqs[i]), CLICINT_IE(irqs[i]));
				probe_enable_applied[i] = probe_enable[i];
			}
		}
		k_sleep(K_MSEC(100));
	}
}

/* ============================================================
 *                         self 模式
 * ============================================================ */
#elif defined(CONFIG_MBOX_MODE_SELF)

#include <zephyr/drivers/mbox.h>
/* ⚠️ 这个头文件只声明两个 MTU 函数、【不自带前置包含】，
 *    必须先 include <zephyr/device.h>（上面已包含）。 */
#include <zephyr/drivers/misc/linkedsemi/mbox_linkedsemi.h>
/* fifo.h 来自 HAL module/static_buffer。
 * 它以前【不在】raptor 的公共 include 路径里，只有 HAL 库私有路径——
 * 见 modules/hal/linkedsemi/zephyr/CMakeLists.txt 的改动说明。 */
#include <fifo.h>

#define MBOX_NODE        DT_NODELABEL(mbox)
#define CONSUMER_NODE    DT_NODELABEL(mbox_consumer_kcs)
#define MBOX_MEM_NODE    DT_NODELABEL(mbox_memory)

#define CH_TX_W  DT_PHA_BY_IDX(CONSUMER_NODE, mboxes, 0, tx_fifo_width)
#define CH_TX_D  DT_PHA_BY_IDX(CONSUMER_NODE, mboxes, 0, tx_fifo_depth)
#define CH_RX_W  DT_PHA_BY_IDX(CONSUMER_NODE, mboxes, 0, rx_fifo_width)
#define CH_RX_D  DT_PHA_BY_IDX(CONSUMER_NODE, mboxes, 0, rx_fifo_depth)

#define REGION_BYTES(w, d)  (sizeof(struct fifo_env) + (size_t)(w) * (size_t)(d))

/* 驱动里的 mbox_fifo 是非 static 全局，但我们拿不到它的类型（定义在 .c 里）。
 * 只取地址做区间检查，不按类型解引用。 */
extern char mbox_fifo[];

static const struct mbox_dt_spec chan = MBOX_DT_SPEC_GET(CONSUMER_NODE, mbox);

static volatile uint32_t rx_cb_count;
static volatile uint32_t rx_cb_bad_ptr;   /* 回调拿到 NULL/越界指针的次数 */

static int failures;

static void check(const char *what, bool ok, const char *detail)
{
	printk("  [%s] %s%s%s\n", ok ? "OK  " : "FAIL", what,
	       detail ? "  " : "", detail ? detail : "");
	if (!ok) {
		failures++;
	}
}

/* ------------------------------------------------------------
 * E906 侧双向 FIFO 初始化
 *
 * ⚠️ 这是【bring-up 临时实现】，不是最终归属。
 *
 * 为什么必须有它：驱动的 mbox_linkedsemi_init() 【只初始化 TX】env，
 * 而 mailbox-design.md 的 D3 明确要求"E906 先启动，由 E906 初始化所有
 * channel 的 FIFO env"。且 MBOX 段是 NOLOAD —— 上电后内容未定义。
 * 后果不是理论问题：mbox_set_enabled_dt(true) 会立刻调
 * mbox_linkedsemi_rx_callback_handle() 去读 RX env，此时 wr_idx != rd_idx
 * （垃圾值几乎必然不等）→ peek 返回 true → 回调收到 msg->data =
 * 垃圾 buf + 垃圾 item_size*idx。回调一解引用就飞。
 *
 * 技术债：正式实现里这段应落在驱动或专门的 E906 侧初始化里。
 * 与 uart_ns16550_init() 那 4 次硬编码 pinmux 写入同类，回片前须偿还。
 *
 * 优先级 0 < CONFIG_MBOX_INIT_PRIORITY(=40)，保证先于驱动 init 跑。
 * ------------------------------------------------------------ */
static uintptr_t init_one_env(uintptr_t p, size_t w, size_t d)
{
	struct fifo_env *env = (struct fifo_env *)p;

	env->buf = (void *)(p + sizeof(struct fifo_env));
	env->rd_idx = 0;
	env->wr_idx = 0;
	env->length = (uint16_t)d;
	env->item_size = (uint16_t)w;

	return p + REGION_BYTES(w, d);
}

/* 按驱动 MBOX_CONSUMER_CHILD_REGION 的同一算法算布局：
 * tx_fifo_first=0 → 每个子节点内【RX 在前、TX 在后】。
 * 本轮只有 ch0 一个子节点：RX(12+4*3) 然后 TX(12+4*3) = 48 字节。
 */
static int mbox_region_init(void)
{
	uintptr_t p = (uintptr_t)__MBOX_start;
	uintptr_t tx_env_addr;

	/* 先把整段清零：长度未知时，任何"没被我们算到"的字节也不该是垃圾 */
	memset((void *)__MBOX_start, 0, (size_t)(__MBOX_end - __MBOX_start));

#if DT_PROP(MBOX_NODE, tx_fifo_first)
	p = init_one_env(p, CH_TX_W, CH_TX_D);
	tx_env_addr = (uintptr_t)__MBOX_start;
	p = init_one_env(p, CH_RX_W, CH_RX_D);
#else
	p = init_one_env(p, CH_RX_W, CH_RX_D);
	tx_env_addr = p;
	p = init_one_env(p, CH_TX_W, CH_TX_D);
#endif

	/*
	 * 哨兵：把 TX env 的字段写成明显不对的值。驱动 init 若真的落在
	 * 同一个地址上，会把它覆盖成正确值 —— 这样"我们对布局的理解与驱动
	 * 是否一致"就变成一个可判定的问题，而不是假设。
	 */
	{
		struct fifo_env *tx = (struct fifo_env *)tx_env_addr;

		tx->buf = NULL;
		tx->rd_idx = 0xDEAD;
		tx->wr_idx = 0xBEEF;
		tx->length = 0x1234;
		tx->item_size = 0x5678;
	}

	return 0;
}

SYS_INIT(mbox_region_init, PRE_KERNEL_1, 0);

/* ------------------------------------------------------------ */

static void mbox_rx_cb(const struct device *dev, mbox_channel_id_t ch,
		       void *user_data, struct mbox_msg *msg)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(user_data);

	rx_cb_count++;

	/*
	 * 本轮【没有对端】。RX FIFO 若被判非空，只可能是 env 初始化没生效
	 * 或布局算错 —— 这两种正是要抓的。指针合理性在这里判，并且【不解引用】。
	 */
	uintptr_t lo = (uintptr_t)__MBOX_start;
	uintptr_t hi = (uintptr_t)__MBOX_end;
	uintptr_t d = (uintptr_t)(msg ? msg->data : NULL);

	if (msg == NULL || d < lo || d >= hi) {
		rx_cb_bad_ptr++;
		printk("  [FAIL] RX 回调收到越界指针 ch=%u data=0x%08lx (region %08lx..%08lx)\n",
		       ch, (unsigned long)d, (unsigned long)lo, (unsigned long)hi);
	}
}

int main(void)
{
	uintptr_t reg_addr = (uintptr_t)DT_REG_ADDR(MBOX_MEM_NODE);
	uintptr_t sec_addr = (uintptr_t)__MBOX_start;
	uintptr_t sec_size = (uintptr_t)(__MBOX_end - __MBOX_start);

	printk("\n=== CMU910 E906 bringup_mbox [self] ===\n");
	printk("本模式无对端：只验证 E906 侧初始化与写入，不是「MailBox 通了」。\n\n");

	/* ---- 1. 版图自检 ---------------------------------------- */
	printk("-- 1. 版图（dts -> 链接段 -> 实际落点）--\n");
	printk("  dts mbox_memory = 0x%08lx   __MBOX_start = 0x%08lx  size = %lu\n",
	       (unsigned long)reg_addr, (unsigned long)sec_addr,
	       (unsigned long)sec_size);
	check("MBOX 段起点 == dts 里 mbox_memory 的地址", reg_addr == sec_addr, NULL);
	check("MBOX 段非空", sec_size > 0, NULL);
	check("MBOX 段不与内核 SRAM 重叠",
	      sec_addr != (uintptr_t)CONFIG_SRAM_BASE_ADDRESS, NULL);

	{
		uintptr_t f = (uintptr_t)mbox_fifo;

		printk("  mbox_fifo = 0x%08lx\n", (unsigned long)f);
		check("驱动 mbox_fifo 落在 MBOX 段内",
		      f >= sec_addr && f + REGION_BYTES(CH_RX_W, CH_RX_D) +
		      REGION_BYTES(CH_TX_W, CH_TX_D) <= sec_addr + sec_size, NULL);
	}

	/* ---- 2. 驱动是否覆盖了我们算的 TX env（哨兵）------------- */
	printk("\n-- 2. 布局模型 vs 驱动（哨兵法）--\n");
	{
#if DT_PROP(MBOX_NODE, tx_fifo_first)
		uintptr_t tx_addr = sec_addr;
#else
		uintptr_t tx_addr = sec_addr + REGION_BYTES(CH_RX_W, CH_RX_D);
#endif
		struct fifo_env *tx = (struct fifo_env *)tx_addr;

		printk("  推算 TX env @ 0x%08lx: item_size=%u length=%u buf=0x%08lx\n",
		       (unsigned long)tx_addr, tx->item_size, tx->length,
		       (unsigned long)(uintptr_t)tx->buf);
		check("驱动已在同一地址重写 TX env（哨兵被覆盖）",
		      tx->item_size != 0x5678 || tx->length != 0x1234, NULL);
		check("TX env 的 item_size == dts 声明",
		      tx->item_size == CH_TX_W, NULL);
		check("TX env 的 length == dts 声明",
		      tx->length == CH_TX_D, NULL);
	}

	/* ---- 3. MTU（不能用 mbox_mtu_get_dt：驱动没实现 .mtu_get）-- */
	printk("\n-- 3. MTU --\n");
	{
		int tx_mtu = mbox_linkedsemi_tx_mtu_get(chan.dev, chan.channel_id);
		int rx_mtu = mbox_linkedsemi_rx_mtu_get(chan.dev, chan.channel_id);

		printk("  tx_mtu=%d rx_mtu=%d (dts: %u / %u)  max_channels=%u\n",
		       tx_mtu, rx_mtu, (unsigned)CH_TX_W, (unsigned)CH_RX_W,
		       mbox_max_channels_get_dt(&chan));
		check("tx_mtu == dts 声明", tx_mtu == (int)CH_TX_W, NULL);
		check("rx_mtu == dts 声明", rx_mtu == (int)CH_RX_W, NULL);
	}

	/* ---- 4. TX 写入：固定 4 次 ------------------------------ */
	printk("\n-- 4. TX FIFO 写入（深度声明为 %u，故第 %u 次应满）--\n",
	       (unsigned)CH_TX_D, (unsigned)CH_TX_D + 1);
	{
		/* 每条消息首字节带序号，便于在共享区里认出是哪一条 */
		uint8_t msgs[4][4] = {
			{0xA0, 0x11, 0x22, 0x33},
			{0xA1, 0x44, 0x55, 0x66},
			{0xA2, 0x77, 0x88, 0x99},
			{0xA3, 0xAA, 0xBB, 0xCC},
		};
		int expect[4] = {0, 0, 0, -ENOSPC};

		for (int i = 0; i < 4; i++) {
			struct mbox_msg m = { .data = msgs[i], .size = sizeof(msgs[i]) };
			int ret = mbox_send_dt(&chan, &m);
			char buf[64];

			snprintk(buf, sizeof(buf), "第 %d 次 send -> %d (期望 %d)",
				 i + 1, ret, expect[i]);
			check(buf, ret == expect[i], NULL);
		}
	}

	/* ---- 5. 数据级核对：返回值不算证据 ---------------------- */
	printk("\n-- 5. 共享区内容逐字节核对 --\n");
	printk("     （send 返回 0 只说明 general_fifo_put_size() 返回 true，\n");
	printk("       地址算错 / item_size 用错 / buf 指偏 都会照样返回 0）\n");
	{
#if DT_PROP(MBOX_NODE, tx_fifo_first)
		uintptr_t tx_addr = sec_addr;
#else
		uintptr_t tx_addr = sec_addr + REGION_BYTES(CH_RX_W, CH_RX_D);
#endif
		struct fifo_env *tx = (struct fifo_env *)tx_addr;
		uint8_t *data = (uint8_t *)tx->buf;
		const uint8_t want[3][4] = {
			{0xA0, 0x11, 0x22, 0x33},
			{0xA1, 0x44, 0x55, 0x66},
			{0xA2, 0x77, 0x88, 0x99},
		};

		printk("  TX env @ 0x%08lx: rd=%u wr=%u len=%u item=%u buf=0x%08lx\n",
		       (unsigned long)tx_addr, tx->rd_idx, tx->wr_idx,
		       tx->length, tx->item_size, (unsigned long)(uintptr_t)tx->buf);
		check("TX env 的 buf 指向 env 之后紧邻的数据区",
		      (uintptr_t)tx->buf == tx_addr + sizeof(struct fifo_env), NULL);
		check("TX wr_idx 前进到 3（写进 3 条）", tx->wr_idx == 3, NULL);

		for (int i = 0; i < 3; i++) {
			uint8_t *slot = data + (size_t)tx->item_size * i;
			bool same = (memcmp(slot, want[i], 4) == 0);
			char buf[96];

			snprintk(buf, sizeof(buf),
				 "第 %d 条内容 %02x %02x %02x %02x (期望 %02x %02x %02x %02x)",
				 i + 1, slot[0], slot[1], slot[2], slot[3],
				 want[i][0], want[i][1], want[i][2], want[i][3]);
			check(buf, same, NULL);
		}
	}

	/* ---- 6. RX 通路注册与使能 ------------------------------- */
	printk("\n-- 6. RX 回调注册 + 使能（必须在 env 初始化生效之后）--\n");
	{
		int ret = mbox_register_callback_dt(&chan, mbox_rx_cb, NULL);

		check("mbox_register_callback_dt", ret == 0, NULL);
		ret = mbox_set_enabled_dt(&chan, true);
		check("mbox_set_enabled_dt(true)", ret == 0, NULL);
		k_sleep(K_MSEC(200));
		printk("  使能后 rx_cb_count=%u (无对端，期望 0) "
		       "rx_cb_bad_ptr=%u (期望 0)\n",
		       rx_cb_count, rx_cb_bad_ptr);
		check("无对端时没有垃圾回调（env 初始化生效）",
		      rx_cb_count == 0 && rx_cb_bad_ptr == 0, NULL);
	}

	/* ---- 7. peer_intr_set 写后回读 -------------------------- */
	printk("\n-- 7. peer_intr_set 回读（写只读寄存器会读回 0，同样有信息量）--\n");
	{
		uintptr_t peer = (uintptr_t)DT_PROP(MBOX_NODE, peer_intr_set);
		uint32_t v = *(volatile uint32_t *)peer;

		printk("  peer_intr_set @ 0x%08lx 读回 0x%08x\n",
		       (unsigned long)peer, v);
		printk("  （send 已经写过它；值/清零与否记录了寄存器是 RO 还是 R/W）\n");
	}

	/* ---- 汇总 ---------------------------------------------- */
	printk("\n=== 汇总: failures=%d ===\n", failures);
	if (failures == 0) {
		printk("记录措辞: 「E906 ch0 初始化及 FIFO 写入验证通过」\n");
		printk("⚠️ 不等于「MailBox 通了」—— 未接触对端。\n");
	} else {
		printk("有失败项：不要往下走，先看上面哪一条 FAIL。\n");
	}

	while (1) {
		k_sleep(K_SECONDS(5));
	}
}

#else
#error "请通过 Kconfig choice 选择 MBOX_MODE_PROBE 或 MBOX_MODE_SELF"
#endif
