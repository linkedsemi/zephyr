/*
 * CMU910 / lsraptor_evb — M3 第一步：UART12 接收验证
 *
 * 三个互斥构建（Kconfig choice 保证，见 ../Kconfig）：
 *   poll     —— 轮询接收，刻意【不】开中断 API
 *   irq      —— 中断接收
 *   loopback —— 内部回环分割测试（B0~B9）
 *
 * 线程模型：
 *   irq: UART ISR ─────────────┐
 *   poll: poll 线程(prio 2) ───┼─log_put(K_NO_WAIT)─▶ k_msgq ─▶ 打印线程(prio 3)
 *   心跳线程(prio 1) ──────────┘                                 ★ 唯一 printk 者
 *
 * 【接收优先级必须高于打印】：打印若压过接收，"接收→入队→唤醒打印→打印抢占
 * 接收"会让接收线程在串口输出期间完全停顿；而 RX FIFO 中断触发电平是 8 字节、
 * 触发不等于满，停在余量之外就是【硬件 FIFO 溢出】——数据在进我们的队列之前
 * 就丢了，连计数都记不到。这比软件队列溢出严重得多。
 *
 * 【但"打印不影响中断"是错的】：uart_ns16550_poll_out() 每次只发一个字符——
 * 加锁 → 自旋等 LSR.THRE → 写 THR → 解锁。本板 CONFIG_SMP 未开，k_spin_lock
 * 退化为关本核中断，所以每个字符发送时都有一段关中断的临界区。一行 84 字符
 * = 84 段这样的【短】临界区，不是整行连续关中断；最坏每段等一个字符时间
 * （@115200 约 87 µs）。测量期间解释数据时要带上这一条：若 late 与打印量
 * 相关，这是【候选原因之一】，不是"不可能"。
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/version.h>

#include "rx_log.h"

#define UART_DEV DEVICE_DT_GET(DT_CHOSEN(zephyr_console))

/* 数字小的优先级高：心跳 1 > 接收 2 > 打印 3 */
#define PRIO_HB    1
#define PRIO_RX    2
#define PRIO_PRINT 3

#define HB_PERIOD_MS  1000
#define STAT_EVERY_HB 10

#define PRINT_STACK_SIZE 4096
#define HB_STACK_SIZE    2048
#define RX_STACK_SIZE    2048

K_THREAD_STACK_DEFINE(print_stack, PRINT_STACK_SIZE);
K_THREAD_STACK_DEFINE(hb_stack, HB_STACK_SIZE);
K_THREAD_STACK_DEFINE(rx_stack, RX_STACK_SIZE);

static struct k_thread print_td, hb_td, rx_td;

static atomic_t hb_drop = ATOMIC_INIT(0);

/* uart_irq_callback_set() 的返回值，banner 里报出来。
 * -2 = 本模式不使用回调。 */
static int hook_rc = -2;

/* ---------------------------------------------------------------- 模式名 */

#if defined(CONFIG_UART12_MODE_POLL)
#define MODE_NAME  "poll"
#define MODE_UPPER "POLL"
#elif defined(CONFIG_UART12_MODE_IRQ)
#define MODE_NAME  "irq"
#define MODE_UPPER "IRQ"
#elif defined(CONFIG_UART12_MODE_LOOPBACK)
#define MODE_NAME  "loopback"
#define MODE_UPPER "LOOPBACK"
#else
#error "未选择 UART12 模式（Kconfig choice UART12_MODE）"
#endif

/* ---------------------------------------------------------------- banner */

static void banner(void)
{
	printk("\n=== CMU910 E906 bringup_uart12 (M3-A) ===\n");
	printk("board     : %s\n", CONFIG_BOARD_TARGET);
	printk("zephyr    : %s\n", KERNEL_VERSION_STRING);
	printk("mode      : %s\n", MODE_NAME);

	/* ⚠️ cfg 行证明的是"【编译时】这些宏是什么"，【不是】"运行时中断真的
	 * 使能了"——后者要靠下面的 hook 返回值、回调是否真收到数据，必要时再
	 * 读寄存器。它的价值在于：uart_irq_rx_enable() 返回 void，Kconfig 没开时
	 * 是【静默空操作】，带内没有任何错误码；把危险符号一次打出来，至少能
	 * 排除"宏根本没开"这一类失效。 */
	printk("cfg       : UART_INTERRUPT_DRIVEN=%d CONSOLE_HANDLER=%d "
	       "PRINTK_SYNC=%d INIT_STACKS=%d SMP=%d ASYNC_API=%d\n",
	       IS_ENABLED(CONFIG_UART_INTERRUPT_DRIVEN),
	       IS_ENABLED(CONFIG_CONSOLE_HANDLER),
	       IS_ENABLED(CONFIG_PRINTK_SYNC),
	       IS_ENABLED(CONFIG_INIT_STACKS),
	       IS_ENABLED(CONFIG_SMP),
	       IS_ENABLED(CONFIG_UART_ASYNC_API));

	/* ★ -ENOTSUP 与 -ENOSYS 含义完全不同，必须分开报：
	 *   -ENOTSUP = Kconfig 没开中断 API（配置问题）
	 *   -ENOSYS  = 驱动没实现该槽位（驱动问题）
	 * 混成一个"失败"会直接指错排查方向。 */
	if (hook_rc == -2) {
		printk("hook      : 不适用（%s 模式不使用回调）\n", MODE_NAME);
	} else if (hook_rc == -ENOTSUP) {
		printk("hook      : callback_set=-ENOTSUP（Kconfig 未开中断 API）\n");
	} else if (hook_rc == -ENOSYS) {
		printk("hook      : callback_set=-ENOSYS（驱动未实现该槽位）\n");
	} else {
		printk("hook      : callback_set=%d\n", hook_rc);
	}

	rx_log_print_regs();
	printk("--- 心跳含 seq/uptime/cycles，供主机毫秒时间戳对照 ---\n");
}

/* ---------------------------------------------------------------- 打印线程 */

static void print_thread(void *a, void *b, void *c)
{
	struct log_msg m;
	uint32_t hb_seen = 0;

	ARG_UNUSED(a);
	ARG_UNUSED(b);
	ARG_UNUSED(c);

	for (;;) {
		if (k_msgq_get(&log_q, &m, K_FOREVER) != 0) {
			continue;
		}
		rx_log_print_msg(&m);

		if (m.kind == LOG_KIND_HB && ++hb_seen % STAT_EVERY_HB == 0) {
			size_t unused = 0;
			size_t used;

			/* 每 10 条心跳打一次 STAT，携带【全部】验收计数器——
			 * 否则阶段 D 要判的 callback_count / sw_drop_bytes
			 * 主机根本拿不到。 */
			if (k_thread_stack_space_get(k_current_get(), &unused) != 0) {
				unused = 0;
			}
			used = PRINT_STACK_SIZE - unused;
			rx_log_print_stat((uint32_t)atomic_get(&hb_drop),
					  used, PRINT_STACK_SIZE);
		}
	}
}

/* ---------------------------------------------------------------- 心跳线程 */

static void hb_thread(void *a, void *b, void *c)
{
	int64_t next = k_uptime_get();
	int64_t late_max = 0;
	uint32_t seq = 0;

	ARG_UNUSED(a);
	ARG_UNUSED(b);
	ARG_UNUSED(c);

	for (;;) {
		int64_t deadline = next + HB_PERIOD_MS;
		struct hb_rec hb;
		int64_t late;

		/* 绝对期限：唤醒时刻固定，打印耗时不会逐轮累积成漂移 */
		k_sleep(K_TIMEOUT_ABS_MS(deadline));

		/* ★ 唤醒后【立刻】采样，然后才组记录/入队。
		 * 否则 late 会混入本行的记录格式化与串口发送耗时——
		 * 绝对期限防的是【漂移逐轮累积】，防不了这次采样时刻偏后。
		 * 采样提前后 late 只反映"唤醒时刻迟到"，语义与 M2 一致。 */
		hb.uptime = k_uptime_get();
		hb.cycles = k_cycle_get_64();

		late = hb.uptime - deadline;
		if (late < 0) {
			late = 0;
		}
		if (late > late_max) {
			late_max = late;
		}

		hb.seq       = ++seq;
		hb.late_last = late;
		hb.late_max  = late_max;

		if (!hb_log_commit(&hb)) {
			atomic_inc(&hb_drop);
		}

		next = deadline;
	}
}

/* ---------------------------------------------------------------- poll 模式 */

#if defined(CONFIG_UART12_MODE_POLL)

static void rx_poll_thread(void *a, void *b, void *c)
{
	ARG_UNUSED(a);
	ARG_UNUSED(b);
	ARG_UNUSED(c);

	for (;;) {
		uint8_t buf[RX_REC_MAX];
		uint8_t err = 0;
		int n = 0;

		/* ⚠️ poll 版【绝不能】用 uart_fifo_read()：
		 * CONFIG_UART_INTERRUPT_DRIVEN 未开时它返回 -ENOTSUP（-134，
		 * 非零【负数】），且驱动侧根本没有 #else 桩——该分支只存在于
		 * 头文件。危害不是"读到 0"，而是【把负数当字节数用】：
		 * total += n 会倒扣、for (i=0;i<n;i++) 一次都不执行。
		 * 这是本测试最危险的假阴性。
		 * uart_poll_in() 是常开 API，底层走同一个 ns16550_read_char()。 */
		while (n < (int)sizeof(buf)) {
			int e = uart_err_check(UART_DEV);

			/* e > 0：排除 0（无错）与负值（-ENOSYS 之类）。
			 * 读 LSR 会清错误位，必须在取数据【之前】采。 */
			if (e > 0) {
				err |= (uint8_t)e;
			}
			if (uart_poll_in(UART_DEV, &buf[n]) != 0) {
				break;      /* 0 = 收到字符，-1 = 无数据 */
			}
			n++;
		}

		if (n > 0) {
			rx_log_note_err(err);
			rx_log_commit((uint16_t)n, err, buf);
		}

		/* ★ 空闲时必须【真正阻塞】：本线程是抢占式优先级，而
		 * k_yield() 只让给【同优先级】线程，对更低优先级的打印线程
		 * 无效——自旋会让打印永远跑不起来。这里每轮都让出 1 ms，
		 * 保证打印线程有执行机会。
		 * 代价是持续输入下软件队列会填满并计 drop；这是【被计数、
		 * 被上报】的损失，远好过上面那种无声的硬件 FIFO 溢出。 */
		k_msleep(1);
	}
}

#endif /* CONFIG_UART12_MODE_POLL */

/* ---------------------------------------------------------------- irq 模式 */

#if defined(CONFIG_UART12_MODE_IRQ) || defined(CONFIG_UART12_MODE_LOOPBACK)

static void uart_rx_cb(const struct device *dev, void *user_data)
{
	uint8_t buf[RX_REC_MAX];

	ARG_UNUSED(user_data);

	atomic_inc(&rx_isr_count);

	/* ⚠️ 这里禁止 printk、禁止任何可能阻塞的调用。 */
	for (;;) {
		uint8_t err;
		int n;

		/* ★ 每轮【重新】调 uart_irq_update()：uart_irq_rx_ready()
		 * 读的是缓存 IIR，用陈旧值会把已处理的中断误判为持续
		 * pending，进而错误关闭 RX。
		 * 注意 uart_irq_update() 返回 1 = 成功，不是"有中断挂起"；
		 * 这里不用它的返回值做循环条件，只借它刷新缓存。 */
		(void)uart_irq_update(dev);

		/* ★ 判据必须写成 > 0，不能写 if (uart_irq_rx_ready(dev))：
		 * 中断 API 未开时它返回 -ENOTSUP，而 -ENOTSUP 非零即【真】，
		 * 会恒判"有数据"。 */
		if (uart_irq_rx_ready(dev) <= 0) {
			break;
		}

		/* 必须在取数据【之前】采错误位 */
		err = (uint8_t)uart_err_check(dev);

		n = uart_fifo_read(dev, buf, sizeof(buf));
		if (n <= 0) {
			/* "报 pending 但取不到数据"——记故障，不能默默当没事。
			 * 阶段 D 明确要求：不能关掉中断后因心跳正常就算通过。 */
			atomic_inc(&rx_isr_stall);
			break;
		}

		rx_log_note_err(err);
		rx_log_commit((uint16_t)n, err, buf);

		if (n < (int)sizeof(buf)) {
			break;      /* FIFO 已排空 */
		}
	}
}

#endif /* IRQ || LOOPBACK */

/* ---------------------------------------------------------------- loopback */

#if defined(CONFIG_UART12_MODE_LOOPBACK)

#define LOOP_BUDGET_MS    15000   /* 覆盖 L1 六例 + L2 三例的最坏情况 */
#define CLEANUP_BUDGET_MS 2000    /* 清理自带独立短预算，不复用测试预算 */
#define MCR_LOOP_BIT      0x10
#define LSR_THRE_BIT      0x20
#define LSR_TEMT_BIT      0x40
#define LOOP_TX_CHUNK     8       /* 在途字节数上限；FIFO 深度未核实，取保守值 */

#define LB_THR UART_DT_REG(UART_OFF_THR)
#define LB_MCR UART_DT_REG(UART_OFF_MCR)
#define LB_LSR UART_DT_REG(UART_OFF_LSR)

static uint32_t lb_orig_mcr;
static uint32_t lb_mcr_after;
static bool     lb_mcr_touched;
static bool     lb_rxirq_enabled;
static uint32_t lb_tx_stall;
static int64_t  lb_t0, lb_t1;

K_SEM_DEFINE(lb_sem, 0, 64);
static uint8_t lb_rx_buf[64];
static int     lb_rx_len;

/* 有上限的直接寄存器 TX。
 * ⚠️ 不能用 uart_poll_out()：它无上限自旋等 THRE，若这份 bitstream 的
 * LOOP 把发送器也停了，会【永久挂死并持锁】。 */
static int lb_tx_byte(uint8_t c, int64_t deadline)
{
	while (k_uptime_get() < deadline) {
		if (sys_read32(LB_LSR) & LSR_THRE_BIT) {
			sys_write32(c, LB_THR);
			return 0;
		}
	}
	lb_tx_stall++;
	return -1;
}

static int lb_wait_temt(int64_t deadline)
{
	while (k_uptime_get() < deadline) {
		if (sys_read32(LB_LSR) & LSR_TEMT_BIT) {
			return 0;
		}
	}
	return -1;
}

/* 限时排空 RX FIFO（残留 + banner 回环进来的字符）。 */
static void lb_drain_rx(int64_t deadline)
{
	uint8_t c;

	while (k_uptime_get() < deadline) {
		if (uart_poll_in(UART_DEV, &c) != 0) {
			break;
		}
	}
}

/* L2 专用回调：信号量只表示"有进展"，完成条件由调用方判【收齐且相符】。 */
static void lb_rx_cb(const struct device *dev, void *user_data)
{
	uint8_t buf[RX_REC_MAX];

	ARG_UNUSED(user_data);
	atomic_inc(&rx_isr_count);

	for (;;) {
		int n;

		(void)uart_irq_update(dev);
		if (uart_irq_rx_ready(dev) <= 0) {
			break;
		}
		n = uart_fifo_read(dev, buf, sizeof(buf));
		if (n <= 0) {
			atomic_inc(&rx_isr_stall);
			break;
		}
		for (int i = 0; i < n && lb_rx_len < (int)sizeof(lb_rx_buf); i++) {
			lb_rx_buf[lb_rx_len++] = buf[i];
		}
		k_sem_give(&lb_sem);
		if (n < (int)sizeof(buf)) {
			break;
		}
	}
}

/* B6 统一清理：顺序固定，每步"尽力而为 + 限时"，
 * 任何一步超时都不阻止后续步骤——尤其第 4 步不能因为第 2/3 步超时被跳过，
 * 否则板子会【永久留在回环态】。 */
static void lb_cleanup(void)
{
	int64_t deadline = k_uptime_get() + CLEANUP_BUDGET_MS;

	/* 1. 先关中断——否则残留数据会在恢复 MCR 的过程中继续触发回调 */
	if (lb_rxirq_enabled) {
		uart_irq_rx_disable(UART_DEV);
		lb_rxirq_enabled = false;
	}
	/* 2. 独立短预算等发送结束，不复用测试预算 */
	(void)lb_wait_temt(k_uptime_get() + CLEANUP_BUDGET_MS);
	/* 3. 限时排空回环期间进来的残留 */
	lb_drain_rx(deadline);
	/* 4. 恢复 MCR —— orig 已在 B0a 存好，任何路径下都有效 */
	if (lb_mcr_touched) {
		sys_write32(lb_orig_mcr, LB_MCR);
		lb_mcr_touched = false;
	}
}

static void lb_report(int l1_pass, int l2_pass, bool l1_ran, bool l2_ran)
{
	const char *v1 = !l1_ran ? "SKIP" : (l1_pass ? "PASS" : "FAIL");
	const char *v2 = !l2_ran ? "SKIP" : (l2_pass ? "PASS" : "FAIL");
	bool loop_eff = (lb_mcr_after & MCR_LOOP_BIT) != 0;

	printk("RT loop mcr_orig=%02x mcr_after=%02x t0=%lld t1=%lld "
	       "tx_stall=%u\n",
	       lb_orig_mcr & 0xff, lb_mcr_after & 0xff, lb_t0, lb_t1,
	       lb_tx_stall);
	printk("RT verdict L1=%s L2=%s mcr_loop_effective=%s\n",
	       v1, v2, loop_eff ? "YES" : "NO");

	/* ⚠️ 结论边界：内部回环【绕过】pad、输入使能、pinmux 与 FPGA 引脚引出，
	 * 验证的只是 UART IP 内部那一段。
	 *   通过 ⟹ 仅证明被回环覆盖的那段收发路径可用，【不等于】外部 RX
	 *          通路没问题——pad / 输入使能 / pinmux / FPGA 引出 / 接线 /
	 *          主机参数仍在嫌疑范围内。
	 *   失败 ⟹ 只记录现象，【不直接归因】。
	 *   mcr_after 没有 LOOP 位 ⟹ 本次结果【无效】（不是失败），
	 *          不能拿它推断任何 RX 结论。 */
	if (!loop_eff) {
		printk("RT note  本次回环结果【无效】（MCR LOOP 位不可写/未实现），"
		       "不能据此推断 RX 结论\n");
	}
}

static void loopback_run(void)
{
	static const int l1_sizes[] = {1, 8, 9, 16, 17, 32};
	static const int l2_sizes[] = {1, 8, 16};
	int64_t budget_end = k_uptime_get() + LOOP_BUDGET_MS;
	int l1_pass = 1, l2_pass = 1;
	bool l1_ran = false, l2_ran = false;

	lb_t0 = k_uptime_get();

	/* B0：先打窗口，主机据此切到【专用报告超时】。
	 * 主机对回环窗口不与普通"3 秒无 HB"规则混用，否则必然误报
	 * DEVICE_SILENT。 */
	printk("RT window_max_ms=%d\n", LOOP_BUDGET_MS);

	/* B0a：★ 在任何等待之前先存 orig —— 等待可能超时并跳到清理，
	 * 那时 orig 必须已经有效，否则清理会拿未初始化的值去恢复。 */
	lb_orig_mcr    = sys_read32(LB_MCR);
	lb_mcr_touched = false;
	lb_mcr_after   = lb_orig_mcr;

	/* B1：限时等 LSR.TEMT（发送器真正空）再切 LOOP。
	 * uart_poll_out() 返回只保证字符进了发送寄存器，不保证已从引脚发完；
	 * 不等就直接切，末尾字符会被切进回环，B3 排空时它可能还没到 RX。 */
	(void)lb_wait_temt(k_uptime_get() + CLEANUP_BUDGET_MS);

	sys_write32(lb_orig_mcr | MCR_LOOP_BIT, LB_MCR);
	lb_mcr_touched = true;
	lb_mcr_after   = sys_read32(LB_MCR);

	/* B2：LOOP 位不可写/未实现 → 直奔清理，结果记【无效】 */
	if ((lb_mcr_after & MCR_LOOP_BIT) == 0) {
		lb_t1 = k_uptime_get();
		lb_cleanup();
		lb_report(0, 0, false, false);
		return;
	}

	/* B3：排空 RX FIFO，丢掉残留 + banner 回环进来的字符 */
	lb_drain_rx(budget_end);
	rx_log_init();

	/* B4：L1 轮询阶段。★ 发/收交替，限制在途字节数 ≤ FIFO 深度——
	 * 不能"先发完 32 字节再读"，RX FIFO 深度有限，32 字节可能在开始
	 * 读取前就溢出，把【正常硬件】判成失败。n > FIFO 深度的用例验的是
	 * 【持续收发】，不是"FIFO 能暂存全部"。 */
	l1_ran = true;
	for (size_t k = 0; k < ARRAY_SIZE(l1_sizes); k++) {
		int n = l1_sizes[k];
		uint8_t got[64];
		int rx_n = 0, sent = 0, ok = 0;

		while (sent < n && k_uptime_get() < budget_end) {
			int chunk = MIN(LOOP_TX_CHUNK, n - sent);

			for (int i = 0; i < chunk; i++) {
				if (lb_tx_byte((uint8_t)(0x41 + sent + i),
					       budget_end) != 0) {
					break;
				}
			}
			sent += chunk;

			/* 立刻读回，直到本批到齐 */
			while (rx_n < sent && k_uptime_get() < budget_end) {
				uint8_t c;

				if (uart_poll_in(UART_DEV, &c) != 0) {
					continue;
				}
				if (rx_n < (int)sizeof(got)) {
					got[rx_n] = c;
				}
				rx_n++;
			}
		}

		ok = (rx_n == n);
		for (int i = 0; ok && i < n; i++) {
			if (got[i] != (uint8_t)(0x41 + i)) {
				ok = 0;
			}
		}
		if (!ok) {
			l1_pass = 0;
		}
		printk("RT L1 n=%d ok=%d rx=%d\n", n, ok, rx_n);

		lb_drain_rx(budget_end);
	}

	/* B5：L2 中断阶段 */
	l2_ran = true;
	for (size_t k = 0; k < ARRAY_SIZE(l2_sizes); k++) {
		int n = l2_sizes[k];
		int sent = 0, ok = 0;
		uint32_t isr_before;

		/* 每例开始前：清接收计数、排空 FIFO */
		lb_rx_len = 0;
		k_sem_reset(&lb_sem);
		lb_drain_rx(budget_end);

		isr_before = (uint32_t)atomic_get(&rx_isr_count);
		uart_irq_rx_enable(UART_DEV);
		lb_rxirq_enabled = true;

		while (sent < n && k_uptime_get() < budget_end) {
			int chunk = MIN(LOOP_TX_CHUNK, n - sent);

			for (int i = 0; i < chunk; i++) {
				if (lb_tx_byte((uint8_t)(0x41 + sent + i),
					       budget_end) != 0) {
					break;
				}
			}
			sent += chunk;

			/* ★ 信号量只表示"有进展"，完成条件是【收齐 n 字节且
			 * 内容相符】——循环等到完成或总超时，不能等一次
			 * k_sem_take 就收工（FIFO 阈值 8，16 字节的第一次
			 * 回调可能只读到前半段；此时若立刻关中断，会把正常的
			 * 分批接收判成失败，残留数据还会串到下一例）。 */
			while (lb_rx_len < sent && k_uptime_get() < budget_end) {
				k_sem_take(&lb_sem, K_MSEC(10));
			}
		}

		/* 本轮回合结束（含出错）后一定关中断 */
		uart_irq_rx_disable(UART_DEV);
		lb_rxirq_enabled = false;

		ok = (lb_rx_len == n);
		for (int i = 0; ok && i < n; i++) {
			if (lb_rx_buf[i] != (uint8_t)(0x41 + i)) {
				ok = 0;
			}
		}
		if (!ok) {
			l2_pass = 0;
		}
		printk("RT L2 n=%d ok=%d rx=%d isr_delta=%u\n", n, ok, lb_rx_len,
		       (uint32_t)atomic_get(&rx_isr_count) - isr_before);

		lb_drain_rx(budget_end);
	}

	lb_t1 = k_uptime_get();

	/* B6：★ 统一清理——无论前面是成功、内容错、还是超时 */
	lb_cleanup();

	/* B8：此时 console 已恢复（MCR 已还原），printk 才会真的出引脚 */
	lb_report(l1_pass, l2_pass, l1_ran, l2_ran);
}

#endif /* CONFIG_UART12_MODE_LOOPBACK */

/* ---------------------------------------------------------------- main */

int main(void)
{
	/* 回调必须在 banner 之前装好，hook 行才反映真实返回值；
	 * 驱动自己 IRQ_CONNECT（uart_ns16550.c:1848-1857），
	 * sample 不要重复注册。 */
#if defined(CONFIG_UART12_MODE_IRQ)
	hook_rc = uart_irq_callback_set(UART_DEV, uart_rx_cb);
#elif defined(CONFIG_UART12_MODE_LOOPBACK)
	hook_rc = uart_irq_callback_set(UART_DEV, lb_rx_cb);
#endif

	banner();

#if defined(CONFIG_UART12_MODE_LOOPBACK)
	/* 回环窗口内绝不打 printk：标准 16550/DW loopback 的语义是 SOUT 被
	 * 强置 1、发送移位寄存器内部接到接收移位寄存器——发送器【照常工作】，
	 * 所以 printk 不是卡住，而是【把字符打进 RX 里】，形成"打印→收到→
	 * 再打印"的自我污染。报告要等 MCR 还原之后再打（上面的 B8）。 */
	loopback_run();
#endif

	/* 生产者绝不能是 main：CONFIG_MAIN_THREAD_PRIORITY=0 是最高抢占
	 * 优先级，自旋轮询会把其它线程全饿死。main 只做初始化 + 建线程。 */
	k_thread_create(&print_td, print_stack, PRINT_STACK_SIZE,
			print_thread, NULL, NULL, NULL,
			PRIO_PRINT, 0, K_NO_WAIT);

	k_thread_create(&hb_td, hb_stack, HB_STACK_SIZE,
			hb_thread, NULL, NULL, NULL,
			PRIO_HB, 0, K_NO_WAIT);

#if defined(CONFIG_UART12_MODE_POLL)
	k_thread_create(&rx_td, rx_stack, RX_STACK_SIZE,
			rx_poll_thread, NULL, NULL, NULL,
			PRIO_RX, 0, K_NO_WAIT);
#elif defined(CONFIG_UART12_MODE_IRQ)
	uart_irq_rx_enable(UART_DEV);
#endif

	/* READY 只打印一次：主机必须已经在采集，晚了就永远等不到。 */
	printk("READY mode=%s\n", MODE_UPPER);

	return 0;
}
