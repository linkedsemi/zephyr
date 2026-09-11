/*
 * CMU910 / lsraptor_evb — M2 bring-up: timer / IRQ / k_sleep 验收
 *
 * 目的：证明 machine timer 中断真的到达 CPU、被内核处理、并按时唤醒线程。
 * M1（hello_world）只证明"能打印"——它打完就进 idle，从没睡过。
 *
 * 读法（配合主机侧带时间戳的串口工具）：
 *   取两行、其主机时间戳跨度 >= 60 秒，比较：
 *       Δuptime   = 后一行 uptime - 前一行 uptime      (ms)
 *       Δ主机时间 = 后一行主机时间戳 - 前一行主机时间戳 (ms)
 *       误差 = |Δuptime - Δ主机时间| / Δ主机时间       应 < 2%
 *
 *   为什么必须用主机时间：uptime 是由 CONFIG_SYS_CLOCK_HW_CYCLES_PER_SEC
 *   换算出来的，内部自洽，自证不了任何事。
 *   而 cycles 是原始计数（k_cycle_get_64() 直接返回 mtime()，divider=0），
 *   不受该配置影响，可用来独立推算真实频率：
 *       F_mtime_Hz = 1000 * Δcycles / Δ主机时间_ms      ← 注意单位，否则差 1000 倍
 *
 * 测量期间禁止调试暂停、单步、挂 timer ISR 断点——会污染时间测量。
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>
#include <zephyr/version.h>

int main(void)
{
	int64_t next_ms;
	int64_t t_report;
	int64_t late_total = 0;
	uint32_t seq = 0;

	printk("\n=== CMU910 E906 bringup_tick (M2) ===\n");
	printk("board     : %s\n", CONFIG_BOARD_TARGET);
	printk("zephyr    : %s\n", KERNEL_VERSION_STRING);
	printk("hw cycles : %d Hz\n", CONFIG_SYS_CLOCK_HW_CYCLES_PER_SEC);
	printk("ticks/sec : %d\n", CONFIG_SYS_CLOCK_TICKS_PER_SEC);
	printk("--- 用主机时间戳对照两行之间的 uptime/cycles 增量 ---\n");

	/*
	 * 期限起点必须取当前 uptime，不能写死 0：启动信息打印与 main 断点
	 * 暂停都会耗掉时间，写死 0 会让前几个期限落在过去，一上来就疯狂
	 * 补打，把初始观测搅乱。
	 */
	next_ms = k_uptime_get();
	t_report = next_ms;

	while (1) {
		int64_t deadline = next_ms + 1000;
		int64_t uptime;
		uint64_t cycles;

		/* 绝对期限：唤醒时刻固定，打印耗时不会逐轮累积成漂移 */
		k_sleep(K_TIMEOUT_ABS_MS(deadline));

		uptime = k_uptime_get();
		cycles = k_cycle_get_64();

		if (uptime > deadline) {
			late_total += uptime - deadline;
		}
		next_ms = deadline;

		/*
		 * 每行都打全 seq/uptime/cycles——三列齐全才能让任意两行与
		 * 主机时间戳一一对应；只在小结行输出会让对照点太稀疏。
		 */
		if (++seq % 10 == 0) {
			printk("seq=%u uptime=%lld ms cycles=%llu  (+%lld ms / 10, late=%lld)\n",
			       seq, uptime, cycles, uptime - t_report, late_total);
			t_report = uptime;
		} else {
			printk("seq=%u uptime=%lld ms cycles=%llu\n",
			       seq, uptime, cycles);
		}
	}

	return 0;
}
