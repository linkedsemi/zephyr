/*
 * CMU910 / lsraptor_evb — M3 UART12 接收验证：三版共用层实现
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "rx_log.h"

#include <zephyr/sys/printk.h>
#include <zephyr/drivers/uart.h>

/*
 * 队列形态天然匹配记录：要么整条要么没有，消费者读不到半条记录——
 * 正是本测试最不能容忍的错误。不用自写环形缓冲。
 * 多生产者安全（poll 线程 / ISR / 心跳线程），ISR 里 K_NO_WAIT 明确支持。
 */
K_MSGQ_DEFINE(log_q, sizeof(struct log_msg), LOG_Q_DEPTH, 4);

atomic_t rx_total     = ATOMIC_INIT(0);
atomic_t rx_records   = ATOMIC_INIT(0);
atomic_t rx_drop_recs = ATOMIC_INIT(0);
atomic_t rx_isr_count = ATOMIC_INIT(0);
atomic_t rx_isr_stall = ATOMIC_INIT(0);
atomic_t rx_err_oe    = ATOMIC_INIT(0);
atomic_t rx_err_pe    = ATOMIC_INIT(0);
atomic_t rx_err_fe    = ATOMIC_INIT(0);
atomic_t rx_err_bi    = ATOMIC_INIT(0);

/* 记录序号。与 rx_records 的区别是刻意的：seq 每【取走一批】就自增，
 * 含被队列丢弃的那些；records 只统计真正入队的。这样主机看到 seq 跳号
 * 与 total 缺口两个信号可以互相印证。 */
static atomic_t rx_seq = ATOMIC_INIT(0);

void rx_log_init(void)
{
	k_msgq_purge(&log_q);
	atomic_set(&rx_total, 0);
	atomic_set(&rx_records, 0);
	atomic_set(&rx_drop_recs, 0);
	atomic_set(&rx_isr_count, 0);
	atomic_set(&rx_isr_stall, 0);
	atomic_set(&rx_err_oe, 0);
	atomic_set(&rx_err_pe, 0);
	atomic_set(&rx_err_fe, 0);
	atomic_set(&rx_err_bi, 0);
	atomic_set(&rx_seq, 0);
}

void rx_log_note_err(uint8_t uart_err)
{
	if (uart_err & UART_ERROR_OVERRUN) {
		atomic_inc(&rx_err_oe);
	}
	if (uart_err & UART_ERROR_PARITY) {
		atomic_inc(&rx_err_pe);
	}
	if (uart_err & UART_ERROR_FRAMING) {
		atomic_inc(&rx_err_fe);
	}
	/* ⚠️ 是 UART_BREAK，不是 UART_ERROR_BREAK —— Zephyr 的
	 * uart_rx_stop_reason (uart.h:49-76) 里只有 break 这一个不带
	 * ERROR_ 前缀，其余三个都带。写错会直接编译失败（不是静默）。 */
	if (uart_err & UART_BREAK) {
		atomic_inc(&rx_err_bi);
	}
}

bool rx_log_commit(uint16_t len, uint8_t err, const uint8_t *data)
{
	struct log_msg m;

	if (len == 0) {
		return true;
	}
	if (len > RX_REC_MAX) {
		len = RX_REC_MAX;      /* 生产者不该传超长；夹住而不是越界写 */
	}

	/* ★ 先记账：字节已出 FIFO，无论能否入队都必须计入 total */
	m.kind       = LOG_KIND_RX;
	m.u.rx.seq   = (uint32_t)atomic_inc(&rx_seq) + 1u;
	m.u.rx.total = (uint32_t)atomic_add(&rx_total, len) + len;
	m.u.rx.t_ms  = (uint32_t)k_uptime_get();
	m.u.rx.len   = len;
	m.u.rx.err   = err;
	for (uint16_t i = 0; i < len; i++) {
		m.u.rx.data[i] = data[i];
	}

	if (k_msgq_put(&log_q, &m, K_NO_WAIT) == 0) {
		atomic_inc(&rx_records);
		return true;
	}
	atomic_inc(&rx_drop_recs);     /* 队列满必须计数，不静默丢弃 */
	return false;
}

bool hb_log_commit(const struct hb_rec *hb)
{
	struct log_msg m;

	m.kind  = LOG_KIND_HB;
	m.u.hb  = *hb;
	return k_msgq_put(&log_q, &m, K_NO_WAIT) == 0;
}

void rx_log_print_msg(const struct log_msg *m)
{
	if (m->kind == LOG_KIND_HB) {
		/* HB 行带 seq/uptime/cycles 三列，供主机毫秒时间戳对照。
		 * late_last / late_max 只反映【唤醒时刻】迟到，
		 * 不含本行的格式化与串口发送耗时。 */
		printk("HB seq=%u uptime=%lld ms cycles=%llu "
		       "late_last=%lld late_max=%lld\n",
		       m->u.hb.seq, m->u.hb.uptime, m->u.hb.cycles,
		       m->u.hb.late_last, m->u.hb.late_max);
		return;
	}

	/* 十六进制【带长度】：%s 遇 0x00 截断、要求 NUL 结尾（对定长 buffer
	 * 是越界读），payload 里的 0x0A/0x0D 还会把一行劈成两行。
	 * hex 是定长可预测的：len=n ⟺ 后面正好 2n 个字符。 */
	printk("RX seq=%u total=%u len=%u err=%02x t=%u d=",
	       m->u.rx.seq, m->u.rx.total, m->u.rx.len, m->u.rx.err,
	       m->u.rx.t_ms);
	for (uint16_t i = 0; i < m->u.rx.len; i++) {
		printk("%02x", m->u.rx.data[i]);
	}
	printk("\n");
}

void rx_log_print_stat(uint32_t hb_drop, size_t stack_used, size_t stack_size)
{
	/* ⚠️ 各计数器是【不同瞬间】的快照，不构成原子元组；
	 *    权威对齐锚点始终是 RX 行的 total。 */
	printk("STAT rx_bytes=%u rx_rec=%u isr=%u drop=%u hb_drop=%u "
	       "err_oe=%u err_pe=%u err_fe=%u err_bi=%u isr_stall=%u "
	       "stack_out=%u/%u\n",
	       (uint32_t)atomic_get(&rx_total),
	       (uint32_t)atomic_get(&rx_records),
	       (uint32_t)atomic_get(&rx_isr_count),
	       (uint32_t)atomic_get(&rx_drop_recs),
	       hb_drop,
	       (uint32_t)atomic_get(&rx_err_oe),
	       (uint32_t)atomic_get(&rx_err_pe),
	       (uint32_t)atomic_get(&rx_err_fe),
	       (uint32_t)atomic_get(&rx_err_bi),
	       (uint32_t)atomic_get(&rx_isr_stall),
	       (uint32_t)stack_used, (uint32_t)stack_size);
}

/* ---------------------------------------------------------------- 寄存器事实
 *
 * MCR 地址从 DT 推导，不硬编码：REG_MDC = 0x04（uart_ns16550.c:101），
 * reg-shift=2 → reg_interval=4 → MCR = base + 0x10 = 0x9600e010。
 *
 * ⚠️ 这里【只】打印编译期/DT 推导的值，运行时【不读】任何 UART 寄存器：
 *    读 RBR 会取走数据，读 IIR/LSR 可能改变状态——寄存器诊断必须单独开一轮，
 *    不能与正式验收混在一起。
 */

void rx_log_print_regs(void)
{
	printk("uart      : %s base=0x%08x reg_shift=%u reg_interval=%u irq=%u\n",
	       DT_NODE_FULL_NAME(UART_DT_NODE), (uint32_t)UART_DT_BASE,
	       (uint32_t)UART_DT_RSHIFT, (uint32_t)UART_DT_RINTV,
	       (uint32_t)DT_IRQN(UART_DT_NODE));
	printk("uart regs : MCR=0x%08x LSR=0x%08x IER=0x%08x FCR=0x%08x "
	       "LCR=0x%08x clock-frequency=%u\n",
	       (uint32_t)UART_DT_REG(UART_OFF_MCR),
	       (uint32_t)UART_DT_REG(UART_OFF_LSR),
	       (uint32_t)UART_DT_REG(UART_OFF_IER),
	       (uint32_t)UART_DT_REG(UART_OFF_FCR),
	       (uint32_t)UART_DT_REG(UART_OFF_LCR),
	       (uint32_t)DT_PROP(UART_DT_NODE, clock_frequency));
	printk("rec/queue : rx_rec_max=%u q_depth=%u sizeof(msg)=%u\n",
	       (uint32_t)RX_REC_MAX, (uint32_t)LOG_Q_DEPTH,
	       (uint32_t)sizeof(struct log_msg));
}
