/*
 * CMU910 / lsraptor_evb — M3 UART12 接收验证：三版（poll/irq/loopback）共用层
 *
 * 线程模型（对应 M3_PLAN.md 的设计图）：
 *
 *   irq: UART ISR ─────────────┐
 *   poll: poll 线程(prio 2) ───┼─log_put(K_NO_WAIT)─▶ k_msgq ─▶ 打印线程(prio 3)
 *   心跳线程(prio 1) ──────────┘                                 ★ 全系统唯一 printk 者
 *
 * 【单一队列】是所有生产者共用的：这样"谁先谁后"有确定顺序，
 * 且队列满这件事只有一个地方要记。
 *
 * 为什么打印必须唯一（两条硬理由）：
 *   1. 打印不能压过接收：打印优先级若高于接收，接收线程会在串口输出期间
 *      完全停顿；而 RX FIFO 中断触发电平是 8 字节、触发不等于满——
 *      停在 8 字节余量之外就是【硬件 FIFO 溢出】，数据在进我们的队列之前
 *      就丢了，连计数都记不到。这比软件队列溢出严重得多。
 *   2. 当前配置 CONFIG_PRINTK_SYNC 未开（它只针对 SMP），vprintk 里没有
 *      行级锁，两个线程同时 printk 会【按字符交错】。一条 RX 行被心跳插断后，
 *      主机会算出错的 len/total → 可能【假通过】，比假失败危险得多。
 *
 * ISR 里禁止 printk、禁止任何可能阻塞的调用 —— 本层的生产者路径不含 printk。
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef BRINGUP_UART12_RX_LOG_H
#define BRINGUP_UART12_RX_LOG_H

#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>

/* 单条 RX 记录最多带的字节数。满记录时一行约 84 字符，
 * 相对原始数据膨胀 5.25 倍 —— 这是打印带宽估算的输入。 */
#define RX_REC_MAX 16

/* 队列深度。满则计数，绝不静默丢弃。 */
#define LOG_Q_DEPTH 16

#define LOG_KIND_RX 1
#define LOG_KIND_HB 2

struct rx_rec {
	uint32_t seq;              /* 记录序号：每从 FIFO 取走一批就 +1 */
	uint32_t total;            /* 【本条之后】的累计收到字节数——主机对齐锚点 */
	uint32_t t_ms;             /* 设备侧 uptime，仅供参考 */
	uint16_t len;              /* 0 < len <= RX_REC_MAX */
	uint8_t err;               /* UART_ERROR_* 位掩码，取数据【之前】采 */
	uint8_t data[RX_REC_MAX];
};

struct hb_rec {
	uint32_t seq;
	int64_t uptime;            /* 唤醒后【立刻】采样，不含格式化/发送耗时 */
	uint64_t cycles;
	int64_t late_last;         /* 本次唤醒迟到量（只反映唤醒时刻） */
	int64_t late_max;
};

struct log_msg {
	uint8_t kind;
	union {
		struct rx_rec rx;
		struct hb_rec hb;
	} u;
};

/* ---- 跨上下文计数：一律 atomic ---- */
extern atomic_t rx_total;      /* 累计收到字节（权威对齐锚点） */
extern atomic_t rx_records;    /* 已成功入队的 RX 记录条数 */
extern atomic_t rx_drop_recs;  /* 因队列满丢弃的 RX 记录条数 */
extern atomic_t rx_isr_count;  /* 中断回调进入次数（irq/loopback 版） */
extern atomic_t rx_isr_stall;  /* "报 pending 但取不到数据"的次数 */
extern atomic_t rx_err_oe, rx_err_pe, rx_err_fe, rx_err_bi;

extern struct k_msgq log_q;

void rx_log_init(void);

/*
 * 生产者（poll 线程 / UART ISR）调用，把刚从 FIFO 取走的一批字节入库。
 *
 * 顺序是硬要求：【先记账再入队】。字节已经出了 FIFO，无论能否入队都必须
 * 计入 total —— 否则 total 就不再是"设备实际收到多少"的忠实记录，
 * 主机的对齐会跟着错，且错得看不出来。
 *
 * 返回 false 表示队列满，该记录已被丢弃并计入 rx_drop_recs。
 */
bool rx_log_commit(uint16_t len, uint8_t err, const uint8_t *data);

/* 心跳线程调用：唤醒后已采好样，组记录入队。返回 false = 队列满。 */
bool hb_log_commit(const struct hb_rec *hb);

/* 记录一条错误掩码（UART_ERROR_*）。
 * ⚠️ 必须在【取数据之前】调用 uart_err_check() 拿到它：读 LSR 会清错误位，
 *    且驱动逐字符读 LSR，放到后面取永远是 0。
 *    若 err 恒为 00 却怀疑有错，先怀疑取位顺序，而不是先断定没有错误。 */
void rx_log_note_err(uint8_t uart_err);

/* ---- 以下由【全系统唯一 printk 者】调用 ---- */
void rx_log_print_msg(const struct log_msg *m);
void rx_log_print_stat(uint32_t hb_drop, size_t stack_used, size_t stack_size);

/* banner 用：打印从 DT 推导的 UART 事实供核对（不读任何运行时寄存器） */
void rx_log_print_regs(void);

/* ---- 从 DT 推导的寄存器地址，三版共用（不硬编码） ----
 * MCR 地址：REG_MDC = 0x04（uart_ns16550.c:101），reg-shift=2
 * → reg_interval=4 → MCR = base + 0x10 = 0x9600e010。 */
#define UART_DT_NODE   DT_CHOSEN(zephyr_console)
#define UART_DT_BASE   DT_REG_ADDR(UART_DT_NODE)
#define UART_DT_RSHIFT DT_PROP(UART_DT_NODE, reg_shift)
#define UART_DT_RINTV  (1u << UART_DT_RSHIFT)
#define UART_DT_REG(off) (UART_DT_BASE + ((off) * UART_DT_RINTV))

#define UART_OFF_THR 0x00
#define UART_OFF_IER 0x01
#define UART_OFF_FCR 0x02
#define UART_OFF_LCR 0x03
#define UART_OFF_MCR 0x04
#define UART_OFF_LSR 0x05

#endif /* BRINGUP_UART12_RX_LOG_H */
