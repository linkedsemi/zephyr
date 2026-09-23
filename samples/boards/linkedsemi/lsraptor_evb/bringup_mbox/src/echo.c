/*
 * CMU910 / lsraptor_evb -- Mailbox transport echo for C908 bring-up.
 *
 * C908 places exactly four bytes in its TX FIFO. E906 consumes the item,
 * copies it before releasing the RX slot, then a worker sends the same four
 * bytes through E906 TX. The C908 test client compares its RX bytes against
 * its original TX bytes. No KCS protocol, framing, or business client is
 * involved in this image.
 */

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/mbox.h>
#include <zephyr/drivers/misc/linkedsemi/mbox_linkedsemi.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/printk.h>
#include <zephyr/sys/util.h>

#include <fifo.h>
#include <stddef.h>
#include <string.h>

#define REG_SOFT1_E906       0x013001fcUL
#define REG_SOFT1_C908       0x605002c8UL
#define IRQ_SOFT1_C908       117U

#define MBOX_NODE             DT_NODELABEL(mbox)
#define CONSUMER_NODE         DT_NODELABEL(mbox_consumer_kcs)
#define ECHO_CHANNEL          DT_PHA_BY_IDX(CONSUMER_NODE, mboxes, 0, channel)
#define ECHO_WIDTH            DT_PHA_BY_IDX(CONSUMER_NODE, mboxes, 0, tx_fifo_width)
#define ECHO_DEPTH            DT_PHA_BY_IDX(CONSUMER_NODE, mboxes, 0, tx_fifo_depth)
#define ECHO_ENV_BYTES        sizeof(struct fifo_env)
#define ECHO_FIFO_BYTES       (ECHO_ENV_BYTES + ECHO_WIDTH * ECHO_DEPTH)
#define ECHO_MBOX_BYTES       0xc0U
#define ECHO_QUEUE_DEPTH      16U
#define ECHO_RETRY_MS         10U
#define ECHO_REPORT_MS        5000U
#define ECHO_TX_FULL_WARN     100U

/* linker symbols for zephyr,memory-region = "MBOX" */
extern char __MBOX_start[];
extern char __MBOX_end[];

BUILD_ASSERT(ECHO_CHANNEL == 0, "echo sample must use ch0");
BUILD_ASSERT(ECHO_WIDTH == 4, "echo sample uses fixed 4-byte messages");
BUILD_ASSERT(ECHO_DEPTH == 3, "echo sample expects FIFO depth three");
BUILD_ASSERT(sizeof(struct fifo_env) == 12, "shared fifo_env ABI must be 12 bytes");
BUILD_ASSERT(offsetof(struct fifo_env, buf) == 0, "fifo_env.buf ABI mismatch");
BUILD_ASSERT(offsetof(struct fifo_env, rd_idx) == 4, "fifo_env.rd_idx ABI mismatch");
BUILD_ASSERT(offsetof(struct fifo_env, wr_idx) == 6, "fifo_env.wr_idx ABI mismatch");
BUILD_ASSERT(offsetof(struct fifo_env, length) == 8, "fifo_env.length ABI mismatch");
BUILD_ASSERT(offsetof(struct fifo_env, item_size) == 10, "fifo_env.item_size ABI mismatch");
BUILD_ASSERT(DT_PROP(MBOX_NODE, tx_fifo_first) == 0,
	     "echo requires E906 RX FIFO first");
BUILD_ASSERT(DT_IRQN(MBOX_NODE) == IRQ_SOFT1_C908,
	     "echo requires CLIC117 / soft1_c908");
BUILD_ASSERT(DT_PROP(MBOX_NODE, intr_clr) == REG_SOFT1_C908,
	     "echo requires soft1_c908 clear register");
BUILD_ASSERT(DT_PROP(MBOX_NODE, peer_intr_set) == REG_SOFT1_E906,
	     "echo requires soft1_e906 peer register");

struct echo_frame {
	uint8_t bytes[ECHO_WIDTH];
};

K_MSGQ_DEFINE(echo_queue, sizeof(struct echo_frame), ECHO_QUEUE_DEPTH, 4);
K_SEM_DEFINE(echo_sem, 0, K_SEM_MAX_LIMIT);

static const struct mbox_dt_spec echo_chan = MBOX_DT_SPEC_GET(CONSUMER_NODE, mbox);

static atomic_t echo_ready = ATOMIC_INIT(0);
static atomic_t echo_rx_count = ATOMIC_INIT(0);
static atomic_t echo_tx_count = ATOMIC_INIT(0);
static atomic_t echo_rx_invalid = ATOMIC_INIT(0);
static atomic_t echo_queue_overflow = ATOMIC_INIT(0);
static atomic_t echo_tx_full_retries = ATOMIC_INIT(0);
static atomic_t echo_tx_errors = ATOMIC_INIT(0);
static atomic_t echo_first_error = ATOMIC_INIT(0);

static uintptr_t echo_rx_env_addr(void)
{
	/* tx_fifo_first=0: E906 RX is first and overlaps C908 TX. */
	return (uintptr_t)__MBOX_start;
}

static uintptr_t echo_tx_env_addr(void)
{
	return echo_rx_env_addr() + ECHO_FIFO_BYTES;
}

static uint32_t echo_read_mhcr(void)
{
	uint32_t value;

	__asm__ volatile ("csrr %0, mhcr" : "=r"(value));
	return value;
}

static bool echo_rx_data_ptr_valid(const void *data)
{
	uintptr_t p = (uintptr_t)data;
	uintptr_t first = echo_rx_env_addr() + ECHO_ENV_BYTES;
	uintptr_t end = first + ECHO_WIDTH * ECHO_DEPTH;

	return p >= first && p + ECHO_WIDTH <= end &&
	       ((p - first) % ECHO_WIDTH) == 0;
}

static void echo_note_first_error(int error)
{
	(void)atomic_cas(&echo_first_error, 0, error);
}

static uintptr_t echo_init_one_env(uintptr_t p, uint16_t width, uint16_t depth)
{
	struct fifo_env *env = (struct fifo_env *)p;

	env->buf = (void *)(p + sizeof(*env));
	env->rd_idx = 0;
	env->wr_idx = 0;
	env->length = depth;
	env->item_size = width;

	return p + sizeof(*env) + (size_t)width * depth;
}

/*
 * Linux always advances through all seven TX/RX pairs. The echo overlay
 * declares ch1..ch6 as 0x0 placeholders, retaining their env headers.
 */
static int echo_mbox_region_init(void)
{
	uintptr_t p = (uintptr_t)__MBOX_start;

	for (uint8_t channel = 0; channel < 7; channel++) {
		uint16_t width = channel == ECHO_CHANNEL ? ECHO_WIDTH : 0;
		uint16_t depth = channel == ECHO_CHANNEL ? ECHO_DEPTH : 0;

		p = echo_init_one_env(p, width, depth); /* local RX / peer TX */
		p = echo_init_one_env(p, width, depth); /* local TX / peer RX */
	}

	return p == (uintptr_t)__MBOX_start + ECHO_MBOX_BYTES ? 0 : -EINVAL;
}

SYS_INIT(echo_mbox_region_init, PRE_KERNEL_1, 0);

static void echo_mbox_rx(const struct device *dev, mbox_channel_id_t channel,
			 void *user_data, struct mbox_msg *msg)
{
	struct echo_frame frame;

	ARG_UNUSED(dev);
	ARG_UNUSED(user_data);

	if (atomic_get(&echo_ready) != 1 || channel != ECHO_CHANNEL ||
	    msg == NULL || msg->size != ECHO_WIDTH ||
	    !echo_rx_data_ptr_valid(msg->data)) {
		atomic_inc(&echo_rx_invalid);
		echo_note_first_error(-EINVAL);
		return;
	}

	/* The MBOX driver advances shared rd_idx after this callback returns. */
	memcpy(frame.bytes, msg->data, sizeof(frame.bytes));
	if (k_msgq_put(&echo_queue, &frame, K_NO_WAIT) != 0) {
		atomic_inc(&echo_queue_overflow);
		echo_note_first_error(-ENOBUFS);
		return;
	}

	atomic_inc(&echo_rx_count);
	k_sem_give(&echo_sem);
}

static void echo_worker(void)
{
	struct echo_frame frame;
	uint32_t full_streak = 0;

	while (true) {
		struct mbox_msg msg;
		int ret;

		k_sem_take(&echo_sem, K_FOREVER);
		if (k_msgq_get(&echo_queue, &frame, K_NO_WAIT) != 0) {
			continue;
		}

		msg.data = frame.bytes;
		msg.size = sizeof(frame.bytes);
		for (;;) {
			ret = mbox_send_dt(&echo_chan, &msg);
			if (ret == 0) {
				atomic_inc(&echo_tx_count);
				full_streak = 0;
				break;
			}
			if (ret == -ENOSPC) {
				atomic_inc(&echo_tx_full_retries);
				if (++full_streak == ECHO_TX_FULL_WARN) {
					printk("ECHO_TX_FULL retries=%d pending=%02x%02x%02x%02x\n",
					       (int)atomic_get(&echo_tx_full_retries),
					       frame.bytes[0], frame.bytes[1],
					       frame.bytes[2], frame.bytes[3]);
				}
				k_sleep(K_MSEC(ECHO_RETRY_MS));
				continue;
			}

			atomic_inc(&echo_tx_errors);
			echo_note_first_error(ret);
			printk("ECHO_TX_ERROR ret=%d data=%02x%02x%02x%02x\n", ret,
			       frame.bytes[0], frame.bytes[1], frame.bytes[2], frame.bytes[3]);
			break;
		}
	}
}

K_THREAD_DEFINE(echo_worker_tid, 1024, echo_worker, NULL, NULL, NULL, 3, 0, 0);

static void echo_print_snapshot(void)
{
	const struct fifo_env *rx = (const struct fifo_env *)echo_rx_env_addr();
	const struct fifo_env *tx = (const struct fifo_env *)echo_tx_env_addr();

	printk("ECHO_STAT rx=%d tx=%d q=%u invalid=%d overflow=%d full_retry=%d "
	       "tx_error=%d first_error=%d rx{rd=%u wr=%u len=%u item=%u} "
	       "tx{rd=%u wr=%u len=%u item=%u} soft1_e906=%08x soft1_c908=%08x\n",
	       (int)atomic_get(&echo_rx_count), (int)atomic_get(&echo_tx_count),
	       k_msgq_num_used_get(&echo_queue), (int)atomic_get(&echo_rx_invalid),
	       (int)atomic_get(&echo_queue_overflow),
	       (int)atomic_get(&echo_tx_full_retries), (int)atomic_get(&echo_tx_errors),
	       (int)atomic_get(&echo_first_error),
	       rx->rd_idx, rx->wr_idx, rx->length, rx->item_size,
	       tx->rd_idx, tx->wr_idx, tx->length, tx->item_size,
	       *(volatile uint32_t *)REG_SOFT1_E906,
	       *(volatile uint32_t *)REG_SOFT1_C908);
}

int main(void)
{
	const struct fifo_env *rx = (const struct fifo_env *)echo_rx_env_addr();
	const struct fifo_env *tx = (const struct fifo_env *)echo_tx_env_addr();
	uint32_t mhcr;
	int ret;

	printk("\n=== CMU910 E906 bringup_mbox [echo] ===\n");
	printk("ch0 raw 4-byte echo only; this is not KCS protocol validation.\n");
	printk("layout: C908-TX/E906-RX env=0x%08lx data=0x%08lx; "
	       "C908-RX/E906-TX env=0x%08lx data=0x%08lx\n",
	       (unsigned long)echo_rx_env_addr(),
	       (unsigned long)(echo_rx_env_addr() + ECHO_ENV_BYTES),
	       (unsigned long)echo_tx_env_addr(),
	       (unsigned long)(echo_tx_env_addr() + ECHO_ENV_BYTES));

	if ((uintptr_t)__MBOX_end - (uintptr_t)__MBOX_start != ECHO_MBOX_BYTES ||
	    rx->length != ECHO_DEPTH || rx->item_size != ECHO_WIDTH ||
	    tx->length != ECHO_DEPTH || tx->item_size != ECHO_WIDTH ||
	    rx->rd_idx != 0 || rx->wr_idx != 0 || tx->rd_idx != 0 || tx->wr_idx != 0 ||
	    (uintptr_t)rx->buf != echo_rx_env_addr() + ECHO_ENV_BYTES ||
	    (uintptr_t)tx->buf != echo_tx_env_addr() + ECHO_ENV_BYTES) {
		printk("ECHO_INIT_FAIL section/env mismatch; do not start C908 test.\n");
		return 0;
	}

	/* Establish an idle soft1 state before either side begins the test. */
	*(volatile uint32_t *)REG_SOFT1_C908 = 0;
	*(volatile uint32_t *)REG_SOFT1_E906 = 0;

	ret = mbox_register_callback_dt(&echo_chan, echo_mbox_rx, NULL);
	if (ret != 0) {
		printk("ECHO_INIT_FAIL mbox_register_callback_dt=%d\n", ret);
		return 0;
	}

	atomic_set(&echo_ready, 1);
	ret = mbox_set_enabled_dt(&echo_chan, true);
	if (ret != 0) {
		atomic_set(&echo_ready, 0);
		printk("ECHO_INIT_FAIL mbox_set_enabled_dt=%d\n", ret);
		return 0;
	}

	mhcr = echo_read_mhcr();

	printk("ECHO_READY irq=%u clear=0x%08lx notify=0x%08lx mbox_bytes=%u "
	       "mhcr=0x%08x dcache=%u\n",
	       (unsigned)DT_IRQN(MBOX_NODE), (unsigned long)REG_SOFT1_C908,
	       (unsigned long)REG_SOFT1_E906, ECHO_MBOX_BYTES, mhcr,
	       (mhcr >> 1) & 1U);
	while (true) {
		k_sleep(K_MSEC(ECHO_REPORT_MS));
		echo_print_snapshot();
	}
}
