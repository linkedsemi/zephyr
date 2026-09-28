/*
 * CMU910 / lsraptor_evb -- raw Mailbox echo for C908 bring-up.
 *
 * The transport geometry is frozen by "CMU910 Mailbox 核间通信设计文档.md"
 * section 4.1.  C908 writes one item to any enabled TX FIFO; E906 copies the
 * exact item before releasing the RX slot and sends it through the matching
 * E906 TX FIFO.  ch2 is drained without a raw echo reply at the C908 team's
 * request, while retaining its 8B x 16 layout. ch4 remains the 0x0
 * reservation and is never sent.
 *
 * This image validates transport only.  It does not run KCS, VUART, MMBI,
 * VW, Port80, or SSIF production protocols.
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

#define MBOX_NODE            DT_NODELABEL(mbox)
#define ECHO_CH0_NODE        DT_NODELABEL(mbox_consumer_kcs)
#define ECHO_CH1_NODE        DT_NODELABEL(mbox_consumer_echo_ch1)
#define ECHO_CH2_NODE        DT_NODELABEL(mbox_consumer_echo_ch2)
#define ECHO_CH3_NODE        DT_NODELABEL(mbox_consumer_echo_ch3)
#define ECHO_CH4_NODE        DT_NODELABEL(mbox_consumer_echo_ch4)
#define ECHO_CH5_NODE        DT_NODELABEL(mbox_consumer_echo_ch5)
#define ECHO_CH6_NODE        DT_NODELABEL(mbox_consumer_echo_ch6)

#define ECHO_CHANNEL_COUNT   7U
#define ECHO_MMBI_CHANNEL    2U
#define ECHO_ENV_BYTES       sizeof(struct fifo_env)
#define ECHO_MBOX_BYTES      0x708U
#define ECHO_MAX_WIDTH       64U
#define ECHO_QUEUE_DEPTH     64U
#define ECHO_RETRY_MS        10U
#define ECHO_REPORT_MS       60000U

#define ECHO_CHANNEL_ID(node) \
	DT_PHA_BY_IDX(node, mboxes, 0, channel)
#define ECHO_TX_WIDTH(node) \
	DT_PHA_BY_IDX(node, mboxes, 0, tx_fifo_width)
#define ECHO_TX_DEPTH(node) \
	DT_PHA_BY_IDX(node, mboxes, 0, tx_fifo_depth)
#define ECHO_RX_WIDTH(node) \
	DT_PHA_BY_IDX(node, mboxes, 0, rx_fifo_width)
#define ECHO_RX_DEPTH(node) \
	DT_PHA_BY_IDX(node, mboxes, 0, rx_fifo_depth)

/* linker symbols for zephyr,memory-region = "MBOX" */
extern char __MBOX_start[];
extern char __MBOX_end[];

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

#define ECHO_CHANNEL_CONTRACT(node, id, width, depth) \
	BUILD_ASSERT(ECHO_CHANNEL_ID(node) == id, "echo channel id mismatch"); \
	BUILD_ASSERT(ECHO_TX_WIDTH(node) == width, "echo TX width mismatch"); \
	BUILD_ASSERT(ECHO_TX_DEPTH(node) == depth, "echo TX depth mismatch"); \
	BUILD_ASSERT(ECHO_RX_WIDTH(node) == width, "echo RX width mismatch"); \
	BUILD_ASSERT(ECHO_RX_DEPTH(node) == depth, "echo RX depth mismatch")

ECHO_CHANNEL_CONTRACT(ECHO_CH0_NODE, 0, 4, 3);
ECHO_CHANNEL_CONTRACT(ECHO_CH1_NODE, 1, 8, 3);
ECHO_CHANNEL_CONTRACT(ECHO_CH2_NODE, 2, 8, 16);
ECHO_CHANNEL_CONTRACT(ECHO_CH3_NODE, 3, 4, 3);
ECHO_CHANNEL_CONTRACT(ECHO_CH4_NODE, 4, 0, 0);
ECHO_CHANNEL_CONTRACT(ECHO_CH5_NODE, 5, 8, 16);
ECHO_CHANNEL_CONTRACT(ECHO_CH6_NODE, 6, 64, 8);
BUILD_ASSERT(ECHO_TX_WIDTH(ECHO_CH6_NODE) == ECHO_MAX_WIDTH,
	     "echo frame size must cover the largest channel");

struct echo_frame {
	uint32_t channel;
	uint32_t size;
	uint8_t bytes[ECHO_MAX_WIDTH];
};

struct echo_channel {
	const struct mbox_dt_spec *spec;
	uint16_t width;
	uint16_t depth;
};

K_MSGQ_DEFINE(echo_queue, sizeof(struct echo_frame), ECHO_QUEUE_DEPTH, 4);
K_SEM_DEFINE(echo_sem, 0, K_SEM_MAX_LIMIT);

static const struct mbox_dt_spec echo_mbox_ch0 = MBOX_DT_SPEC_GET(ECHO_CH0_NODE, mbox);
static const struct mbox_dt_spec echo_mbox_ch1 = MBOX_DT_SPEC_GET(ECHO_CH1_NODE, mbox);
static const struct mbox_dt_spec echo_mbox_ch2 = MBOX_DT_SPEC_GET(ECHO_CH2_NODE, mbox);
static const struct mbox_dt_spec echo_mbox_ch3 = MBOX_DT_SPEC_GET(ECHO_CH3_NODE, mbox);
static const struct mbox_dt_spec echo_mbox_ch4 = MBOX_DT_SPEC_GET(ECHO_CH4_NODE, mbox);
static const struct mbox_dt_spec echo_mbox_ch5 = MBOX_DT_SPEC_GET(ECHO_CH5_NODE, mbox);
static const struct mbox_dt_spec echo_mbox_ch6 = MBOX_DT_SPEC_GET(ECHO_CH6_NODE, mbox);

static const struct echo_channel echo_channels[ECHO_CHANNEL_COUNT] = {
	[0] = { .spec = &echo_mbox_ch0, .width = 4, .depth = 3 },
	[1] = { .spec = &echo_mbox_ch1, .width = 8, .depth = 3 },
	[2] = { .spec = &echo_mbox_ch2, .width = 8, .depth = 16 },
	[3] = { .spec = &echo_mbox_ch3, .width = 4, .depth = 3 },
	[4] = { .spec = &echo_mbox_ch4, .width = 0, .depth = 0 },
	[5] = { .spec = &echo_mbox_ch5, .width = 8, .depth = 16 },
	[6] = { .spec = &echo_mbox_ch6, .width = 64, .depth = 8 },
};

static atomic_t echo_ready = ATOMIC_INIT(0);
static atomic_t echo_rx_count = ATOMIC_INIT(0);
static atomic_t echo_tx_count = ATOMIC_INIT(0);
static atomic_t echo_rx_invalid = ATOMIC_INIT(0);
static atomic_t echo_queue_overflow = ATOMIC_INIT(0);
static atomic_t echo_tx_full_retries = ATOMIC_INIT(0);
static atomic_t echo_tx_errors = ATOMIC_INIT(0);
static atomic_t echo_first_error = ATOMIC_INIT(0);
static atomic_t echo_no_reply_count = ATOMIC_INIT(0);

static const struct echo_channel *echo_channel_get(uint32_t channel)
{
	if (channel >= ARRAY_SIZE(echo_channels)) {
		return NULL;
	}

	return &echo_channels[channel];
}

static bool echo_channel_is_active(uint32_t channel)
{
	const struct echo_channel *cfg = echo_channel_get(channel);

	return cfg != NULL && cfg->width != 0U && cfg->depth != 0U;
}

static size_t echo_fifo_bytes(uint32_t channel)
{
	const struct echo_channel *cfg = echo_channel_get(channel);

	return ECHO_ENV_BYTES + (size_t)cfg->width * cfg->depth;
}

static uintptr_t echo_rx_env_addr(uint32_t channel)
{
	uintptr_t p = (uintptr_t)__MBOX_start;

	for (uint32_t i = 0; i < channel; i++) {
		p += 2U * echo_fifo_bytes(i);
	}

	return p;
}

static uintptr_t echo_tx_env_addr(uint32_t channel)
{
	return echo_rx_env_addr(channel) + echo_fifo_bytes(channel);
}

static bool echo_rx_data_ptr_valid(uint32_t channel, const void *data, size_t size)
{
	const struct echo_channel *cfg = echo_channel_get(channel);
	uintptr_t p = (uintptr_t)data;
	uintptr_t first;
	uintptr_t end;

	if (cfg == NULL || size != cfg->width || cfg->width == 0U || cfg->depth == 0U) {
		return false;
	}

	first = echo_rx_env_addr(channel) + ECHO_ENV_BYTES;
	end = first + (size_t)cfg->width * cfg->depth;

	return p >= first && p + size <= end && ((p - first) % size) == 0U;
}

static void echo_note_first_error(int error)
{
	(void)atomic_cas(&echo_first_error, 0, error);
}

static uintptr_t echo_init_one_env(uintptr_t p, uint16_t width, uint16_t depth)
{
	struct fifo_env *env = (struct fifo_env *)p;

	env->buf = (void *)(p + ECHO_ENV_BYTES);
	env->rd_idx = 0;
	env->wr_idx = 0;
	env->length = depth;
	env->item_size = width;

	return p + ECHO_ENV_BYTES + (size_t)width * depth;
}

/*
 * tx_fifo_first=0 makes every pair local RX then local TX.  This is the
 * reverse of the C908 view, which calls the first member of the pair TX.
 */
static int echo_mbox_region_init(void)
{
	uintptr_t p = (uintptr_t)__MBOX_start;

	for (uint32_t channel = 0; channel < ARRAY_SIZE(echo_channels); channel++) {
		const struct echo_channel *cfg = &echo_channels[channel];

		p = echo_init_one_env(p, cfg->width, cfg->depth);
		p = echo_init_one_env(p, cfg->width, cfg->depth);
	}

	return p == (uintptr_t)__MBOX_start + ECHO_MBOX_BYTES ? 0 : -EINVAL;
}

SYS_INIT(echo_mbox_region_init, PRE_KERNEL_1, 0);

static bool echo_mbox_region_is_valid(void)
{
	uintptr_t expected = (uintptr_t)__MBOX_start;

	if ((uintptr_t)__MBOX_end - (uintptr_t)__MBOX_start != ECHO_MBOX_BYTES) {
		return false;
	}

	for (uint32_t channel = 0; channel < ARRAY_SIZE(echo_channels); channel++) {
		const struct echo_channel *cfg = &echo_channels[channel];
		const struct fifo_env *rx = (const struct fifo_env *)echo_rx_env_addr(channel);
		const struct fifo_env *tx = (const struct fifo_env *)echo_tx_env_addr(channel);

		if ((uintptr_t)rx != expected || rx->length != cfg->depth ||
		    rx->item_size != cfg->width ||
		    (uintptr_t)rx->buf != (uintptr_t)rx + ECHO_ENV_BYTES ||
		    rx->rd_idx != 0 || rx->wr_idx != 0) {
			return false;
		}

		expected += echo_fifo_bytes(channel);
		if ((uintptr_t)tx != expected || tx->length != cfg->depth ||
		    tx->item_size != cfg->width ||
		    (uintptr_t)tx->buf != (uintptr_t)tx + ECHO_ENV_BYTES ||
		    tx->rd_idx != 0 || tx->wr_idx != 0) {
			return false;
		}

		expected += echo_fifo_bytes(channel);
	}

	return expected == (uintptr_t)__MBOX_end;
}

static void echo_mbox_rx(const struct device *dev, mbox_channel_id_t channel,
			 void *user_data, struct mbox_msg *msg)
{
	struct echo_frame frame;
	const struct echo_channel *cfg = echo_channel_get(channel);

	ARG_UNUSED(dev);
	ARG_UNUSED(user_data);

	if (atomic_get(&echo_ready) != 1 || !echo_channel_is_active(channel) ||
	    cfg == NULL || msg == NULL || msg->size != cfg->width ||
	    !echo_rx_data_ptr_valid(channel, msg->data, msg->size)) {
		atomic_inc(&echo_rx_invalid);
		echo_note_first_error(-EINVAL);
		return;
	}

	/* The MBOX driver advances the shared RX rd_idx after this callback. */
	atomic_inc(&echo_rx_count);
	if (channel == ECHO_MMBI_CHANNEL) {
		/* Keep ch2 layout and drain input, but do not create a raw MMBI reply. */
		atomic_inc(&echo_no_reply_count);
		return;
	}

	frame.channel = channel;
	frame.size = msg->size;
	memcpy(frame.bytes, msg->data, frame.size);
	if (k_msgq_put(&echo_queue, &frame, K_NO_WAIT) != 0) {
		atomic_inc(&echo_queue_overflow);
		echo_note_first_error(-ENOBUFS);
		return;
	}

	k_sem_give(&echo_sem);
}

static void echo_worker(void)
{
	struct echo_frame frame;

	while (true) {
		const struct echo_channel *cfg;
		struct mbox_msg msg;
		int ret;

		k_sem_take(&echo_sem, K_FOREVER);
		if (k_msgq_get(&echo_queue, &frame, K_NO_WAIT) != 0) {
			continue;
		}

		cfg = echo_channel_get(frame.channel);
		if (cfg == NULL || !echo_channel_is_active(frame.channel) ||
		    frame.size != cfg->width) {
			atomic_inc(&echo_tx_errors);
			echo_note_first_error(-EINVAL);
			continue;
		}

		msg.data = frame.bytes;
		msg.size = frame.size;
		for (;;) {
			ret = mbox_send_dt(cfg->spec, &msg);
			if (ret == 0) {
				atomic_inc(&echo_tx_count);
				break;
			}
			if (ret == -ENOSPC) {
				atomic_inc(&echo_tx_full_retries);
				k_sleep(K_MSEC(ECHO_RETRY_MS));
				continue;
			}

			atomic_inc(&echo_tx_errors);
			echo_note_first_error(ret);
			break;
		}
	}
}

K_THREAD_DEFINE(echo_worker_tid, 1024, echo_worker, NULL, NULL, NULL, 3, 0, 0);

static void echo_print_snapshot(void)
{
	printk("ECHO_STAT rx=%d tx=%d q=%u invalid=%d overflow=%d full_retry=%d "
	       "tx_error=%d no_reply=%d first_error=%d soft1_e906=%08x soft1_c908=%08x\n",
	       (int)atomic_get(&echo_rx_count), (int)atomic_get(&echo_tx_count),
	       k_msgq_num_used_get(&echo_queue), (int)atomic_get(&echo_rx_invalid),
	       (int)atomic_get(&echo_queue_overflow),
	       (int)atomic_get(&echo_tx_full_retries), (int)atomic_get(&echo_tx_errors),
	       (int)atomic_get(&echo_no_reply_count),
	       (int)atomic_get(&echo_first_error),
	       *(volatile uint32_t *)REG_SOFT1_E906,
	       *(volatile uint32_t *)REG_SOFT1_C908);

	for (uint32_t channel = 0; channel < ARRAY_SIZE(echo_channels); channel++) {
		const struct fifo_env *rx =
			(const struct fifo_env *)echo_rx_env_addr(channel);
		const struct fifo_env *tx =
			(const struct fifo_env *)echo_tx_env_addr(channel);

		printk("ECHO_FIFO ch=%u rx{rd=%u wr=%u len=%u item=%u} "
		       "tx{rd=%u wr=%u len=%u item=%u}\n",
		       (unsigned int)channel,
		       (unsigned int)rx->rd_idx, (unsigned int)rx->wr_idx,
		       (unsigned int)rx->length, (unsigned int)rx->item_size,
		       (unsigned int)tx->rd_idx, (unsigned int)tx->wr_idx,
		       (unsigned int)tx->length, (unsigned int)tx->item_size);
	}
}

int main(void)
{
	int ret;

	if (!echo_mbox_region_is_valid()) {
		return 0;
	}

	/* Establish an idle soft1 state before either side begins the test. */
	*(volatile uint32_t *)REG_SOFT1_C908 = 0;
	*(volatile uint32_t *)REG_SOFT1_E906 = 0;

	for (uint32_t channel = 0; channel < ARRAY_SIZE(echo_channels); channel++) {
		const struct echo_channel *cfg = &echo_channels[channel];

		if (!echo_channel_is_active(channel)) {
			continue;
		}

		ret = mbox_register_callback_dt(cfg->spec, echo_mbox_rx, NULL);
		if (ret != 0) {
			return 0;
		}
	}

	atomic_set(&echo_ready, 1);
	for (uint32_t channel = 0; channel < ARRAY_SIZE(echo_channels); channel++) {
		const struct echo_channel *cfg = &echo_channels[channel];

		if (!echo_channel_is_active(channel)) {
			continue;
		}

		ret = mbox_set_enabled_dt(cfg->spec, true);
		if (ret != 0) {
			atomic_set(&echo_ready, 0);
			return 0;
		}
	}

	while (true) {
		k_sleep(K_MSEC(ECHO_REPORT_MS));
		echo_print_snapshot();
	}
}
