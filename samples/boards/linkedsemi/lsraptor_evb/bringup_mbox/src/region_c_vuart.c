/* CMU910 Region C VUART FIFO test: E906 sends first, C908 echoes bytes. */
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/mbox.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/printk.h>
#include <zephyr/sys/util.h>

#include <espi_lpc_common.h>
#include <fifo.h>
#include <errno.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#define MBOX_NODE DT_NODELABEL(mbox)
#define CH1_NODE DT_NODELABEL(mbox_consumer_regionc_ch1)
#define SHARED_BASE 0xb0800000UL
#define REGION_A_SIZE 0x708UL
#define REGION_C_BASE (SHARED_BASE + 0x810UL)
#define REGION_D_BASE (SHARED_BASE + 0x850UL)
#define START_DELAY_MS 30000
#define REPLY_TIMEOUT_MS 10000
#define SEND_RETRY_MS 10
#define SEND_TIMEOUT_MS 500

#define SHARED_FENCE() __asm__ volatile ("fence iorw, iorw" ::: "memory")

extern char __MBOX_start[];
extern char __MBOX_end[];

static const struct mbox_dt_spec ch1 = MBOX_DT_SPEC_GET(CH1_NODE, mbox);
static volatile struct host_vuart_fifo *const vuart =
	(volatile struct host_vuart_fifo *)REGION_C_BASE;
static const uint8_t request_bytes[] = { 'E', '9', '0', '6', ':', '0', '1', '\n' };

static atomic_t h_rx_avail = ATOMIC_INIT(0);
static atomic_t h_tx_empty = ATOMIC_INIT(0);
static atomic_t unexpected_hb = ATOMIC_INIT(0);
static atomic_t invalid_hb = ATOMIC_INIT(0);

static const struct {
	uint16_t width;
	uint16_t depth;
} channels[] = {
	{ 4, 3 }, { 8, 3 }, { 8, 16 }, { 4, 3 },
	{ 0, 0 }, { 8, 16 }, { 64, 8 },
};

BUILD_ASSERT(sizeof(struct fifo_env) == 12, "fifo_env ABI changed");
BUILD_ASSERT(sizeof(struct host_vuart_fifo) == 64, "Region C ABI changed");
BUILD_ASSERT(offsetof(struct host_vuart_fifo, b2h) == 4, "b2h offset");
BUILD_ASSERT(offsetof(struct host_vuart_fifo, h2b) == 16, "h2b offset");
BUILD_ASSERT(offsetof(struct host_vuart_fifo, b2h_buf) == 28, "b2h data offset");
BUILD_ASSERT(offsetof(struct host_vuart_fifo, h2b_buf) == 44, "h2b data offset");
BUILD_ASSERT(offsetof(struct host_vuart_fifo, host_rx_from_vuart) == 60, "mode offset");
BUILD_ASSERT(sizeof(struct vuart_hb_msg) == 8, "ch1 heartbeat must be 8 bytes");
BUILD_ASSERT(REGION_A_SIZE <= 0x800UL, "Region A overlaps Region B");
BUILD_ASSERT(REGION_C_BASE + sizeof(struct host_vuart_fifo) == REGION_D_BASE,
	     "Region C must end at Region D");
BUILD_ASSERT(ARRAY_SIZE(request_bytes) <= VUART_FIFO_SIZE, "request exceeds FIFO");
BUILD_ASSERT(DT_SAME_NODE(DT_CHOSEN(zephyr_console), DT_NODELABEL(dwuart12)),
	     "Region C logs must use UART12");
BUILD_ASSERT(DT_PROP(DT_NODELABEL(dwuart12), current_speed) == 115200,
	     "UART12 baud rate changed");
BUILD_ASSERT(DT_PHA_BY_IDX(CH1_NODE, mboxes, 0, channel) == 1,
	     "VUART must use mailbox ch1");
BUILD_ASSERT(DT_PHA_BY_IDX(CH1_NODE, mboxes, 0, tx_fifo_width) == 8,
	     "ch1 TX width changed");
BUILD_ASSERT(DT_PHA_BY_IDX(CH1_NODE, mboxes, 0, rx_fifo_width) == 8,
	     "ch1 RX width changed");
BUILD_ASSERT(DT_PROP(MBOX_NODE, tx_fifo_first) == 0,
	     "E906 RX must be first in each FIFO pair");

static uintptr_t init_env(uintptr_t addr, uint16_t width, uint16_t depth)
{
	struct fifo_env *env = (struct fifo_env *)addr;

	env->buf = (void *)(addr + sizeof(*env));
	env->rd_idx = 0;
	env->wr_idx = 0;
	env->length = depth;
	env->item_size = width;
	return addr + sizeof(*env) + (size_t)width * depth;
}

static int region_c_init(void)
{
	uintptr_t addr = (uintptr_t)__MBOX_start;

	for (size_t i = 0; i < ARRAY_SIZE(channels); i++) {
		addr = init_env(addr, channels[i].width, channels[i].depth);
		addr = init_env(addr, channels[i].width, channels[i].depth);
	}
	if (addr != SHARED_BASE + REGION_A_SIZE) {
		return -EINVAL;
	}

	memset((void *)REGION_C_BASE, 0, sizeof(*vuart));
	vuart->b2h.buf = (void *)(REGION_C_BASE + offsetof(struct host_vuart_fifo, b2h_buf));
	vuart->b2h.length = VUART_FIFO_SIZE;
	vuart->b2h.item_size = 1;
	vuart->h2b.buf = (void *)(REGION_C_BASE + offsetof(struct host_vuart_fifo, h2b_buf));
	vuart->h2b.length = VUART_FIFO_SIZE;
	vuart->h2b.item_size = 1;
	SHARED_FENCE();
	vuart->init_magic = VUART_FIFO_MAGIC;
	SHARED_FENCE();
	return 0;
}

SYS_INIT(region_c_init, PRE_KERNEL_1, 0);

static bool region_c_valid(void)
{
	return (uintptr_t)__MBOX_start == SHARED_BASE &&
	       (uintptr_t)__MBOX_end == SHARED_BASE + REGION_A_SIZE &&
	       vuart->init_magic == VUART_FIFO_MAGIC &&
	       (uintptr_t)vuart->b2h.buf ==
		REGION_C_BASE + offsetof(struct host_vuart_fifo, b2h_buf) &&
	       (uintptr_t)vuart->h2b.buf ==
		REGION_C_BASE + offsetof(struct host_vuart_fifo, h2b_buf) &&
	       vuart->b2h.length == VUART_FIFO_SIZE && vuart->b2h.item_size == 1 &&
	       vuart->h2b.length == VUART_FIFO_SIZE && vuart->h2b.item_size == 1;
}

static uint16_t next_index(uint16_t idx)
{
	return (idx + 1U == 2U * VUART_FIFO_SIZE) ? 0U : idx + 1U;
}

/* Producer owns h2b.wr_idx; publish each byte before advancing it. */
static bool put_h2b(uint8_t byte)
{
	uint16_t rd = vuart->h2b.rd_idx;
	uint16_t wr = vuart->h2b.wr_idx;
	uint16_t amount = wr >= rd ? wr - rd : 2U * VUART_FIFO_SIZE + wr - rd;

	if (rd >= 2U * VUART_FIFO_SIZE || wr >= 2U * VUART_FIFO_SIZE ||
	    amount >= VUART_FIFO_SIZE) {
		return false;
	}
	vuart->h2b_buf[wr % VUART_FIFO_SIZE] = byte;
	SHARED_FENCE();
	vuart->h2b.wr_idx = next_index(wr);
	return true;
}

/* Consumer owns b2h.rd_idx; read committed data before releasing the slot. */
static bool get_b2h(uint8_t *byte)
{
	uint16_t rd = vuart->b2h.rd_idx;
	uint16_t wr = vuart->b2h.wr_idx;

	if (rd >= 2U * VUART_FIFO_SIZE || wr >= 2U * VUART_FIFO_SIZE || rd == wr) {
		return false;
	}
	SHARED_FENCE();
	*byte = vuart->b2h_buf[rd % VUART_FIFO_SIZE];
	SHARED_FENCE();
	vuart->b2h.rd_idx = next_index(rd);
	return true;
}

static void ch1_callback(const struct device *dev, mbox_channel_id_t channel,
			 void *user_data, struct mbox_msg *msg)
{
	struct vuart_hb_msg hb;

	ARG_UNUSED(dev);
	ARG_UNUSED(user_data);
	if (channel != 1 || msg == NULL || msg->data == NULL || msg->size != sizeof(hb)) {
		atomic_inc(&invalid_hb);
		return;
	}
	/* The mailbox driver releases the RX slot after this callback returns. */
	memcpy(&hb, msg->data, sizeof(hb));
	if (hb.type == H_RX_AVAIL) {
		atomic_inc(&h_rx_avail);
	} else if (hb.type == H_TX_EMPTY) {
		atomic_inc(&h_tx_empty);
	} else {
		atomic_inc(&unexpected_hb);
	}
}

static int send_heartbeat(enum vuart_hb_msg_type type)
{
	struct vuart_hb_msg hb = { .type = type };
	struct mbox_msg msg = { .data = &hb, .size = sizeof(hb) };
	int64_t deadline = k_uptime_get() + SEND_TIMEOUT_MS;
	int ret;

	SHARED_FENCE();
	do {
		ret = mbox_send_dt(&ch1, &msg);
		if (ret != -ENOSPC) {
			return ret;
		}
		k_sleep(K_MSEC(SEND_RETRY_MS));
	} while (k_uptime_get() < deadline);
	return ret;
}

static void print_hex(const uint8_t *bytes, size_t count)
{
	for (size_t i = 0; i < count; i++) {
		printk("%02x", bytes[i]);
	}
}

static void print_state(void)
{
	printk("REGION_C_FIFO h2b{rd=%u wr=%u} b2h{rd=%u wr=%u} "
	       "hb{h_rx=%d h_tx=%d invalid=%d unexpected=%d}\n",
	       vuart->h2b.rd_idx, vuart->h2b.wr_idx,
	       vuart->b2h.rd_idx, vuart->b2h.wr_idx,
	       (int)atomic_get(&h_rx_avail), (int)atomic_get(&h_tx_empty),
	       (int)atomic_get(&invalid_hb), (int)atomic_get(&unexpected_hb));
}

int main(void)
{
	uint8_t received[VUART_FIFO_SIZE];
	size_t received_len = 0;
	int64_t deadline;
	int ret;
	bool overrun = false;
	bool pass;

	printk("REGION_C_BOOT console=UART12 baud=115200 base=%08x size=%u\n",
	       (unsigned int)REGION_C_BASE, (unsigned int)sizeof(*vuart));
	if (!region_c_valid() || !device_is_ready(ch1.dev)) {
		printk("REGION_C_RESULT FAIL reason=layout_or_mbox_not_ready\n");
		return 0;
	}
	ret = mbox_register_callback_dt(&ch1, ch1_callback, NULL);
	if (ret == 0) {
		ret = mbox_set_enabled_dt(&ch1, true);
	}
	if (ret != 0) {
		printk("REGION_C_RESULT FAIL reason=ch1_setup ret=%d\n", ret);
		return 0;
	}
	printk("REGION_C_READY send_in_ms=%d payload=", START_DELAY_MS);
	print_hex(request_bytes, sizeof(request_bytes));
	printk("\n");
	k_sleep(K_MSEC(START_DELAY_MS));

	if (vuart->h2b.rd_idx != vuart->h2b.wr_idx ||
	    vuart->b2h.rd_idx != vuart->b2h.wr_idx) {
		printk("REGION_C_RESULT FAIL reason=nonempty_before_send\n");
		print_state();
		return 0;
	}
	for (size_t i = 0; i < sizeof(request_bytes); i++) {
		if (!put_h2b(request_bytes[i])) {
			printk("REGION_C_RESULT FAIL reason=h2b_full at=%u\n", (unsigned int)i);
			print_state();
			return 0;
		}
	}
	ret = send_heartbeat(B_RX_AVAIL);
	if (ret != 0) {
		printk("REGION_C_RESULT FAIL reason=B_RX_AVAIL ret=%d\n", ret);
		print_state();
		return 0;
	}
	printk("REGION_C_SENT bytes=%u hb=B_RX_AVAIL data=",
	       (unsigned int)sizeof(request_bytes));
	print_hex(request_bytes, sizeof(request_bytes));
	printk("\n");

	deadline = k_uptime_get() + REPLY_TIMEOUT_MS;
	while (k_uptime_get() < deadline) {
		uint8_t byte;

		while (get_b2h(&byte)) {
			if (received_len < sizeof(received)) {
				received[received_len++] = byte;
			} else {
				overrun = true;
			}
		}
		if (received_len >= sizeof(request_bytes) &&
		    atomic_get(&h_rx_avail) > 0 &&
		    vuart->h2b.rd_idx == vuart->h2b.wr_idx) {
			break;
		}
		k_sleep(K_MSEC(10));
	}
	if (received_len > 0 || atomic_get(&h_rx_avail) > 0) {
		ret = send_heartbeat(B_TX_EMPTY);
		if (ret != 0) {
			printk("REGION_C_WARN B_TX_EMPTY ret=%d\n", ret);
		}
	} else {
		ret = 0;
	}
	printk("REGION_C_REPLY bytes=%u data=", (unsigned int)received_len);
	print_hex(received, received_len);
	printk("\n");
	print_state();
	pass = received_len == sizeof(request_bytes) &&
	       memcmp(received, request_bytes, sizeof(request_bytes)) == 0 &&
	       !overrun && atomic_get(&h_rx_avail) > 0 &&
	       atomic_get(&invalid_hb) == 0 &&
	       vuart->h2b.rd_idx == vuart->h2b.wr_idx &&
	       vuart->b2h.rd_idx == vuart->b2h.wr_idx && ret == 0;
	printk("REGION_C_RESULT %s reason=%s\n", pass ? "PASS" : "FAIL",
	       pass ? "roundtrip" : "timeout_or_mismatch");
	return 0;
}
