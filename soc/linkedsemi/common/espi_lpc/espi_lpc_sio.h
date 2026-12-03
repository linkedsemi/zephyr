/*
 * Copyright (c) 2026 Linkedsemi
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ESPI_LPC_SIO_H_
#define ESPI_LPC_SIO_H_

#include <stdint.h>
#include <zephyr/device.h>
#include <zephyr/sys/slist.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * A logical device on the Super I/O side.
 *
 * The SIO core owns the 0x2E index and 0x2F data ports and forwards every
 * register access to whichever handler is bound to the selected LDN. A
 * device with real behaviour registers itself here instead of living inside
 * espi_lpc_sio.c.
 *
 * Handlers are called from the eSPI interrupt handler, so they must not
 * sleep. Work that does needs a work queue, the way the flash programming
 * device does.
 */
struct sio_ldn_ops {
	uint8_t (*read)(void *ctx, uint8_t index);
	void (*write)(void *ctx, uint8_t index, uint8_t val);
};

struct sio_ldn_handler {
	sys_snode_t node;
	uint8_t ldn;
	const struct sio_ldn_ops *ops;
	void *ctx;
};

/*
 * Bind @a handler to its LDN. Registering happens at device init, before
 * the host can issue any transaction.
 *
 * Returns 0, or -EALREADY when another handler already owns that LDN.
 */
int sio_register_ldn(const struct device *sio, struct sio_ldn_handler *handler);
void sio_unregister_ldn(const struct device *sio, struct sio_ldn_handler *handler);

#ifdef __cplusplus
}
#endif

#endif /* ESPI_LPC_SIO_H_ */
