/*
 * Copyright (c) 2026 Linkedsemi
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ESPI_LPC_SIO_FLASH_PROG_H_
#define ESPI_LPC_SIO_FLASH_PROG_H_

#include <stdint.h>
#include <zephyr/device.h>
#include <zephyr/sys/util.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Logical device 0x46 exposes the BMC SPI NOR to the eSPI host.
 *
 * The port accesses run in interrupt context and the flash driver sleeps
 * while it waits for the write in progress bit, so payload is staged in
 * SRAM and committed from the system work queue.
 *
 * The device binds itself to the SIO controller through sio_register_ldn();
 * this header only carries the register contract.
 */

/* Register indices, reached through the 0x2E/0x2F index and data ports. */
#define SIO_FLASH_PROG_REG_ENABLE       0x30
#define SIO_FLASH_PROG_REG_VERSION      0x31

#define SIO_FLASH_PROG_REG_CMD          0xE0
#define SIO_FLASH_PROG_REG_STATUS       0xE1
#define SIO_FLASH_PROG_REG_ERROR        0xE2
#define SIO_FLASH_PROG_REG_RSVD_E3      0xE3
#define SIO_FLASH_PROG_REG_OFFSET(n)    (0xE4 + (n))
#define SIO_FLASH_PROG_REG_LENGTH(n)    (0xE8 + (n))
#define SIO_FLASH_PROG_REG_CAPACITY(n)  (0xEC + (n))
#define SIO_FLASH_PROG_REG_SECTOR(n)    (0xF0 + (n))
#define SIO_FLASH_PROG_REG_DATA         0xF8

#define SIO_FLASH_PROG_VERSION_VALUE    0x01

/* Commands written to SIO_FLASH_PROG_REG_CMD. */
#define SIO_FLASH_PROG_CMD_READ         0x01
#define SIO_FLASH_PROG_CMD_WRITE        0x02
#define SIO_FLASH_PROG_CMD_ERASE        0x03

/* Bits returned by SIO_FLASH_PROG_REG_STATUS. */
#define SIO_FLASH_PROG_ST_BUSY          BIT(0)
#define SIO_FLASH_PROG_ST_DONE          BIT(1)
#define SIO_FLASH_PROG_ST_ERROR         BIT(2)
#define SIO_FLASH_PROG_ST_READY         BIT(3)
#define SIO_FLASH_PROG_ST_BUF_FULL      BIT(4)

/* Values returned by SIO_FLASH_PROG_REG_ERROR. */
#define SIO_FLASH_PROG_ERR_OK           0x00
#define SIO_FLASH_PROG_ERR_EINVAL       0x01
#define SIO_FLASH_PROG_ERR_EIO          0x02
#define SIO_FLASH_PROG_ERR_ETIMEDOUT    0x03
#define SIO_FLASH_PROG_ERR_EBUSY        0x04

/*
 * Payload is moved one byte per port write, so a staging buffer bounds how
 * much the host may send before it has to poll for space again.
 */
#define SIO_FLASH_PROG_STAGING_SIZE     4096

enum sio_flash_prog_state {
	SIO_FLASH_PROG_IDLE,
	SIO_FLASH_PROG_RECEIVING,
	SIO_FLASH_PROG_WORKING,
	SIO_FLASH_PROG_DONE,
	SIO_FLASH_PROG_FAILED,
};

#ifdef __cplusplus
}
#endif

#endif /* ESPI_LPC_SIO_FLASH_PROG_H_ */
