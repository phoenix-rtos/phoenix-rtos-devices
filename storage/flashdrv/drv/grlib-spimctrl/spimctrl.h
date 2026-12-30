/*
 * Phoenix-RTOS
 *
 * GRLIB SPIMCTRL driver
 *
 * Copyright 2025 Phoenix Systems
 * Author: Lukasz Leczkowski
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#ifndef _SPIMCTRL_H_
#define _SPIMCTRL_H_

#include <stdint.h>
#include <sys/types.h>
#include <flashdrv/spi_params.h>

#define FLASH0_AHB_ADDR 0xC0000000

#ifndef SPIMCTRL0_BASE
#define SPIMCTRL0_BASE ((void *)0xFFF00000)
#endif


struct spimctrl {
	volatile uint32_t *base;

	uint8_t ear;             /* extended address register (3-byte mode) */
	uint8_t extendedAddress; /* 4 byte mode  */
};


struct xferOp {
	/* clang-format off */
	enum { xfer_opRead = 0, xfer_opWrite } type;
	/* clang-format on */
	const uint8_t *cmd;
	size_t cmdLen;
	union {
		const uint8_t *txData;
		uint8_t *rxData;
	};
	size_t dataLen;
};


/* Execute a transfer through spimctrl */
int spimctrl_xfer(const struct spimctrl *spimctrl, struct xferOp *op);


/* Reset spimctrl core */
void spimctrl_reset(const struct spimctrl *spimctrl);


/* Initialize spimctrl instance */
int spimctrl_init(struct spimctrl *spimctrl, addr_t mctrlBase, int extendedAddr);


/* Destroy spimctrl instance */
void spimctrl_destroy(struct spimctrl *spimctrl);


/* Change SPI mode */
void spimctrl_setSpiMode(struct spimctrl *spimctrl, SPIMode_t mode, uint8_t dummyCycles, uint8_t readOp, uint8_t writeOp);


/* Get spimctrl scaler */
uint32_t spimctrl_getScaler(const struct spimctrl *spimctrl);


#endif
