/*
 * Phoenix-RTOS
 *
 * Generic flash driver for flash devices utilizing both CFI and SFDP standard
 *
 * Copyright 2025, 2026 Phoenix Systems
 * Author: Lukasz Leczkowski, Amelia Waszkowska
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include <errno.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/time.h>
#include <flashdrv/flash-cmds/generic_cmds.h>

#include "generic_nor.h"

/* clang-format off */

enum { write_disable = 0, write_enable };


int flash_readId(struct spimctrl *spimctrl, uint32_t *id)
{
	struct xferOp xfer;
	const uint8_t cmd = FLASH_CMD_RDID;
	uint8_t buff[3];
	int res;

	xfer.type = xfer_opRead;
	xfer.cmd = &cmd;
	xfer.cmdLen = 1;
	xfer.rxData = buff;
	xfer.dataLen = 3;

	res = spimctrl_xfer(spimctrl, &xfer);
	if (res < 0) {
		return res;
	}

	*id = ((uint32_t)buff[2] << 16) | ((uint32_t)buff[1] << 8) | buff[0];
	return res;
}


int flash_readStatus(struct spimctrl *spimctrl, uint8_t *status)
{
	struct xferOp xfer;
	const uint8_t cmd = FLASH_CMD_RDSR;

	xfer.type = xfer_opRead;
	xfer.cmd = &cmd;
	xfer.cmdLen = 1;
	xfer.rxData = status;
	xfer.dataLen = 1;

	return spimctrl_xfer(spimctrl, &xfer);
}


int flash_waitBusy(struct spimctrl *spimctrl, time_t timeout)
{
	int res;
	uint8_t status = 0;
	time_t now, end;
	(void)gettime(&end, NULL);

	end += timeout * 10000;

	do {
		res = flash_readStatus(spimctrl, &status);
		if (res < 0) {
			return res;
		}

		(void)gettime(&now, NULL);

		if ((timeout > 0) && (now > end)) {
			return -ETIME;
		}
	} while ((status & FLASH_SR_WIP) != 0);

	return 0;
}


int flash_writeEnable(struct spimctrl *spimctrl, int enable)
{
	int res;
	struct xferOp xfer;
	uint8_t status = 0;
	const uint8_t cmd = (enable == 1) ? FLASH_CMD_WREN : FLASH_CMD_WRDI;

	res = flash_waitBusy(spimctrl, 100);
	if (res < 0) {
		return res;
	}

	xfer.type = xfer_opWrite;
	xfer.cmd = &cmd;
	xfer.cmdLen = 1;
	xfer.txData = NULL;
	xfer.dataLen = 0;

	res = spimctrl_xfer(spimctrl, &xfer);
	if (res < 0) {
		return res;
	}

	res = flash_readStatus(spimctrl, &status);
	if (res < 0) {
		return res;
	}

	status = (status & FLASH_SR_WEL) ? 1 : 0;

	if (status != enable) {
		return -EIO;
	}

	return 0;
}


int flash_readEAR(const struct _storage_devCtx_t *ctx, struct spimctrl *spimctrl, uint8_t *status)
{
	struct xferOp xfer;
	const uint8_t cmd = ctx->common.readEar;

	xfer.type = xfer_opRead;
	xfer.cmd = &cmd;
	xfer.cmdLen = 1;
	xfer.rxData = status;
	xfer.dataLen = 1;

	return spimctrl_xfer(spimctrl, &xfer);
}


int flash_writeEAR(const struct _storage_devCtx_t *ctx, struct spimctrl *spimctrl, uint8_t value)
{
	int res;
	struct xferOp xfer;
	const uint8_t cmd = ctx->common.writeEar;

	res = flash_writeEnable(spimctrl, write_enable);
	if (res < 0) {
		return res;
	}

	xfer.type = xfer_opWrite;
	xfer.cmd = &cmd;
	xfer.cmdLen = 1;
	xfer.txData = &value;
	xfer.dataLen = 1;

	res = spimctrl_xfer(spimctrl, &xfer);
	if (res < 0) {
		return res;
	}

	res = flash_readEAR(ctx, spimctrl, &spimctrl->ear);
	if (res < 0) {
		return res;
	}

	if (spimctrl->ear != value) {
		return -EIO;
	}

	return 0;
}


int flash_validateEar(const struct _storage_devCtx_t *ctx, struct spimctrl *spimctrl, uint32_t addr)
{
	int res = 0;
	const uint8_t desiredEar = (addr >> 24) & 0xffu;

	if (desiredEar != spimctrl->ear) {
		res = flash_writeEAR(ctx, spimctrl, desiredEar);
	}
	return res;
}


int flash_pageProgram(const struct _storage_devCtx_t *ctx, addr_t addr, const void *src, size_t len, time_t timeout)
{
	struct xferOp xfer;
	uint8_t cmd[5];
	int res = 0;

	if ((!(ctx->spimctrl->extendedAddress))) {
		cmd[0] = ctx->common.pageProgram;
		cmd[1] = (addr >> 16) & 0xff;
		cmd[2] = (addr >> 8) & 0xff;
		cmd[3] = addr & 0xff;

		res = flash_validateEar(ctx, ctx->spimctrl, addr);
		if (res < 0) {
			return res;
		}

		xfer.cmd = cmd;
		xfer.cmdLen = 4;
	}
	else {
		cmd[0] = ctx->common.pageProgram;
		cmd[1] = (addr >> 24) & 0xff;
		cmd[2] = (addr >> 16) & 0xff;
		cmd[3] = (addr >> 8) & 0xff;
		cmd[4] = addr & 0xff;

		xfer.cmd = cmd;
		xfer.cmdLen = 5;
	}

	res = flash_writeEnable(ctx->spimctrl, write_enable);
	if (res < 0) {
		return res;
	}

	xfer.type = xfer_opWrite;
	xfer.txData = src;
	xfer.dataLen = len;

	res = spimctrl_xfer(ctx->spimctrl, &xfer);
	if (res < 0) {
		return res;
	}

	res = flash_waitBusy(ctx->spimctrl, timeout);

	return res;
}


static ssize_t flash_readCmd(const struct _storage_devCtx_t *ctx, addr_t addr, void *data, size_t size)
{
	struct xferOp xfer;
	uint8_t cmd[5];
	int res = 0;

	if ((!(ctx->spimctrl->extendedAddress))) {
		res = flash_validateEar(ctx, ctx->spimctrl, addr);
		if (res < 0) {
			return res;
		}

		cmd[0] = ctx->common.readCmd;
		cmd[1] = (addr >> 16) & 0xff;
		cmd[2] = (addr >> 8) & 0xff;
		cmd[3] = addr & 0xff;

		xfer.cmd = cmd;
		xfer.cmdLen = 4;
	}
	else {
		cmd[0] = ctx->common.readCmd;
		cmd[1] = (addr >> 24) & 0xff;
		cmd[2] = (addr >> 16) & 0xff;
		cmd[3] = (addr >> 8) & 0xff;
		cmd[4] = addr & 0xff;

		xfer.cmd = cmd;
		xfer.cmdLen = 5;
	}

	xfer.type = xfer_opRead;
	xfer.rxData = data;
	xfer.dataLen = size;

	res = spimctrl_xfer(ctx->spimctrl, &xfer);

	return res < 0 ? res : (ssize_t)size;
}


static ssize_t flash_readAhb(const struct _storage_devCtx_t *ctx, addr_t addr, void *data, size_t size)
{
	if ((!(ctx->spimctrl->extendedAddress))) {
		int res = flash_validateEar(ctx, ctx->spimctrl, addr);
		if (res < 0) {
			return res;
		}
	}
	(void)memcpy(data, (uint8_t *)ctx->common.base + addr, size);

	return (ssize_t)size;
}


ssize_t flash_readData(const struct _storage_devCtx_t *ctx, addr_t addr, void *data, size_t size)
{
	if ((!(ctx->spimctrl->extendedAddress))) {
		if ((addr & 0xff000000) != ((addr + size - 1) & 0xff000000)) {
			/* If we'd have to change EAR register during read,
			 * read data through command (can be read without EAR change)
			 */
			return flash_readCmd(ctx, addr, data, size);
		}
		else {
			/* Direct copy */
			return flash_readAhb(ctx, addr, data, size);
		}
	}
	else {
		return flash_readAhb(ctx, addr, data, size);
	}
}