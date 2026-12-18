/*
 * Phoenix-RTOS
 *
 * Flash driver for flash devices utilizing SFDP (Serial Flash Discoverable Parameters) table,
 * according to JEDEC Standard JESD216
 *
 * Copyright 2026 Phoenix Systems
 * Author: Lukasz Leczkowski, Amelia Waszkowska
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */


#define LOG_MODULE "sfdpFlash"


#include <errno.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/time.h>
#include <unistd.h>
#include <board_config.h>

#include "../commands/flash_cmds.h"
#include "../grlib-spimctrl/flashdrv.h"
#include "sfdpFlash.h"
#include "MT25Q_cmds.h"
#include "MX25_cmds.h"


/* clang-format off */
#if defined(SPIM_LITTLE_ENDIAN) && (SPIM_LITTLE_ENDIAN != 0)
	#define FLASH_ID(vid, pid) ( (((pid) & 0xffu) << 16) | ((pid) & 0xff00u) | ((vid) & 0xffu)) /* if little endian*/
#else
	#define FLASH_ID(vid, pid) ((((vid) & 0xffu) << 16) | ((pid) & 0xff00u) | ((pid) & 0xffu))
#endif /* SPIM_LITTLE_ENDIAN */

#define EVCR_QUAD_MASK (1u << 7) /* Quad Protocol */
#define EVCR_DUAL_MASK (1u << 6) /* Dual Protocol */
#define EVCR_DQ3_MASK (1u << 4) /* Hold/Reset on DQ3 */


enum { write_disable = 0, write_enable };


static const char *nor_vendors[] = {
	"\xef" " Winbond",
	"\x20" " Micron",
	"\x9d" " ISSI",
	"\xc2" " Macronix",
	NULL
};
/* clang-format on */


static const struct nor_info flashInfo[] = {
	/* Macronix (MXIX) */
	{ FLASH_ID(0xc2u, 0x2019u), "MX25L25635F", 32 * 1024 * 1024, 0x100, 0x1000, 0x10000, 2, 120, 1000, 150 * 1000, 1 },
	/* Micron */
	{ FLASH_ID(0x20u, 0xBB21u), "MT25QU01GB", 64 * 1024 * 1024, 0x100, 0x1000, 0x10000, 2, 400, 1000, 460 * 1000, 2 }
};

int activeDeviceIdx = -1;

static struct {
	void *base;

	uint8_t readCmd;
	uint8_t pageProgram;
} common;


static int nor_readId(struct spimctrl *spimctrl, uint32_t *id)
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


static int nor_readStatus(struct spimctrl *spimctrl, uint8_t *status)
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


static int nor_writeEnable(struct spimctrl *spimctrl, int enable)
{
	int res;
	struct xferOp xfer;
	uint8_t status = 0;
	const uint8_t cmd = (enable == 1) ? FLASH_CMD_WREN : FLASH_CMD_WRDI;

	res = nor_waitBusy(spimctrl, 100);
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

	res = nor_readStatus(spimctrl, &status);
	if (res < 0) {
		return res;
	}

	status = (status & FLASH_SR_WEL) ? 1 : 0;

	if (status != enable) {
		return -EIO;
	}

	return 0;
}


static int nor_selectAddressMode(struct spimctrl *spimctrl)
{
#if defined(USE_4BYTE_MODE) && (USE_4BYTE_MODE != 0)
	int res;
	struct xferOp xfer;
	const uint8_t cmd = FLASH_CMD_ENTER_4B;

	xfer.type = xfer_opWrite;
	xfer.cmd = &cmd;
	xfer.cmdLen = 1;
	xfer.txData = NULL;
	xfer.rxData = NULL;
	xfer.dataLen = 0;

	res = spimctrl_xfer(spimctrl, &xfer);
	if (res < 0) {
		return res;
	}

	return 0;
#else
	int res;
	struct xferOp xfer;
	const uint8_t cmd = FLASH_CMD_EXIT_4B;

	xfer.type = xfer_opWrite;
	xfer.cmd = &cmd;
	xfer.cmdLen = 1;
	xfer.txData = NULL;
	xfer.rxData = NULL;
	xfer.dataLen = 0;

	res = spimctrl_xfer(spimctrl, &xfer);
	if (res < 0) {
		return res;
	}

	return 0;
#endif /* USE_4BYTE_MODE */
}


static int nor_readEAR(struct spimctrl *spimctrl, uint8_t *status)
{
	struct xferOp xfer;
	const uint8_t cmd = FLASH_CMD_RDEAR;

	xfer.type = xfer_opRead;
	xfer.cmd = &cmd;
	xfer.cmdLen = 1;
	xfer.rxData = status;
	xfer.dataLen = 1;

	return spimctrl_xfer(spimctrl, &xfer);
}


static int nor_writeEAR(struct spimctrl *spimctrl, uint8_t value)
{
	int res;
	struct xferOp xfer;
	const uint8_t cmd = FLASH_CMD_WREAR;

	nor_writeEnable(spimctrl, write_enable);

	xfer.type = xfer_opWrite;
	xfer.cmd = &cmd;
	xfer.cmdLen = 1;
	xfer.txData = &value;
	xfer.dataLen = 1;

	res = spimctrl_xfer(spimctrl, &xfer);
	if (res < 0) {
		return res;
	}

	res = nor_readEAR(spimctrl, &spimctrl->ear);
	if (res < 0) {
		return res;
	}

	if (spimctrl->ear != value) {
		return -EIO;
	}

	return 0;
}


static int nor_validateEar(struct spimctrl *spimctrl, uint32_t addr)
{
	int res = 0;
	const uint8_t desiredEar = (addr >> 24) & 0xffu;

	if (desiredEar != spimctrl->ear) {
		res = nor_writeEAR(spimctrl, desiredEar);
	}
	return res;
}


int nor_waitBusy(struct spimctrl *spimctrl, time_t timeout)
{
	int res;
	uint8_t status = 0;
	time_t now, end;
	(void)gettime(&end, NULL);

	end += timeout * 1000;

	
	do {
		res = nor_readStatus(spimctrl, &status);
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


int nor_eraseDie(const struct _storage_devCtx_t *ctx, time_t timeout, uint8_t selDie)
{
	int res;
	uint8_t cmd[5];
	struct xferOp xfer;

	size_t flashSize;
	flashSize = (ctx->flash_data.sfdp->totalSz) * 2;

	addr_t addr = 0x00000000u;
	addr_t addr0 = 0x00000000u;
	addr_t addr1 = flash_size / 2;

	if (flashInfo[activeDeviceIdx].stacked == 1) {
		res = -EINVAL;
		return res;
	}

	if (selDie == 0) {
		LOG_INFO("Erasing first die \n");
		addr = addr0;
	}
	else if (selDie == 1) {
		LOG_INFO("Erasing second die \n");
		addr = addr1;
	}

	if ((!ctx->spimctrl->extendedAddress)) {

		cmd[0] = FLASH_CMD_DE;
		cmd[1] = (addr >> 16) & 0xff;
		cmd[2] = (addr >> 8) & 0xff;
		cmd[3] = addr & 0xff;

		res = nor_validateEar(ctx->spimctrl, addr);
		if (res < 0) {
			return res;
		}

		xfer.cmd = cmd;
		xfer.cmdLen = 4;
	}
	else {

		cmd[0] = FLASH_CMD_DE;
		cmd[1] = (addr >> 24) & 0xff;
		cmd[2] = (addr >> 16) & 0xff;
		cmd[3] = (addr >> 8) & 0xff;
		cmd[4] = addr & 0xff;

		xfer.cmd = cmd;
		xfer.cmdLen = 5;
	}

	res = nor_writeEnable(ctx->spimctrl, write_enable);
	if (res < 0) {
		return res;
	}

	xfer.type = xfer_opWrite;
	xfer.txData = NULL;
	xfer.dataLen = 0;

	res = spimctrl_xfer(ctx->spimctrl, &xfer);
	if (res < 0) {
		return res;
	}

	return nor_waitBusy(ctx->spimctrl, timeout);
}


int nor_eraseChip(const struct _storage_devCtx_t *ctx, time_t timeout)
{
	int res = ENODEV;
	struct xferOp xfer;

	if (flashInfo[activeDeviceIdx].stacked == 1) {
		const uint8_t cmd = FLASH_CMD_CE;
		LOG_INFO("Erasing single chip device \n");

		res = nor_writeEnable(ctx->spimctrl, write_enable);
		if (res < 0) {
			return res;
		}

		xfer.type = xfer_opWrite;
		xfer.cmd = &cmd;
		xfer.cmdLen = 1;
		xfer.txData = NULL;
		xfer.dataLen = 0;

		res = spimctrl_xfer(ctx->spimctrl, &xfer);
		if (res < 0) {
			return res;
		}

		res = nor_waitBusy(ctx->spimctrl, timeout);
	}
	else if (flashInfo[activeDeviceIdx].stacked == 2) {
		LOG_INFO("Erasing stacked device \n");
		res = nor_eraseDie(ctx, timeout, 0);
		if (res < 0) {
			return res;
		}
		res = nor_eraseDie(ctx, timeout, 1);
	}

	return res;
}


int nor_eraseSubSector(struct spimctrl *spimctrl, addr_t addr, time_t timeout)
{
	int res;
	uint8_t cmd[5];
	struct xferOp xfer;

	if ((!spimctrl->extendedAddress)) {

		cmd[0] = FLASH_CMD_SE;
		cmd[1] = (addr >> 16) & 0xff;
		cmd[2] = (addr >> 8) & 0xff;
		cmd[3] = addr & 0xff;

		res = nor_validateEar(spimctrl, addr);
		if (res < 0) {
			return res;
		}

		xfer.cmd = cmd;
		xfer.cmdLen = 4;
	}
	else {

		cmd[0] = FLASH_CMD_4B_SE;
		cmd[1] = (addr >> 24) & 0xff;
		cmd[2] = (addr >> 16) & 0xff;
		cmd[3] = (addr >> 8) & 0xff;
		cmd[4] = addr & 0xff;

		xfer.cmd = cmd;
		xfer.cmdLen = 5;
	}

	res = nor_writeEnable(spimctrl, write_enable);
	if (res < 0) {
		return res;
	}

	xfer.type = xfer_opWrite;
	xfer.txData = NULL;
	xfer.dataLen = 0;

	res = spimctrl_xfer(spimctrl, &xfer);
	if (res < 0) {
		return res;
	}

	res = nor_waitBusy(spimctrl, timeout);
	return res;
}


int nor_eraseSector(struct spimctrl *spimctrl, addr_t addr, time_t timeout)
{
	int res;
	uint8_t cmd[5];
	struct xferOp xfer;

	if ((!spimctrl->extendedAddress)) {

		cmd[0] = FLASH_CMD_BE;
		cmd[1] = (addr >> 16) & 0xff;
		cmd[2] = (addr >> 8) & 0xff;
		cmd[3] = addr & 0xff;

		res = nor_validateEar(spimctrl, addr);
		if (res < 0) {
			return res;
		}

		xfer.cmd = cmd;
		xfer.cmdLen = 4;
	}
	else {

		cmd[0] = FLASH_CMD_4B_BE;
		cmd[1] = (addr >> 24) & 0xff;
		cmd[2] = (addr >> 16) & 0xff;
		cmd[3] = (addr >> 8) & 0xff;
		cmd[4] = addr & 0xff;

		xfer.cmd = cmd;
		xfer.cmdLen = 5;
	}
	res = nor_writeEnable(spimctrl, write_enable);
	if (res < 0) {
		return res;
	}

	xfer.type = xfer_opWrite;
	xfer.txData = NULL;
	xfer.dataLen = 0;

	res = spimctrl_xfer(spimctrl, &xfer);
	if (res < 0) {
		return res;
	}

	res = nor_waitBusy(spimctrl, timeout);
	return res;
}


int nor_pageProgram(struct spimctrl *spimctrl, addr_t addr, const void *src, size_t len, time_t timeout)
{
	struct xferOp xfer;
	uint8_t cmd[5];
	int res = 0;

	if ((!spimctrl->extendedAddress)) {

		cmd[0] = common.pageProgram;
		cmd[1] = (addr >> 16) & 0xff;
		cmd[2] = (addr >> 8) & 0xff;
		cmd[3] = addr & 0xff;

		int res = nor_validateEar(spimctrl, addr);
		if (res < 0) {
			return res;
		}

		xfer.cmd = cmd;
		xfer.cmdLen = 4;
	}
	else {
		cmd[0] = common.pageProgram;
		cmd[1] = (addr >> 24) & 0xff;
		cmd[2] = (addr >> 16) & 0xff;
		cmd[3] = (addr >> 8) & 0xff;
		cmd[4] = addr & 0xff;

		xfer.cmd = cmd;
		xfer.cmdLen = 5;
	}

	res = nor_writeEnable(spimctrl, write_enable);
	if (res < 0) {
		return res;
	}

	xfer.type = xfer_opWrite;
	xfer.txData = src;
	xfer.dataLen = len;

	res = spimctrl_xfer(spimctrl, &xfer);
	if (res < 0) {
		return res;
	}

	res = nor_waitBusy(spimctrl, timeout);

	return res;
}


static ssize_t nor_readCmd(struct spimctrl *spimctrl, addr_t addr, void *data, size_t size)
{
	struct xferOp xfer;
	uint8_t cmd[5];
	int res = 0;

	if ((!spimctrl->extendedAddress)) {
		res = nor_validateEar(spimctrl, addr);
		if (res < 0) {
			return res;
		}

		cmd[0] = common.readCmd;
		cmd[1] = (addr >> 16) & 0xff;
		cmd[2] = (addr >> 8) & 0xff;
		cmd[3] = addr & 0xff;

		xfer.cmd = cmd;
		xfer.cmdLen = 4;
	}
	else {
		cmd[0] = common.readCmd;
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

	res = spimctrl_xfer(spimctrl, &xfer);

	return res < 0 ? res : (ssize_t)size;
}


static ssize_t nor_readAhb(struct spimctrl *spimctrl, addr_t addr, void *data, size_t size)
{
	if ((!spimctrl->extendedAddress)) {
		int res = nor_validateEar(spimctrl, addr);
		if (res < 0) {
			return res;
		}
	}
	(void)memcpy(data, (uint8_t *)common.base + addr, size);

	return (ssize_t)size;
}


ssize_t nor_readData(struct spimctrl *spimctrl, addr_t addr, void *data, size_t size)
{
	if (!(spimctrl->extendedAddress)) {
		if ((addr & 0xff000000) != ((addr + size - 1) & 0xff000000)) {
			/* If we'd have to change EAR register during read,
			 * read data through command (can be read without EAR change)
			 */
			return nor_readCmd(spimctrl, addr, data, size);
		}
		else {
			/* Direct copy */
			return nor_readAhb(spimctrl, addr, data, size);
		}
	}
	else {
		return nor_readAhb(spimctrl, addr, data, size);
	}
}


static int nor_writeEnhancedVolatileConfReg(struct spimctrl *spimctrl, uint8_t value)
{
	int res;
	struct xferOp xfer;
	uint8_t cmd;

	res = nor_writeEnable(spimctrl, write_enable);
	if (res < 0) {
		return res;
	}

	cmd = FLASH_CMD_WRITE_EVCR;
	xfer.type = xfer_opWrite;
	xfer.cmd = &cmd;
	xfer.cmdLen = 1;
	xfer.txData = &value;
	xfer.dataLen = 1;

	res = spimctrl_xfer(spimctrl, &xfer);
	if (res < 0) {
		return res;
	}

	return 0;
}


static int nor_writeVolatileConfReg(struct spimctrl *spimctrl, uint8_t value)
{
	int res;
	struct xferOp xfer;
	uint8_t cmd;
	uint8_t vcr;

	cmd = FLASH_CMD_RDVCR;
	xfer.type = xfer_opRead;
	xfer.cmd = &cmd;
	xfer.cmdLen = 1;
	xfer.rxData = &vcr;
	xfer.dataLen = 1;

	res = spimctrl_xfer(spimctrl, &xfer);
	if (res < 0) {
		return res;
	}

	vcr = (vcr & ~(0xFu << 4)) | ((value & 0xFu) << 4);

	res = nor_writeEnable(spimctrl, write_enable);
	if (res < 0) {
		return res;
	}

	cmd = FLASH_CMD_WRITE_VCONFREG;
	xfer.type = xfer_opWrite;
	xfer.cmd = &cmd;
	xfer.cmdLen = 1;
	xfer.txData = &vcr;
	xfer.dataLen = 1;

	res = spimctrl_xfer(spimctrl, &xfer);
	if (res < 0) {
		return res;
	}

	res = nor_waitBusy(spimctrl, 100);
	if (res < 0) {
		return res;
	}

	return 0;
}


static int nor_readEVCR(struct spimctrl *spimctrl, uint8_t *val)
{
	int res;
	struct xferOp xfer;
	uint8_t rx = 0;
	const uint8_t cmd = FLASH_CMD_RDEVCR;

	xfer.type = xfer_opRead;
	xfer.cmd = &cmd;
	xfer.cmdLen = 1;
	xfer.rxData = &rx;
	xfer.dataLen = 1;

	res = spimctrl_xfer(spimctrl, &xfer);
	if (res < 0) {
		return res;
	}

	*val = rx;

	return 0;
}


static int nor_validateEVCR(struct spimctrl *spimctrl, SPIMode_t spiMode)
{
	int res;
	uint8_t checkEvcr = 0;
	res = nor_readEVCR(spimctrl, &checkEvcr);
	if (res < 0) {
		return res;
	}

	const uint8_t mask = 0xFFu;
	uint8_t expectedBits = mask;

	switch (spiMode) {
		case BSPI_MODE:
			break;
		case DOUT_MODE:
			expectedBits &= ~EVCR_DQ3_MASK;
			break;
		case DSPI_MODE:
			expectedBits &= ~EVCR_DUAL_MASK;
			expectedBits &= ~EVCR_DQ3_MASK;
			break;
		case QOUT_MODE:
			expectedBits &= ~EVCR_DQ3_MASK;
			break;
		case QSPI_MODE:
			expectedBits &= ~EVCR_QUAD_MASK;
			expectedBits &= ~EVCR_DQ3_MASK;
			break;
		default:
			return -EINVAL;
	}

	if (checkEvcr != expectedBits) {
		LOG_ERROR("EVCR write mismatch! Got: 0x%02x\n", checkEvcr);
		return -EIO;
	}

	return 0;
}


static void setReadWriteOps(struct spimctrl *spimctrl, SPIMode_t spiMode)
{
	switch (spiMode) {
		case BSPI_MODE:
			if (!(spimctrl->extendedAddress)) {
				common.readCmd = FLASH_CMD_READ;
				common.pageProgram = FLASH_CMD_PP;
			}
			else {
				common.readCmd = FLASH_CMD_4B_READ;
				common.pageProgram = FLASH_CMD_4B_PP;
			}

			break;
		case DOUT_MODE:
			if (!(spimctrl->extendedAddress)) {
				common.readCmd = FLASH_CMD_DOUTPUT_FASTREAD;
				common.pageProgram = FLASH_CMD_PP;
			}
			else {
				common.readCmd  = FLASH_CMD_4B_DOUTPUT_FASTREAD;
				common.pageProgram = FLASH_CMD_4B_PP;
			}

			break;
		case DSPI_MODE:
			if (!(spimctrl->extendedAddress)) {
				common.readCmd  = FLASH_CMD_DIO_FASTREAD;
				common.pageProgram = FLASH_CMD_DIN_FP;
			}
			else {
				common.readCmd  = FLASH_CMD_4B_DIO_FASTREAD;
				common.pageProgram = FLASH_CMD_4B_PP;
			}

			break;
		case QOUT_MODE:
			if (!(spimctrl->extendedAddress)) {
				common.readCmd  = FLASH_CMD_QOUTPUT_FASTREAD;
				common.pageProgram = FLASH_CMD_PP;
			}
			else {
				common.readCmd = FLASH_CMD_4B_QOUTPUT_FASTREAD;
				common.pageProgram = FLASH_CMD_4B_PP;
			}

			break;
		case QSPI_MODE:
			if (!(spimctrl->extendedAddress)) {
				common.readCmd  = FLASH_CMD_QIO_FASTREAD;
				common.pageProgram = FLASH_CMD_EXTENDED_QIN_FP;
			}
			else {
				common.readCmd  = FLASH_CMD_4B_QIO_FASTREAD;
				common.pageProgram = FLASH_CMD_4B_PP; // FLASH_CMD_4B_EXTENDED_QIN_FP
			}

			break;
		default:
			break;
	}
}


int nor_selSPIMode(struct spimctrl *spimctrl, SPIMode_t spiMode)
{
	int res;
	uint8_t evcr = 0xFF;
	uint8_t dummyCycles = 0;

	switch (spiMode) {
		case BSPI_MODE:
			res = nor_writeEnhancedVolatileConfReg(spimctrl, evcr);
			if (res < 0) {
				return res;
			}

			setReadWriteOps(spimctrl, BSPI_MODE);
			spimctrl_setSpiMode(spimctrl, BSPI_MODE, dummyCycles, common.readCmd, common.pageProgram);

			break;
		case DOUT_MODE:
			dummyCycles = 1;
			res = nor_writeVolatileConfReg(spimctrl, dummyCycles);
			if (res < 0) {
				return res;
			}

			evcr &= ~EVCR_DQ3_MASK;
			res = nor_writeEnhancedVolatileConfReg(spimctrl, evcr);
			if (res < 0) {
				return res;
			}

			setReadWriteOps(spimctrl, DOUT_MODE);
			spimctrl_setSpiMode(spimctrl, DOUT_MODE, dummyCycles, common.readCmd, common.pageProgram);

			break;
		case DSPI_MODE:
			dummyCycles = 1;
			res = nor_writeVolatileConfReg(spimctrl, dummyCycles);
			if (res < 0) {
				return res;
			}

			evcr &= ~EVCR_DUAL_MASK;
			evcr &= ~EVCR_DQ3_MASK;
			res = nor_writeEnhancedVolatileConfReg(spimctrl, evcr);
			if (res < 0) {
				return res;
			}

			setReadWriteOps(spimctrl, DSPI_MODE);
			spimctrl_setSpiMode(spimctrl, DSPI_MODE, dummyCycles, common.readCmd , common.pageProgram);

			break;
		case QOUT_MODE:
			dummyCycles = 1;
			res = nor_writeVolatileConfReg(spimctrl, dummyCycles);
			if (res < 0) {
				return res;
			}

			evcr &= ~EVCR_DQ3_MASK;
			res = nor_writeEnhancedVolatileConfReg(spimctrl, evcr);
			if (res < 0) {
				return res;
			}

			setReadWriteOps(spimctrl, QOUT_MODE);
			spimctrl_setSpiMode(spimctrl, QOUT_MODE, dummyCycles, common.readCmd , common.pageProgram);

			break;
		case QSPI_MODE:
			dummyCycles = 1;
			res = nor_writeVolatileConfReg(spimctrl, dummyCycles);
			if (res < 0) {
				return res;
			}

			evcr &= ~EVCR_QUAD_MASK;
			evcr &= ~EVCR_DQ3_MASK;
			res = nor_writeEnhancedVolatileConfReg(spimctrl, evcr);
			if (res < 0) {
				return res;
			}

			setReadWriteOps(spimctrl, QSPI_MODE);
			spimctrl_setSpiMode(spimctrl, QSPI_MODE, dummyCycles, common.readCmd , common.pageProgram);

			break;
		default:
			LOG_ERROR("No such SPI mode \n");
			return -EINVAL;
	}

	res = nor_waitBusy(spimctrl, 100);
	if (res < 0) {
		return res;
	}

	res = nor_validateEVCR(spimctrl, spiMode);
	if (res < 0) {
		return res;
	}

	return res;
}


// void nor_forceRecoveryToSingleSPI(struct spimctrl *spimctrl)
// {
// 	int res;
// 	uint8_t checkEvcr = 0;

// 	uint8_t dummyCycles = 1;
// 	uint8_t readCmd;
// 	uint8_t writeCmd;

// 	res = nor_readEVCR(spimctrl, &checkEvcr);
// 	printf("EVCR: %d\n", checkEvcr);
// 	if (res < 0) {
// 		printf("niezbyt \n");
// 	}

// 	struct xferOp xfer;
// 	uint8_t cmd;
// 	uint8_t evcr = 0xFF;

// 	memset(&xfer, 0, sizeof(xfer));
// 	xfer.type = xfer_opWrite;

// 	if (!(spimctrl->extendedAddress)) {
// 		readCmd = FLASH_CMD_QIO_FASTREAD;
// 		writeCmd = FLASH_CMD_EXTENDED_QIN_FP;
// 	}
// 	else {
// 		readCmd = FLASH_CMD_4B_QIO_FASTREAD;
// 		writeCmd = FLASH_CMD_4B_PP;
// 	}
// 	spimctrl_setSpiMode(spimctrl, QSPI_MODE, dummyCycles, readCmd, writeCmd);

// 	cmd = FLASH_CMD_RESET_QUADIO;
// 	xfer.cmd = &cmd;
// 	xfer.cmdLen = 1;
// 	xfer.txData = NULL;
// 	xfer.dataLen = 0;
// 	spimctrl_xfer(spimctrl, &xfer);

// 	res = nor_readEVCR(spimctrl, &checkEvcr);
// 	printf("EVCR: %d\n", checkEvcr);
// 	if (res < 0) {
// 		printf("niezbyt \n");
// 	}

// 	if (!(spimctrl->extendedAddress)) {
// 		readCmd = FLASH_CMD_DIO_FASTREAD;
// 		writeCmd = FLASH_CMD_DIN_FP;
// 	}
// 	else {
// 		readCmd = FLASH_CMD_4B_DIO_FASTREAD;
// 		writeCmd = FLASH_CMD_4B_PP;
// 	}
// 	spimctrl_setSpiMode(spimctrl, DSPI_MODE, dummyCycles, readCmd, writeCmd);

// 	cmd = FLASH_CMD_WREN;
// 	xfer.cmd = &cmd;
// 	xfer.cmdLen = 1;
// 	xfer.txData = NULL;
// 	xfer.dataLen = 0;
// 	spimctrl_xfer(spimctrl, &xfer);

// 	cmd = FLASH_CMD_WRITE_EVCR;
// 	xfer.cmd = &cmd;
// 	xfer.cmdLen = 1;
// 	xfer.txData = &evcr;
// 	xfer.dataLen = 1;
// 	spimctrl_xfer(spimctrl, &xfer);

// 	res = nor_readEVCR(spimctrl, &checkEvcr);
// 	printf("EVCR: %d\n", checkEvcr);
// 	if (res < 0) {
// 		printf("niezbyt \n");
// 	}

// 	if (!(spimctrl->extendedAddress)) {
// 		readCmd = FLASH_CMD_READ;
// 		writeCmd = FLASH_CMD_PP;
// 	}
// 	else {
// 		readCmd = FLASH_CMD_4B_READ;
// 		writeCmd = FLASH_CMD_4B_PP;
// 	}
// 	spimctrl_setSpiMode(spimctrl, BSPI_MODE, dummyCycles, readCmd, writeCmd);

// 	cmd = FLASH_CMD_WREN;
// 	xfer.cmd = &cmd;
// 	xfer.cmdLen = 1;
// 	xfer.txData = NULL;
// 	xfer.dataLen = 0;
// 	spimctrl_xfer(spimctrl, &xfer);

// 	cmd = FLASH_CMD_WRITE_EVCR;
// 	xfer.cmd = &cmd;
// 	xfer.cmdLen = 1;
// 	xfer.txData = &evcr;
// 	xfer.dataLen = 1;
// 	spimctrl_xfer(spimctrl, &xfer);

// 	res = nor_readEVCR(spimctrl, &checkEvcr);
// 	printf("EVCR: %d\n", checkEvcr);
// 	if (res < 0) {
// 		printf("niezbyt \n");
// 	}

// 	xfer.txData = NULL;
// 	xfer.dataLen = 0;
// 	xfer.cmdLen = 1;

// 	cmd = FLASH_CMD_RSTEN;
// 	xfer.cmd = &cmd;
// 	spimctrl_xfer(spimctrl, &xfer);

// 	cmd = FLASH_CMD_RST;
// 	xfer.cmd = &cmd;
// 	spimctrl_xfer(spimctrl, &xfer);

// 	res = nor_readEVCR(spimctrl, &checkEvcr);
// 	printf("EVCR: %d\n", checkEvcr);
// 	if (res < 0) {
// 		printf("niezbyt \n");
// 	}

// 	usleep(100);
// }


void nor_forceRecoveryToSingleSPI(struct spimctrl *spimctrl)
{
	int res;
	uint8_t checkEvcr = 0;
	uint8_t dummyCycles = 0;

	res = nor_readEVCR(spimctrl, &checkEvcr);
	if (res < 0) {
	}

	struct xferOp xfer;
	uint8_t cmd;
	uint8_t evcr = 0xFF;

	memset(&xfer, 0, sizeof(xfer));
	xfer.type = xfer_opWrite;

	setReadWriteOps(spimctrl, QSPI_MODE);
	spimctrl_setSpiMode(spimctrl, QSPI_MODE, dummyCycles, common.readCmd, common.pageProgram);

	cmd = FLASH_CMD_RESET_QUADIO;
	xfer.cmd = &cmd;
	xfer.cmdLen = 1;
	xfer.txData = NULL;
	xfer.dataLen = 0;
	spimctrl_xfer(spimctrl, &xfer);

	res = nor_readEVCR(spimctrl, &checkEvcr);
	if (res < 0) {

	}

	setReadWriteOps(spimctrl, DSPI_MODE);
	spimctrl_setSpiMode(spimctrl, DSPI_MODE, dummyCycles, common.readCmd, common.pageProgram);

	cmd = FLASH_CMD_WREN;
	xfer.cmd = &cmd;
	xfer.cmdLen = 1;
	xfer.txData = NULL;
	xfer.dataLen = 0;
	spimctrl_xfer(spimctrl, &xfer);

	cmd = FLASH_CMD_WRITE_EVCR;
	xfer.cmd = &cmd;
	xfer.cmdLen = 1;
	xfer.txData = &evcr;
	xfer.dataLen = 1;
	spimctrl_xfer(spimctrl, &xfer);

	res = nor_readEVCR(spimctrl, &checkEvcr);
	if (res < 0) {
	}

	setReadWriteOps(spimctrl, BSPI_MODE);
	spimctrl_setSpiMode(spimctrl, BSPI_MODE, dummyCycles, common.readCmd, common.pageProgram);

	cmd = FLASH_CMD_WREN;
	xfer.cmd = &cmd;
	xfer.cmdLen = 1;
	xfer.txData = NULL;
	xfer.dataLen = 0;
	spimctrl_xfer(spimctrl, &xfer);

	cmd = FLASH_CMD_WRITE_EVCR;
	xfer.cmd = &cmd;
	xfer.cmdLen = 1;
	xfer.txData = &evcr;
	xfer.dataLen = 1;
	spimctrl_xfer(spimctrl, &xfer);

	res = nor_readEVCR(spimctrl, &checkEvcr);
	if (res < 0) {
	}

	xfer.txData = NULL;
	xfer.dataLen = 0;
	xfer.cmdLen = 1;

	cmd = FLASH_CMD_RSTEN;
	xfer.cmd = &cmd;
	spimctrl_xfer(spimctrl, &xfer);

	cmd = FLASH_CMD_RST;
	xfer.cmd = &cmd;
	spimctrl_xfer(spimctrl, &xfer);

	res = nor_readEVCR(spimctrl, &checkEvcr);
	if (res < 0) {
	}

	usleep(100);
}


static int nor_setOutputDriverStrength(struct spimctrl *spimctrl, OutputDriverStrength_t impedance)
{
	int res;
	struct xferOp xfer;
	uint8_t cmd;
	uint8_t evcr = 0xFF;

	switch (impedance) {
		case HIGH_IMPED:
			evcr = 0xFC;
			break;

		case MEDIUM_IMPED:
			evcr = 0xFE;
			break;

		case LOW_IMPED:
			evcr = 0xFF;
			break;

		default:
			break;
	}

	memset(&xfer, 0, sizeof(xfer));
	xfer.type = xfer_opWrite;

	res = nor_writeEnable(spimctrl, write_enable);
	if (res < 0) {
		return res;
	}

	cmd = FLASH_CMD_WRITE_EVCR;
	xfer.cmd = &cmd;
	xfer.cmdLen = 1;
	xfer.txData = &evcr;
	xfer.dataLen = 1;

	res = spimctrl_xfer(spimctrl, &xfer);
	if (res < 0) {
		return res;
	}

	res = 0;

	return res;
}


static int nor_probe(struct _storage_devCtx_t *ctx)
{
	int res;
	uint32_t jedecId = 0;

	res = nor_readId(ctx->spimctrl, &jedecId);
	if (res < 0) {
		return res;
	}

	if (!(ctx->spimctrl->extendedAddress)) {
		res = nor_readEAR(ctx->spimctrl, &ctx->spimctrl->ear);
		if (res < 0) {
			return res;
		}
	}

	res = -ENXIO;
	for (size_t i = 0; i < sizeof(flashInfo) / sizeof(flashInfo[0]); ++i) {
		if ((flashInfo[i].jedecId & 0x00FFFFFFu) == (jedecId & 0x00FFFFFFu)) {
			ctx->flash_data.sfdp = &flashInfo[i];
			activeDeviceIdx = i;
			res = 0;
			break;
		}
	}
	printf("ID %d\n", jedecId);

	if (res != 0) {
		LOG_ERROR("failed to  ");
		return res;
	}

	return 0;
}


void nor_printInfo(const struct _storage_devCtx_t *ctx)
{
	int res;
	uint32_t jedecId = 0;

	res = nor_readId(ctx->spimctrl, &jedecId);
	if (res < 0) {
		return;
	}

	const char *pVendor = "Unknown";
	uint8_t vendorId = (uint8_t)(jedecId & 0xffu);

	for (size_t i = 0; nor_vendors[i]; ++i) {
		if ((uint8_t)nor_vendors[i][0] == vendorId) {
			pVendor = &nor_vendors[i][2];
			break;
		}
	}

	(void)printf("gr765-flashdrv: detected %s %s (0x%x)\n", pVendor, ctx->flash_data.sfdp->name, ctx->flash_data.sfdp->jedecId);
}


int nor_flash_init(struct _storage_devCtx_t *ctx, addr_t flashBase)
{
	int res;

	res = nor_probe(ctx);
	if (res != 0) {
		return res;
	}

	common.base = mmap(NULL, ((ctx->flash_data.sfdp->totalSz) * (ctx->flash_data.sfdp->stacked)), PROT_READ | PROT_WRITE, MAP_DEVICE | MAP_PHYSMEM | MAP_ANONYMOUS, -1, flashBase);
	if (common.base == MAP_FAILED) {
		LOG_ERROR("failed to map flash");
		return -ENOMEM;
	}

	nor_selectAddressMode(ctx->spimctrl);

	nor_selSPIMode(ctx->spimctrl, BSPI_MODE);

	setReadWriteOps(ctx->spimctrl, BSPI_MODE);

	nor_setOutputDriverStrength(ctx->spimctrl, LOW_IMPED);

	return 0;
}


void nor_destroy(struct _storage_devCtx_t *ctx)
{
	spimctrl_destroy(ctx->spimctrl);
	(void)munmap(common.base, ((ctx->flash_data.sfdp->totalSz) * (ctx->flash_data.sfdp->stacked)));
}
