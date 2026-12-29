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

#include <flashdrv/flash-cmds/generic_cmds.h>
#include <flashdrv/flash-cmds/sfdp_cmds.h>
#include <flashdrv/flash-cmds/MT25Q_cmds.h>

#include "flashdrv.h"
#include "generic_nor.h"
#include "sfdp_flash.h"


/* clang-format off */
#if defined(SPIM_LITTLE_ENDIAN) && (SPIM_LITTLE_ENDIAN != 0)
	#define FLASH_ID(vid, pid) ((((pid) & 0xffu) << 16) | ((pid) & 0xff00u) | ((vid) & 0xffu)) /* if little endian */
#else
	#define FLASH_ID(vid, pid) ((((vid) & 0xffu) << 16) | ((pid) & 0xff00u) | ((pid) & 0xffu))
#endif /* SPIM_LITTLE_ENDIAN */

#define EVCR_QUAD_MASK (1u << 7) /* Quad Protocol */
#define EVCR_DUAL_MASK (1u << 6) /* Dual Protocol */
#define EVCR_DQ3_MASK  (1u << 4) /* Hold/Reset on DQ3 */


enum { write_disable = 0, write_enable };


static const char *nor_vendors[] = {
	"\xef" " Winbond",
	"\x20" " Micron",
	"\x9d" " ISSI",
	"\xc2" " Macronix",
	NULL
};
/* clang-format on */


static const struct nor_meta norMeta[] = {
	{ FLASH_ID(0xc2u, 0x2019u), "MX25L25635F", 1 },
	{ FLASH_ID(0x20u, 0xBB21u), "MT25QU01GB", 2 },
};

static struct nor_info sfdpInfo;


static int nor_selectAddressMode(struct spimctrl *spimctrl)
{
	int res;
	uint8_t cmd = 0;
	struct xferOp xfer;

	xfer.type = xfer_opWrite;
	xfer.cmdLen = 1;
	xfer.txData = NULL;
	xfer.rxData = NULL;
	xfer.dataLen = 0;

	if ((!spimctrl->extendedAddress)) {
		cmd = FLASH_CMD_EXIT_4B;
		xfer.cmd = &cmd;

		res = spimctrl_xfer(spimctrl, &xfer);
		if (res < 0) {
			return res;
		}
	}
	else {
		cmd = FLASH_CMD_ENTER_4B;
		xfer.cmd = &cmd;

		res = spimctrl_xfer(spimctrl, &xfer);
		if (res < 0) {
			return res;
		}
	}
	
	return 0;
}


int nor_eraseDie(const struct _storage_devCtx_t *ctx, time_t timeout, uint8_t selDie)
{
	int res;
	uint8_t cmd[5];
	struct xferOp xfer;

	size_t flashSize = (ctx->flash_data.sfdp->totalSz) * 2;

	addr_t addr = 0x00000000u;
	addr_t addr0 = 0x00000000u;
	addr_t addr1 = flashSize / 2;

	if (ctx->flash_data.sfdp->stacked == 1) {
		return -EINVAL;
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

		res = flash_validateEar(ctx, ctx->spimctrl, addr);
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

	res = flash_writeEnable(ctx->spimctrl, write_enable);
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

	return flash_waitBusy(ctx->spimctrl, timeout);
}


int nor_eraseChip(const struct _storage_devCtx_t *ctx, time_t timeout)
{
	int res = -ENODEV;
	struct xferOp xfer;

	if (ctx->flash_data.sfdp->stacked == 1) {
		const uint8_t cmd = FLASH_CMD_CE;
		LOG_INFO("Erasing single chip device \n");

		res = flash_writeEnable(ctx->spimctrl, write_enable);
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

		res = flash_waitBusy(ctx->spimctrl, timeout);
		if (res < 0) {
			return res;
		}
	}
	else if (ctx->flash_data.sfdp->stacked == 2){
		LOG_INFO("Erasing stacked device \n");
		res = nor_eraseDie(ctx, timeout, 0);
		if (res < 0) {
			return res;
		}

		res = nor_eraseDie(ctx, timeout, 1);
		if (res < 0) {
			return res;
		}
	}

	return res;
}


int nor_eraseSubSector(const struct _storage_devCtx_t *ctx, addr_t addr, time_t timeout)
{
	int res;
	uint8_t cmd[5];
	struct xferOp xfer;

	if ((!ctx->spimctrl->extendedAddress)) {
		cmd[0] = FLASH_CMD_SE;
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
		cmd[0] = FLASH_CMD_4B_SE;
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
	xfer.txData = NULL;
	xfer.dataLen = 0;

	res = spimctrl_xfer(ctx->spimctrl, &xfer);
	if (res < 0) {
		return res;
	}

	return flash_waitBusy(ctx->spimctrl, timeout);
}


int nor_eraseSector(const struct _storage_devCtx_t *ctx, addr_t addr, time_t timeout)
{
	int res;
	uint8_t cmd[5];
	struct xferOp xfer;

	if ((!ctx->spimctrl->extendedAddress)) {
		cmd[0] = FLASH_CMD_BE;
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
		cmd[0] = FLASH_CMD_4B_BE;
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
	xfer.txData = NULL;
	xfer.dataLen = 0;

	res = spimctrl_xfer(ctx->spimctrl, &xfer);
	if (res < 0) {
		return res;
	}

	return flash_waitBusy(ctx->spimctrl, timeout);
}


static int nor_writeEnhancedVolatileConfReg(struct spimctrl *spimctrl, uint8_t value)
{
	int res;
	struct xferOp xfer;
	uint8_t cmd;

	res = flash_writeEnable(spimctrl, write_enable);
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

	res = flash_writeEnable(spimctrl, write_enable);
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

	return flash_waitBusy(spimctrl, 100);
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


static uint8_t nor_getDummyCycles(const struct spimctrl *spimctrl, SPIMode_t spiMode)
{
	/* Max clock frequencies (in MHz) for 1..14 dummy cycles */
	static const uint16_t maxFreqMHz[][14] = {
		[DOUT_MODE] = { 79, 97, 106, 115, 125, 134, 143, 152, 162, 166, 166, 166, 166, 166 },
		[DSPI_MODE] = { 60, 77, 86, 97, 106, 115, 125, 134, 143, 152, 162, 166, 166, 166 },
		[QOUT_MODE] = { 44, 61, 78, 97, 106, 115, 125, 134, 143, 152, 162, 166, 166, 166 },
		[QSPI_MODE] = { 39, 48, 58, 69, 78, 86, 97, 106, 115, 125, 134, 143, 156, 166 },
	};

	if (spiMode == BSPI_MODE) {
		/* Standard READ / 4B_READ does not use dummy cycles */
		return 0;
	}

	uint32_t clkHz = spimctrl_getScaler(spimctrl);
	for (uint8_t cycles = 1; cycles <= 14; cycles++) {
		if (clkHz <= ((uint32_t)maxFreqMHz[spiMode][cycles - 1] * 1000000u)) {
			return cycles;
		}
	}

	return 14;
}


static void setReadWriteOps(struct _storage_devCtx_t *ctx, SPIMode_t spiMode)
{
	switch (spiMode) {
		case BSPI_MODE:
			if (!(ctx->spimctrl->extendedAddress)) {
				ctx->common.readCmd = FLASH_CMD_READ;
				ctx->common.pageProgram = FLASH_CMD_PP;
			}
			else {
				ctx->common.readCmd = FLASH_CMD_4B_READ;
				ctx->common.pageProgram = FLASH_CMD_4B_PP;
			}
			break;
		case DOUT_MODE:
			if (!(ctx->spimctrl->extendedAddress)) {
				ctx->common.readCmd = FLASH_CMD_DOUTPUT_FASTREAD;
				ctx->common.pageProgram = FLASH_CMD_PP;
			}
			else {
				ctx->common.readCmd = FLASH_CMD_4B_DOUTPUT_FASTREAD;
				ctx->common.pageProgram = FLASH_CMD_4B_PP;
			}
			break;
		case DSPI_MODE:
			if (!(ctx->spimctrl->extendedAddress)) {
				ctx->common.readCmd = FLASH_CMD_DIO_FASTREAD;
				ctx->common.pageProgram = FLASH_CMD_DIN_FP;
			}
			else {
				ctx->common.readCmd = FLASH_CMD_4B_DIO_FASTREAD;
				ctx->common.pageProgram = FLASH_CMD_4B_PP;
			}
			break;
		case QOUT_MODE:
			if (!(ctx->spimctrl->extendedAddress)) {
				ctx->common.readCmd = FLASH_CMD_QOUTPUT_FASTREAD;
				ctx->common.pageProgram = FLASH_CMD_PP;
			}
			else {
				ctx->common.readCmd = FLASH_CMD_4B_QOUTPUT_FASTREAD;
				ctx->common.pageProgram = FLASH_CMD_4B_PP;
			}
			break;
		case QSPI_MODE:
			if (!(ctx->spimctrl->extendedAddress)) {
				ctx->common.readCmd = FLASH_CMD_QIO_FASTREAD;
				ctx->common.pageProgram = FLASH_CMD_EXTENDED_QIN_FP;
			}
			else {
				ctx->common.readCmd = FLASH_CMD_4B_QIO_FASTREAD;
				ctx->common.pageProgram = FLASH_CMD_4B_EXTENDED_QIN_FP;
			}
			break;
		default:
			break;
	}
}


int nor_selSPIMode(struct _storage_devCtx_t *ctx, SPIMode_t spiMode)
{
	int res;
	uint8_t evcr = 0xFF;
	uint8_t dummyCycles = 0;

	switch (spiMode) {
		case BSPI_MODE:
			res = nor_writeEnhancedVolatileConfReg(ctx->spimctrl, evcr);
			if (res < 0) {
				return res;
			}

			setReadWriteOps(ctx, BSPI_MODE);
			spimctrl_setSpiMode(ctx->spimctrl, BSPI_MODE, dummyCycles, ctx->common.readCmd, ctx->common.pageProgram);
			break;
		case DOUT_MODE:
			dummyCycles = nor_getDummyCycles(ctx->spimctrl, DOUT_MODE);
			res = nor_writeVolatileConfReg(ctx->spimctrl, dummyCycles);
			if (res < 0) {
				return res;
			}

			evcr &= ~EVCR_DQ3_MASK;
			res = nor_writeEnhancedVolatileConfReg(ctx->spimctrl, evcr);
			if (res < 0) {
				return res;
			}

			setReadWriteOps(ctx, DOUT_MODE);
			spimctrl_setSpiMode(ctx->spimctrl, DOUT_MODE, dummyCycles, ctx->common.readCmd, ctx->common.pageProgram);
			break;
		case DSPI_MODE:
			dummyCycles = nor_getDummyCycles(ctx->spimctrl, DSPI_MODE);
			res = nor_writeVolatileConfReg(ctx->spimctrl, dummyCycles);
			if (res < 0) {
				return res;
			}

			evcr &= ~EVCR_DUAL_MASK;
			evcr &= ~EVCR_DQ3_MASK;
			res = nor_writeEnhancedVolatileConfReg(ctx->spimctrl, evcr);
			if (res < 0) {
				return res;
			}

			setReadWriteOps(ctx, DSPI_MODE);
			spimctrl_setSpiMode(ctx->spimctrl, DSPI_MODE, dummyCycles, ctx->common.readCmd, ctx->common.pageProgram);
			break;
		case QOUT_MODE:
			dummyCycles = nor_getDummyCycles(ctx->spimctrl, QOUT_MODE);
			res = nor_writeVolatileConfReg(ctx->spimctrl, dummyCycles);
			if (res < 0) {
				return res;
			}

			evcr &= ~EVCR_DQ3_MASK;
			res = nor_writeEnhancedVolatileConfReg(ctx->spimctrl, evcr);
			if (res < 0) {
				return res;
			}

			setReadWriteOps(ctx, QOUT_MODE);
			spimctrl_setSpiMode(ctx->spimctrl, QOUT_MODE, dummyCycles, ctx->common.readCmd, ctx->common.pageProgram);
			break;
		case QSPI_MODE:
			dummyCycles = nor_getDummyCycles(ctx->spimctrl, QSPI_MODE);
			res = nor_writeVolatileConfReg(ctx->spimctrl, dummyCycles);
			if (res < 0) {
				return res;
			}

			evcr &= ~EVCR_QUAD_MASK;
			evcr &= ~EVCR_DQ3_MASK;
			res = nor_writeEnhancedVolatileConfReg(ctx->spimctrl, evcr);
			if (res < 0) {
				return res;
			}

			setReadWriteOps(ctx, QSPI_MODE);
			spimctrl_setSpiMode(ctx->spimctrl, QSPI_MODE, dummyCycles, ctx->common.readCmd, ctx->common.pageProgram);
			break;
		default:
			LOG_ERROR("No such SPI mode \n");
			return -EINVAL;
	}

	res = flash_waitBusy(ctx->spimctrl, 100);
	if (res < 0) {
		return res;
	}

	return nor_validateEVCR(ctx->spimctrl, spiMode);
}


void nor_forceRecoveryToSingleSPI(struct _storage_devCtx_t *ctx)
{
	int res;
	uint8_t checkEvcr = 0;
	uint8_t dummyCycles = 0;

	res = nor_readEVCR(ctx->spimctrl, &checkEvcr);
	if (res < 0) {
		LOG_ERROR("Unable to read EVCR \n");
		return;
	}

	struct xferOp xfer;
	uint8_t cmd;
	uint8_t evcr = 0xFF;

	memset(&xfer, 0, sizeof(xfer));
	xfer.type = xfer_opWrite;

	setReadWriteOps(ctx, QSPI_MODE);
	spimctrl_setSpiMode(ctx->spimctrl, QSPI_MODE, dummyCycles, ctx->common.readCmd, ctx->common.pageProgram);

	cmd = FLASH_CMD_RESET_QUADIO;
	xfer.cmd = &cmd;
	xfer.cmdLen = 1;
	xfer.txData = NULL;
	xfer.dataLen = 0;
	res = spimctrl_xfer(ctx->spimctrl, &xfer);
	if (res < 0) {
		LOG_ERROR("Xfer failed \n");
		return;
	}

	res = nor_readEVCR(ctx->spimctrl, &checkEvcr);
	if (res < 0) {
		LOG_ERROR("Unable to read EVCR \n");
		return;
	}

	setReadWriteOps(ctx, DSPI_MODE);
	spimctrl_setSpiMode(ctx->spimctrl, DSPI_MODE, dummyCycles, ctx->common.readCmd, ctx->common.pageProgram);

	cmd = FLASH_CMD_WREN;
	xfer.cmd = &cmd;
	xfer.cmdLen = 1;
	xfer.txData = NULL;
	xfer.dataLen = 0;
	res = spimctrl_xfer(ctx->spimctrl, &xfer);
	if (res < 0) {
		LOG_ERROR("Xfer failed \n");
		return;
	}

	cmd = FLASH_CMD_WRITE_EVCR;
	xfer.cmd = &cmd;
	xfer.cmdLen = 1;
	xfer.txData = &evcr;
	xfer.dataLen = 1;
	res = spimctrl_xfer(ctx->spimctrl, &xfer);
	if (res < 0) {
		LOG_ERROR("Xfer failed \n");
		return;
	}

	res = nor_readEVCR(ctx->spimctrl, &checkEvcr);
	if (res < 0) {
		return;
	}

	setReadWriteOps(ctx, BSPI_MODE);
	spimctrl_setSpiMode(ctx->spimctrl, BSPI_MODE, dummyCycles, ctx->common.readCmd, ctx->common.pageProgram);

	cmd = FLASH_CMD_WREN;
	xfer.cmd = &cmd;
	xfer.cmdLen = 1;
	xfer.txData = NULL;
	xfer.dataLen = 0;
	res = spimctrl_xfer(ctx->spimctrl, &xfer);
	if (res < 0) {
		LOG_ERROR("Unable to read EVCR \n");
		return;
	}

	cmd = FLASH_CMD_WRITE_EVCR;
	xfer.cmd = &cmd;
	xfer.cmdLen = 1;
	xfer.txData = &evcr;
	xfer.dataLen = 1;
	res = spimctrl_xfer(ctx->spimctrl, &xfer);
	if (res < 0) {
		LOG_ERROR("Xfer failed \n");
		return;
	}

	res = nor_readEVCR(ctx->spimctrl, &checkEvcr);
	if (res < 0) {
		LOG_ERROR("Unable to read EVCR \n");
		return;
	}

	xfer.txData = NULL;
	xfer.dataLen = 0;
	xfer.cmdLen = 1;

	cmd = FLASH_CMD_RSTEN;
	xfer.cmd = &cmd;
	res = spimctrl_xfer(ctx->spimctrl, &xfer);
	if (res < 0) {
		LOG_ERROR("Xfer failed \n");
		return;
	}

	cmd = FLASH_CMD_RST;
	xfer.cmd = &cmd;
	res = spimctrl_xfer(ctx->spimctrl, &xfer);
	if (res < 0) {
		LOG_ERROR("Xfer failed \n");
		return;
	}

	res = nor_readEVCR(ctx->spimctrl, &checkEvcr);
	if (res < 0) {
		LOG_ERROR("Unable to read EVCR \n");
		return;
	}

	usleep(100);
}


static int nor_setOutputDriverStrength(struct spimctrl *spimctrl, OutputDriverStrength_t impedance)
{
	int res;
	struct xferOp xfer;
	uint8_t cmd;
	uint8_t evcr;

	res = nor_readEVCR(spimctrl, &evcr);
	if (res < 0) {
		return res;
	}

	evcr &= ~0x07u;

	switch (impedance) {
		case HIGH_IMPED:
			evcr |= 0x04u;
			break;

		case MEDIUM_IMPED:
			evcr |= 0x06u;
			break;

		case LOW_IMPED:
			evcr |= 0x07u;
			break;

		default:
			return -EINVAL;
	}

	res = flash_writeEnable(spimctrl, write_enable);
	if (res < 0) {
		return res;
	}

	memset(&xfer, 0, sizeof(xfer));
	cmd = FLASH_CMD_WRITE_EVCR; /* 0x61 */
	xfer.type = xfer_opWrite;
	xfer.cmd = &cmd;
	xfer.cmdLen = 1;
	xfer.txData = &evcr;
	xfer.dataLen = 1;

	res = spimctrl_xfer(spimctrl, &xfer);
	if (res < 0) {
		return res;
	}

	return 0;
}


static int nor_probe(struct _storage_devCtx_t *ctx)
{
	int res;
	uint32_t jedecId = 0;

	res = flash_readId(ctx->spimctrl, &jedecId);
	if (res < 0) {
		return res;
	}

	if (!(ctx->spimctrl->extendedAddress)) {
		res = flash_readEAR(ctx, ctx->spimctrl, &ctx->spimctrl->ear);
		if (res < 0) {
			return res;
		}
	}

	res = sfdp_parseInfo(ctx->spimctrl, &sfdpInfo);
	if (res < 0) {
		return res;
	}

	for (size_t i = 0; i < (sizeof(norMeta) / sizeof(norMeta[0])); ++i) {
		if ((norMeta[i].jedecId & 0x00FFFFFFu) == (jedecId & 0x00FFFFFFu)) {
			sfdpInfo.name = norMeta[i].name;
			sfdpInfo.stacked = norMeta[i].stacked;
			break;
		}
	}

	if (sfdpInfo.stacked > 1) {
		sfdpInfo.totalSz /= sfdpInfo.stacked;
		sfdpInfo.tCE /= sfdpInfo.stacked;
	}

	ctx->flash_data.sfdp = &sfdpInfo;

	return 0;
}


void nor_printInfo(const struct _storage_devCtx_t *ctx)
{
	int res;
	uint32_t jedecId = 0;

	res = flash_readId(ctx->spimctrl, &jedecId);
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
	(void)printf("\n");
	(void)printf("gr765-flashdrv: %s %zuB page=%zuB sub=%zuB sect=%zuB tPP=%lld tSsE=%lld tSE=%lld tCE=%lld\n",
		ctx->flash_data.sfdp->name,
		ctx->flash_data.sfdp->totalSz,
		ctx->flash_data.sfdp->pageSz,
		ctx->flash_data.sfdp->subsectorSz,
		ctx->flash_data.sfdp->sectorSz,
		(long long)ctx->flash_data.sfdp->tPP,
		(long long)ctx->flash_data.sfdp->tSsE,
		(long long)ctx->flash_data.sfdp->tSE,
		(long long)ctx->flash_data.sfdp->tCE);
	(void)printf("\n");
}


int nor_flash_init(struct _storage_devCtx_t *ctx, addr_t flashBase)
{
	int res;

	ctx->common.readEar = FLASH_CMD_RDEAR;
	ctx->common.writeEar = FLASH_CMD_WREAR;

	res = nor_probe(ctx);
	if (res != 0) {
		return res;
	}

	ctx->common.base = mmap(NULL, ((ctx->flash_data.sfdp->totalSz) * (ctx->flash_data.sfdp->stacked)), PROT_READ | PROT_WRITE, MAP_DEVICE | MAP_PHYSMEM | MAP_ANONYMOUS, -1, flashBase);
	if (ctx->common.base == MAP_FAILED) {
		LOG_ERROR("failed to map flash");
		return -ENOMEM;
	}

	setReadWriteOps(ctx, BSPI_MODE);

	res = nor_selSPIMode(ctx, BSPI_MODE);
	if (res != 0) {
		return res;
	}

	res = nor_selectAddressMode(ctx->spimctrl);
	if (res != 0) {
		return res;
	}

	res = nor_setOutputDriverStrength(ctx->spimctrl, LOW_IMPED);
	if (res != 0) {
		return res;
	}

	return 0;
}


void nor_destroy(struct _storage_devCtx_t *ctx)
{
	spimctrl_destroy(ctx->spimctrl);
	(void)munmap(ctx->common.base, ((ctx->flash_data.sfdp->totalSz) * (ctx->flash_data.sfdp->stacked)));
}