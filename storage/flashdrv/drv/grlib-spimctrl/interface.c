/*
 * Phoenix-RTOS
 *
 * Interface wrapping around CFI and SFDP compatible flash devices.
 * 
 * TBD: if more standards are supported, a virtual table shall be implemented.
 *
 * Copyright 2026 Phoenix Systems
 * Author: Amelia Waszkowska
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */


#define LOG_MODULE "interface"

#include <string.h>

#include "interface.h"
#include "flashdrv.h"


struct flash_ops {
	int (*init)(struct _storage_devCtx_t *ctx, addr_t flashBase);
	void (*destroy)(struct _storage_devCtx_t *ctx);
	time_t (*timeout)(const struct _storage_devCtx_t *ctx, flashTimeout_t timeoutWhat);
	size_t (*segmSize)(const struct _storage_devCtx_t *ctx, segmSize_t sizeWhat);
	const char *(*name)(const struct _storage_devCtx_t *ctx);
	int (*selSpiMode)(struct _storage_devCtx_t *ctx, SPIMode_t spiMode);
	int (*chipErase)(const struct _storage_devCtx_t *ctx, time_t timeout);
	int (*sectorErase)(const struct _storage_devCtx_t *ctx, addr_t addr, time_t timeout);
	size_t (*size)(const struct _storage_devCtx_t *ctx);
	void (*printInfo)(const struct _storage_devCtx_t *ctx);
};


/* --- CFI helpers --- */

static time_t cfi_timeout(const struct _storage_devCtx_t *ctx, flashTimeout_t timeoutWhat)
{
	switch (timeoutWhat) {
		case pageProgram:
			return CFI_TIMEOUT_MAX_PROGRAM(ctx->flash_data.cfi.toutTypical.bufWrite, ctx->flash_data.cfi.toutMax.bufWrite);
		case eraseChip:
			return CFI_TIMEOUT_MAX_ERASE(ctx->flash_data.cfi.toutTypical.chipErase, ctx->flash_data.cfi.toutMax.chipErase);
		case eraseSector:
			return CFI_TIMEOUT_MAX_ERASE(ctx->flash_data.cfi.toutTypical.blkErase, ctx->flash_data.cfi.toutMax.blkErase);
		default:
			return 0;
	}
}

static size_t cfi_segmSize(const struct _storage_devCtx_t *ctx, segmSize_t sizeWhat)
{
	switch (sizeWhat) {
		case bufSize:
			return CFI_SIZE(ctx->flash_data.cfi.bufSz);
		case sectSize:
			return ctx->sectorsz;
		default:
			return 0;
	}
}

static const char *cfi_name(const struct _storage_devCtx_t *ctx)
{
	return ctx->dev->name;
}

static int cfi_selSpiMode(struct _storage_devCtx_t *ctx, SPIMode_t spiMode)
{
	(void)ctx;
	(void)spiMode;
	LOG_INFO("No other mode to select, stay in default mode \n");
	return 0;
}

static size_t cfi_size(const struct _storage_devCtx_t *ctx)
{
	return CFI_SIZE(ctx->flash_data.cfi.chipSz);
}


/* --- SFDP helpers --- */

static time_t sfdp_timeout(const struct _storage_devCtx_t *ctx, flashTimeout_t timeoutWhat)
{
	switch (timeoutWhat) {
		case pageProgram:
			return ctx->flash_data.sfdp->tPP;
		case eraseChip:
			return ctx->flash_data.sfdp->tCE * ctx->flash_data.sfdp->stacked;
		case eraseSector:
			return ctx->flash_data.sfdp->tSE;
		default:
			return 0;
	}
}

static size_t sfdp_segmSize(const struct _storage_devCtx_t *ctx, segmSize_t sizeWhat)
{
	switch (sizeWhat) {
		case bufSize:
			return ctx->flash_data.sfdp->pageSz;
		case sectSize:
			return ctx->flash_data.sfdp->sectorSz;
		default:
			return 0;
	}
}

static const char *sfdp_name(const struct _storage_devCtx_t *ctx)
{
	return ctx->flash_data.sfdp->name;
}

static size_t sfdp_size(const struct _storage_devCtx_t *ctx)
{
	return ctx->flash_data.sfdp->totalSz * ctx->flash_data.sfdp->stacked;
}


/* --- Vtables --- */

static const struct flash_ops cfi_ops = {
	.init = cfi_flash_init,
	.destroy = cfi_flash_destroy,
	.timeout = cfi_timeout,
	.segmSize = cfi_segmSize,
	.name = cfi_name,
	.selSpiMode = cfi_selSpiMode,
	.chipErase = cfi_flash_chipErase,
	.sectorErase = cfi_flash_sectorErase,
	.size = cfi_size,
	.printInfo = cfi_flash_printInfo,
};

static const struct flash_ops sfdp_ops = {
	.init = nor_flash_init,
	.destroy = nor_destroy,
	.timeout = sfdp_timeout,
	.segmSize = sfdp_segmSize,
	.name = sfdp_name,
	.selSpiMode = nor_selSPIMode,
	.chipErase = nor_eraseChip,
	.sectorErase = nor_eraseSector,
	.size = sfdp_size,
	.printInfo = nor_printInfo,
};


static int readSFDP(struct _storage_devCtx_t *ctx)
{
	int res;
	struct xferOp xfer;
	uint8_t cmd[5] = { FLASH_CMD_RDSFDP, 0x00, 0x00, 0x00, 0x00 };
	uint8_t header[4] = { 0 };

    xfer.type = xfer_opRead;
    xfer.cmd = cmd;
    xfer.cmdLen = sizeof(cmd);
    xfer.rxData = header;
    xfer.dataLen = sizeof(header);

	res = spimctrl_xfer(ctx->spimctrl, &xfer);
	if (res < 0) {
		ctx->ops = NULL;
		LOG_ERROR("Unable to read SFDP \n");
		return res;
	}

	if (memcmp(header, "SFDP", 4) == 0) {
		ctx->ops = &sfdp_ops;
		LOG_INFO("Device supports SFDP!\n");
	}
	else {
		ctx->ops = &cfi_ops;
		LOG_INFO("Not an SFDP device (got: 0x%02X 0x%02X 0x%02X 0x%02X)\n",
				header[0], header[1], header[2], header[3]);
	}

	return 0;
}


/* --- Public Interface --- */

int flash_init(struct _storage_devCtx_t *ctx, addr_t flashBase)
{
	int res;

	nor_forceRecoveryToSingleSPI(ctx);
	res = readSFDP(ctx);
	if (res < 0) {
		return res;
	}

	res = ctx->ops->init(ctx, flashBase);
	if ((res < 0) && (ctx->ops == &sfdp_ops)) {
		nor_forceRecoveryToSingleSPI(ctx);
		res = ctx->ops->init(ctx, flashBase);
	}

    return res;
}

void flash_destroy(struct _storage_devCtx_t *ctx)
{
	ctx->ops->destroy(ctx);
}

time_t flash_timeout(const struct _storage_devCtx_t *ctx, flashTimeout_t timeoutWhat)
{
	return ctx->ops->timeout(ctx, timeoutWhat);
}

size_t flash_segmSize(const struct _storage_devCtx_t *ctx, segmSize_t sizeWhat)
{
	return ctx->ops->segmSize(ctx, sizeWhat);
}

const char* flash_name(const struct _storage_devCtx_t *ctx)
{
	return ctx->ops->name(ctx);
}

int flash_selSpiMode(struct _storage_devCtx_t *ctx, SPIMode_t spiMode)
{
	return ctx->ops->selSpiMode(ctx, spiMode);
}

int flash_chipErase(const struct _storage_devCtx_t *ctx, time_t timeout)
{
	return ctx->ops->chipErase(ctx, timeout);
}

int flash_sectorErase(const struct _storage_devCtx_t *ctx, addr_t addr, time_t timeout)
{
	return ctx->ops->sectorErase(ctx, addr, timeout);
}

size_t flash_size(const struct _storage_devCtx_t *ctx)
{
	return ctx->ops->size(ctx);
}

void flash_printInfo(const struct _storage_devCtx_t *ctx)
{
	ctx->ops->printInfo(ctx);
}
