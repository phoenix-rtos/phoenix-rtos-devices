/*
 * Phoenix-RTOS
 *
 * Flash driver for flash devices utilizing CFI (Common Flash Interface)
 * according to JEDEC Standards JESD68 and JESD21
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
#include <flashdrv/flash-cmds/spansion_cmds.h>

#include "generic_nor.h"
#include "cfi_flash.h"
#include "flashdrv.h"


/* Manufacturer ID */

#define VID_SPANSION 0x01u

/* clang-format off */

enum { write_disable = 0, write_enable };


static const struct flash_dev flash_devs[] = {
	{ "S25FL128S", VID_SPANSION, 0x2018u }
};
/* clang-format on */


int cfi_flash_chipErase(const struct _storage_devCtx_t *ctx, time_t timeout)
{
	int res;
	struct xferOp xfer;
	const uint8_t cmd = FLASH_CMD_CE;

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

	return flash_waitBusy(ctx->spimctrl, timeout);
}


int cfi_flash_sectorErase(const struct _storage_devCtx_t *ctx, addr_t addr, time_t timeout)
{
	int res = 0;
	struct xferOp xfer;
	uint8_t cmd[4] = { FLASH_CMD_SE, (addr >> 16) & 0xff, (addr >> 8) & 0xff, addr & 0xff };
	size_t regionEraseSz = 0, regionEnd = 0;

	for (size_t i = 0; i < ctx->flash_data.cfi.regionCnt; i++) {
		regionEnd += (ctx->flash_data.cfi.regions[i].count + 1) * CFI_REGION_SIZE(ctx->flash_data.cfi.regions[i].size);
		if (addr < regionEnd) {
			regionEraseSz = ctx->flash_data.cfi.regions[i].size;
			break;
		}
	}

	if (regionEraseSz == 0) {
		return -EINVAL;
	}

	for (size_t i = 0; i < ctx->sectorsz / regionEraseSz; i++) {
		res = flash_validateEar(ctx, ctx->spimctrl, addr);
		if (res < 0) {
			return res;
		}

		res = flash_writeEnable(ctx->spimctrl, write_enable);
		if (res < 0) {
			return res;
		}

		xfer.type = xfer_opWrite;
		xfer.cmd = cmd;
		xfer.cmdLen = 4;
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

		addr += regionEraseSz;
		cmd[1] = (addr >> 16) & 0xff;
		cmd[2] = (addr >> 8) & 0xff;
		cmd[3] = addr & 0xff;
	}

	return 0;
}


static const struct flash_dev *flash_query(struct _storage_devCtx_t *ctx)
{
	uint32_t flashId = 0;
	uint8_t vendor;
	uint16_t device;

	if (flash_readId(ctx->spimctrl, &flashId) < 0) {
		return NULL;
	}

	vendor = (uint8_t)((flashId >> 16) & 0xffu);
	device = (uint16_t)(flashId & 0xffffu);

	for (size_t i = 0; i < (sizeof(flash_devs) / sizeof(flash_devs[0])); ++i) {
		const struct flash_dev *flash = &flash_devs[i];
		if ((vendor == flash->vendor) && (device == flash->device)) {
			if (flash_readEAR(ctx, ctx->spimctrl, &ctx->spimctrl->ear) < 0) {
				return NULL;
			}
			return flash;
		}
	}

	return NULL;
}


void cfi_flash_printInfo(const struct _storage_devCtx_t *ctx)
{
	LOG("configured %s %u MB flash", ctx->dev->name, CFI_SIZE(ctx->flash_data.cfi.chipSz) / (1024 * 1024));
}


int cfi_flash_init(struct _storage_devCtx_t *ctx, addr_t flashBase)
{
	ctx->common.readEar = FLASH_CMD_RDEAR;
	ctx->common.writeEar = FLASH_CMD_WREAR;
	ctx->common.readCmd = FLASH_CMD_READ;
	ctx->common.pageProgram = FLASH_CMD_PP;

	ctx->dev = flash_query(ctx);

	if (ctx->dev == NULL) {
		return -1;
	}

	ctx->sectorsz = 0;

	for (uint8_t reg = 0; reg < ctx->flash_data.cfi.regionCnt; ++reg) {
		if (ctx->sectorsz < CFI_REGION_SIZE(ctx->flash_data.cfi.regions[reg].size)) {
			ctx->sectorsz = CFI_REGION_SIZE(ctx->flash_data.cfi.regions[reg].size);
		}
	}

	/* Map entire flash */
	ctx->common.base = mmap(NULL, CFI_SIZE(ctx->flash_data.cfi.chipSz), PROT_READ | PROT_WRITE, MAP_DEVICE | MAP_PHYSMEM | MAP_ANONYMOUS, -1, flashBase);
	if (ctx->common.base == MAP_FAILED) {
		LOG_ERROR("failed to map flash");
		return -ENOMEM;
	}

	return 0;
}


void cfi_flash_destroy(struct _storage_devCtx_t *ctx)
{
	spimctrl_destroy(ctx->spimctrl);
	(void)munmap(ctx->common.base, CFI_SIZE(ctx->flash_data.cfi.chipSz));
}