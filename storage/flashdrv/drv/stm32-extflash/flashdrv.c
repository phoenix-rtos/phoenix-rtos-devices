/*
 * Phoenix-RTOS
 *
 * STM32 external Flash driver
 *
 * Copyright 2026 Phoenix Systems
 * Author: Jacek Maksymowicz
 *
 * This file is part of Phoenix-RTOS.
 *
 * %LICENSE%
 */

#include <stdbool.h>
#include <stdlib.h>
#include <stdio.h>
#include <unistd.h>
#include <string.h>

#include <flashdrv/flashsrv.h>
#include <libxspi.h>
#include <libxpdma.h>

#define LOOKUP_RETRIES 20


typedef struct _storage_devCtx_t {
	unsigned int devNum;
	libxspi_flashDef_t flashDef;
} devCtx_t;

static bool stm32_xspiInitialized = false;


/* MTD interface */


static int flashdrv_mtdRead(storage_t *strg, off_t offs, void *buff, size_t len, size_t *retlen)
{
	if ((offs < 0) || (offs > UINT32_MAX)) {
		return -EINVAL;
	}

	ssize_t ret = libxspi_read(strg->dev->ctx->devNum, offs, buff, len);
	if (ret < 0) {
		*retlen = 0;
	}
	else {
		*retlen = len;
		ret = 0;
	}

	return (int)ret;
}


static int flashdrv_mtdWrite(storage_t *strg, off_t offs, const void *buff, size_t len, size_t *retlen)
{
	if ((offs < 0) || (offs > UINT32_MAX)) {
		return -EINVAL;
	}

	ssize_t ret = libxspi_write(strg->dev->ctx->devNum, offs, buff, len);
	if (ret < 0) {
		*retlen = 0;
	}
	else {
		*retlen = len;
		ret = 0;
	}

	return (int)ret;
}


static int flashdrv_mtdErase(storage_t *strg, off_t offs, size_t len)
{
	if ((offs < 0) || (offs > UINT32_MAX)) {
		return -EINVAL;
	}

	ssize_t ret = libxspi_erase(strg->dev->ctx->devNum, offs, len);
	if (ret < 0) {
		return ret;
	}

	return ret / strg->dev->mtd->erasesz;
}


static int flashdrv_mtdFreeze(storage_t *strg)
{
	return libxspi_freeze(strg->dev->ctx->devNum);
}


static int flashdrv_mtdThaw(storage_t *strg)
{
	return libxspi_thaw(strg->dev->ctx->devNum);
}


static const storage_mtdops_t mtdOps = {
	.erase = flashdrv_mtdErase,
	.unPoint = NULL,
	.point = NULL,
	.read = flashdrv_mtdRead,
	.write = flashdrv_mtdWrite,

	.meta_read = NULL,
	.meta_write = NULL,

	.sync = NULL,
	.lock = NULL,
	.unLock = NULL,
	.isLocked = NULL,

	.block_isBad = NULL,
	.block_isReserved = NULL,
	.block_markBad = NULL,
	.block_maxBadNb = NULL,

	.suspend = NULL,
	.resume = NULL,
	.reboot = NULL,

	.freeze = flashdrv_mtdFreeze,
	.thaw = flashdrv_mtdThaw,
};


static void flashdrv_destroy(storage_t *strg)
{
	if (strg == NULL) {
		return;
	}

	if (strg->dev != NULL) {
		free(strg->dev->ctx);
		free(strg->dev->mtd);
		free(strg->dev);
	}

	free(strg);
}


static int flashdrv_multiLookup(oid_t *oid)
{
	int i;
	for (i = 0; i < LOOKUP_RETRIES; i++) {
		if (lookup("devfs/multi", NULL, oid) >= 0) {
			break;
		}

		if (lookup("/dev/multi", NULL, oid) >= 0) {
			break;
		}

		usleep(100000);
	}

	return (i == LOOKUP_RETRIES) ? -ENOENT : 0;
}


static storage_t *flashdrv_init(addr_t mctrlBase, addr_t flashBase)
{
	(void)flashBase;
	int ret;

	if (mctrlBase >= libxspi_getNumDevices()) {
		LOG_ERROR("Invalid device selected (%u)", (unsigned int)mctrlBase);
		return NULL;
	}

	if (!stm32_xspiInitialized) {
		oid_t oid;
		ret = flashdrv_multiLookup(&oid);
		if (ret < 0) {
			LOG_ERROR("can't connect to DMA manager: %d", ret);
			return NULL;
		}

		const libxpdma_mgrFunctions_t *mgrFunctions;
		ret = libxpdma_mgrConnectOid(&oid, &mgrFunctions);
		if (ret < 0) {
			LOG_ERROR("can't connect to DMA manager: %d", ret);
			return NULL;
		}

		ret = libxpdma_init(mgrFunctions);
		if (ret < 0) {
			LOG_ERROR("DMA initialization failed: %d", ret);
			return NULL;
		}

		ret = libxspi_init();
		if (ret < 0) {
			LOG_ERROR("XSPI initialization failed: %d", ret);
			return NULL;
		}

		stm32_xspiInitialized = true;
		atexit(libxspi_deinit);
	}

	struct _storage_devCtx_t *ctx = calloc(1, sizeof(struct _storage_devCtx_t));
	if (ctx == NULL) {
		LOG_ERROR("out of memory");
		return NULL;
	}

	ctx->devNum = mctrlBase;
	ret = libxspi_getInfo(ctx->devNum, &ctx->flashDef);
	if (ret < 0) {
		LOG_ERROR("libxspi_getInfo failed: %d", ret);
		free(ctx);
		return NULL;
	}

	storage_t *strg = calloc(1, sizeof(storage_t));
	if (strg == NULL) {
		free(ctx);
		return NULL;
	}

	strg->start = 0;
	strg->size = ctx->flashDef.totalSize;

	strg->dev = calloc(1, sizeof(storage_dev_t));
	if (strg->dev == NULL) {
		free(ctx);
		free(strg);
		return NULL;
	}

	/* Assign device context */
	strg->dev->ctx = ctx;
	storage_mtd_t *mtd = calloc(1, sizeof(storage_mtd_t));
	if (mtd == NULL) {
		flashdrv_destroy(strg);
		return NULL;
	}

	/* MTD interface */
	mtd->ops = &mtdOps;
	mtd->type = mtd_norFlash;
	mtd->name = ctx->flashDef.name;
	mtd->metaSize = 0;
	mtd->oobSize = 0;
	mtd->oobAvail = 0;
	mtd->writeBuffsz = ctx->flashDef.pageSize;
	mtd->writesz = ctx->flashDef.writeSize;
	mtd->erasesz = ctx->flashDef.eraseSize;

	strg->dev->mtd = mtd;

	/* No block device interface */
	strg->dev->blk = NULL;

	return strg;
}


void __attribute__((constructor)) spimctrl_register(void)
{
	static const struct flash_driver spimctrl = {
		.name = "stm32-extflash",
		.init = flashdrv_init,
		.destroy = flashdrv_destroy,
	};

	flashsrv_register(&spimctrl);
}
