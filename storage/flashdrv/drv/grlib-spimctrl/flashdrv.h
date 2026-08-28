/*
 * Phoenix-RTOS
 *
 * GRLIB SPIMCTRL Flash driver
 *
 * Copyright 2025 Phoenix Systems
 * Author: Lukasz Leczkowski
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */


#ifndef _SPIMCTRL_FLASHDRV_H_
#define _SPIMCTRL_FLASHDRV_H_


#include <cache.h>
#include <storage/storage.h>
#include <flashdrv/cfi.h>
#include <flashdrv/sfdp.h>
#include <flashdrv/flashsrv.h>


struct cache_devCtx_s {
	struct _storage_t *strg;
};


struct nor_common {
	void *base;

	uint8_t readCmd;
	uint8_t pageProgram;
	uint8_t readEar;
	uint8_t writeEar;
};


struct _storage_devCtx_t {
	union {
		cfi_info_t cfi;
		const struct nor_info *sfdp;
	} flash_data;
	
	const struct flash_dev *dev;
	const struct flash_ops *ops;
	struct spimctrl *spimctrl;
	struct nor_common common;

	handle_t lock;
	size_t sectorsz;

	cachectx_t *cache;
	cache_devCtx_t cacheCtx;
};


#endif /* _SPIMCTRL_FLASHDRV_H_ */
