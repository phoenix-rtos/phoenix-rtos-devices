/*
 * Phoenix-RTOS
 *
 * Flash driver for flash devices utilizing CFI (Common Flash Interface)
 * according to JEDEC Standards JESD68 and JESD21
 *
 * Copyright 2025 Phoenix Systems
 * Author: Lukasz Leczkowski
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#ifndef _CFI_FLASH_H_
#define _CFI_FLASH_H_


#include <storage/storage.h>

#include <flashdrv/cfi.h>

#include "spimctrl.h"

#define NOR_ERASED_STATE 0xffu
#define NOR_SECTORSZ_MAX 0x10000u
#define NOR_PAGESZ_MAX   0x100u


struct flash_dev {
	const char *name;
	const uint8_t vendor;
	const uint16_t device;
};


int cfi_flash_chipErase(const struct _storage_devCtx_t *ctx, time_t timeout);


int cfi_flash_sectorErase(const struct _storage_devCtx_t *ctx, addr_t addr, time_t timeout);


void cfi_flash_printInfo(const struct _storage_devCtx_t *ctx);


int cfi_flash_init(struct _storage_devCtx_t *ctx, addr_t flashBase);


void cfi_flash_destroy(struct _storage_devCtx_t *ctx);


#endif /* _CFI_FLASH_H_ */
