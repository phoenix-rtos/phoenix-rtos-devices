/*
 * Phoenix-RTOS
 *
 * Flash driver interface
 *
 * Copyright 2025 Phoenix Systems
 * Author: Lukasz Leczkowski
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#ifndef _FLASHDRV_FLASH_INTERFACE_H_
#define _FLASHDRV_FLASH_INTERFACE_H_


#include <storage/storage.h>

#define USE_CACHE 0

/* Flash driver ops vtable */
struct flash_driver {
	const char *name;
	storage_t *(*init)(addr_t mctrlBase, addr_t flashBase, int extendedAddr);

	void (*destroy)(storage_t *strg);
};


#endif
