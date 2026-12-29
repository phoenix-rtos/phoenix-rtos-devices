/*
 * Phoenix-RTOS
 *
 * Generic flash driver for flash devices utilizing both CFI and SFDP standard
 *
 * Copyright 2025 Phoenix Systems
 * Author: Lukasz Leczkowski, Amelia Waszkowska
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#ifndef _GENERIC_NOR_H_
#define _GENERIC_NOR_H_


#include <storage/storage.h>

#include "flashdrv.h"
#include "spimctrl.h"


int flash_readId(struct spimctrl *spimctrl, uint32_t *id);


int flash_readStatus(struct spimctrl *spimctrl, uint8_t *status);


int flash_waitBusy(struct spimctrl *spimctrl, time_t timeout);


int flash_writeEnable(struct spimctrl *spimctrl, int enable);


int flash_readEAR(const struct _storage_devCtx_t *ctx, struct spimctrl *spimctrl, uint8_t *status);


int flash_writeEAR(const struct _storage_devCtx_t *ctx, struct spimctrl *spimctrl, uint8_t value);


int flash_validateEar(const struct _storage_devCtx_t *ctx, struct spimctrl *spimctrl, uint32_t addr);


int flash_pageProgram(const struct _storage_devCtx_t *ctx, addr_t addr, const void *src, size_t len, time_t timeout);


ssize_t flash_readData(const struct _storage_devCtx_t *ctx, addr_t addr, void *buff, size_t len);


#endif /* _GENERIC_NOR_H_ */