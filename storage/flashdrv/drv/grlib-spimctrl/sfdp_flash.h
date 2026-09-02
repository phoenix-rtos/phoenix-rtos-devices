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

#ifndef _SFDP_FLASH_H_
#define _SFDP_FLASH_H_

#include <storage/storage.h>
#include <flashdrv/sfdp.h>
#include <flashdrv/spi_params.h>
#include "spimctrl.h"


typedef enum {
	HIGH_IMPED,   /* 90 ohms */
	MEDIUM_IMPED, /* 45 ohms */
	LOW_IMPED,    /* 30 ohms (default) */
	MAX_IMPED
} OutputDriverStrength_t;


int nor_eraseDie(const struct _storage_devCtx_t *ctx, time_t timeout, uint8_t selDie);


int nor_eraseChip(const struct _storage_devCtx_t *ctx, time_t timeout);


int nor_eraseSubSector(const struct _storage_devCtx_t *ctx, addr_t addr, time_t timeout);


int nor_eraseSector(const struct _storage_devCtx_t *ctx, addr_t addr, time_t timeout);


int nor_selSPIMode(struct _storage_devCtx_t *ctx, SPIMode_t spiMode);


void nor_forceRecoveryToSingleSPI(struct _storage_devCtx_t *ctx);


void nor_printInfo(const struct _storage_devCtx_t *ctx);


int nor_flash_init(struct _storage_devCtx_t *ctx, addr_t flashBase);


void nor_destroy(struct _storage_devCtx_t *ctx);


#endif /* _SFDP_FLASH_H_ */
