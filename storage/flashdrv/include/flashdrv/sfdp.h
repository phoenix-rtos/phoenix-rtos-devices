/*
 * Phoenix-RTOS
 *
 * SFDP compatible flash info parser
 *
 * Copyright 2026 Phoenix Systems
 * Author: Amelia Waszkowska
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#ifndef _FLASHDRV_SFDP_H_
#define _FLASHDRV_SFDP_H_


#include <sys/types.h>

struct spimctrl;

struct nor_meta {
	uint32_t jedecId;
	const char *name;
	uint8_t stacked;
};

struct nor_info {
	uint32_t jedecId;
	const char *name;
	size_t totalSz;
	size_t pageSz;
	size_t subsectorSz;
	size_t sectorSz;
	time_t tPP;      /* Page Program Cycle time */
	time_t tSsE;     /* Subsector Erase Cycle time */
	time_t tSE;      /* Sector Erase Cycle time */
	time_t tCE;      /* Chip Erase Cycle time */
	uint8_t stacked; /* number of stacked dice */
};


int sfdp_parseInfo(struct spimctrl *spimctrl, struct nor_info *info);


#endif /* _FLASHDRV_SFDP_H_ */
