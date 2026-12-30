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

#include <errno.h>
#include <stddef.h>
#include <stdint.h>
#include <flashdrv/sfdp.h>

#include "spimctrl.h"


#define SFDP_SIGNATURE 0x50444653u /* "SFDP" */
#define SFDP_CMD_READ  0x5Au       /* RDSFDP */


static uint32_t sfdp_le32(const uint8_t *b)
{
	return (uint32_t)b[0] |
			((uint32_t)b[1] << 8) |
			((uint32_t)b[2] << 16) |
			((uint32_t)b[3] << 24);
}


static uint32_t sfdp_calcEraseTime(uint8_t timeValue, int isChipErase)
{
	static const uint16_t chipUnits[4] = { 16, 256, 4000, 64000 };
	static const uint16_t blockUnits[4] = { 1, 16, 128, 1000 };
	const uint16_t *units = (isChipErase != 0) ? chipUnits : blockUnits;

	return (uint32_t)units[(timeValue >> 5) & 0x3u] * ((uint32_t)(timeValue & 0x1Fu) + 1u);
}


static int sfdp_read(struct spimctrl *spimctrl, uint32_t addr, void *buf, size_t len)
{
	/* RDSFDP: opcode + 3-byte address + 1 dummy byte (8 dummy cycles) */
	uint8_t cmd[5] = {
		SFDP_CMD_READ,
		(uint8_t)((addr >> 16) & 0xFFu),
		(uint8_t)((addr >> 8) & 0xFFu),
		(uint8_t)(addr & 0xFFu),
		0x00u
	};
	struct xferOp xfer = {
		.type = xfer_opRead,
		.cmd = cmd,
		.cmdLen = sizeof(cmd),
		.txData = NULL,
		.rxData = buf,
		.dataLen = len
	};

	return spimctrl_xfer(spimctrl, &xfer);
}


int sfdp_parseInfo(struct spimctrl *spimctrl, struct nor_info *info)
{
	uint8_t rawHdr[8];
	int res = sfdp_read(spimctrl, 0, rawHdr, sizeof(rawHdr));
	if (res < 0) {
		return res;
	}

	uint32_t hdr0 = sfdp_le32(&rawHdr[0]);
	uint32_t hdr1 = sfdp_le32(&rawHdr[4]);

	if ((hdr0 != SFDP_SIGNATURE) || (((hdr1 >> 8) & 0xFFu) != 0x01u)) {
		return -ENOTSUP;
	}

	unsigned int nHeaders = ((hdr1 >> 16) & 0xFFu) + 1u;
	uint32_t ptableLen = 0;
	uint32_t ptableOffs = 0;

	/* We are only looking for JEDEC Basic Parameter Table with a major revision of 0x01 */
	for (unsigned int i = 0; i < nHeaders; i++) {
		uint8_t rawPh[8];
		res = sfdp_read(spimctrl, 8u + (i * 8u), rawPh, sizeof(rawPh));
		if (res < 0) {
			return res;
		}

		uint32_t ph0 = sfdp_le32(&rawPh[0]);
		uint32_t ph1 = sfdp_le32(&rawPh[4]);

		if (((ph0 & 0xFF00FFu) == 0x010000u) && ((ph1 >> 24) == 0xFFu)) {
			ptableLen = ph0 >> 24;
			ptableOffs = ph1 & 0xFFFFFFu;
			break;
		}
	}

	if (ptableLen < 2u) {
		return -EINVAL;
	}

	if (ptableLen > 16u) {
		ptableLen = 16u;
	}

	uint8_t rawPtable[16 * 4] = { 0 };
	res = sfdp_read(spimctrl, ptableOffs, rawPtable, ptableLen * 4u);
	if (res < 0) {
		return res;
	}

	uint32_t ptable[16] = { 0 };
	for (uint32_t i = 0; i < ptableLen; i++) {
		ptable[i] = sfdp_le32(&rawPtable[i * 4u]);
	}

	/* Determine size */
	if (ptable[1] < 0x80000000u) {
		info->totalSz = (size_t)((ptable[1] + 1u) / 8u);
	}
	else {
		uint32_t logBits = ptable[1] & 0x7FFFFFFFu;
		if ((logBits < 3u) || (logBits > 34u)) {
			return -EINVAL;
		}
		info->totalSz = (size_t)1u << (logBits - 3u);
	}

	/* Find smallest and largest available erase operation */
	static const struct {
		uint8_t idx;
		uint8_t szShift;
		uint8_t timeShift;
	} eraseTbl[4] = {
		{ 7, 0, 4 },
		{ 7, 16, 11 },
		{ 8, 0, 18 },
		{ 8, 16, 25 },
	};

	uint8_t minLog = 0xFFu, maxLog = 0u;
	uint8_t minTimeShift = 0, maxTimeShift = 0;

	if (ptableLen >= 9u) {
		for (int i = 0; i < 4; i++) {
			uint8_t szLog = (uint8_t)((ptable[eraseTbl[i].idx] >> eraseTbl[i].szShift) & 0xFFu);
			if (szLog == 0u) {
				continue;
			}
			if (szLog < minLog) {
				minLog = szLog;
				minTimeShift = eraseTbl[i].timeShift;
			}
			if (szLog > maxLog) {
				maxLog = szLog;
				maxTimeShift = eraseTbl[i].timeShift;
			}
		}
	}

	if (minLog != 0xFFu) {
		info->subsectorSz = (size_t)1u << minLog;
		info->sectorSz = (size_t)1u << maxLog;
	}
	else {
		info->subsectorSz = 0x1000u;
		info->sectorSz = 0x10000u;
	}

	/* Timeouts */
	if (ptableLen >= 10u) {
		uint32_t mult = 2u * ((ptable[9] & 0xFu) + 1u);
		info->tSsE = (time_t)(mult * sfdp_calcEraseTime((uint8_t)(ptable[9] >> minTimeShift), 0));
		info->tSE = (time_t)(mult * sfdp_calcEraseTime((uint8_t)(ptable[9] >> maxTimeShift), 0));
	}
	else {
		info->tSsE = 400;
		info->tSE = 1000;
	}

	if (ptableLen >= 11u) {
		uint32_t mult = 2u * ((ptable[9] & 0xFu) + 1u);
		info->tCE = (time_t)(mult * sfdp_calcEraseTime((uint8_t)(ptable[10] >> 24), 1));
		info->pageSz = (size_t)1u << ((ptable[10] >> 4) & 0xFu);

		uint32_t tppUs = (((ptable[10] >> 8) & 0x1Fu) + 1u) *
				((((ptable[10] >> 13) & 0x1u) != 0u) ? 64u : 8u) *
				(2u * ((ptable[10] & 0xFu) + 1u));
		info->tPP = (time_t)((tppUs + 999u) / 1000u); /* us -> ms (round up) */
	}
	else {
		info->pageSz = 0x100u;
		info->tPP = 2;
		info->tCE = 150 * 1000;
	}

	info->name = "SFDP";
	info->stacked = 1;

	return 0;
}