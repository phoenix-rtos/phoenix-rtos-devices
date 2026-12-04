/*
 * Phoenix-RTOS
 *
 * STM32 XSPI external Flash adapter
 *
 * Copyright 2026 Phoenix Systems
 * Author: Jacek Maksymowicz
 *
 * This file is part of Phoenix-RTOS.
 *
 * %LICENSE%
 */

#include "ext_flash.h"
#include <libxspi.h>
#include <string.h>


int extFlash_fn_init(void)
{
	return libxspi_init();
}


ssize_t extFlash_fn_read(unsigned int devNum, addr_t offs, void *buff, size_t len)
{
	return libxspi_read(devNum, offs, buff, len);
}


ssize_t extFlash_fn_write(unsigned int devNum, addr_t offs, const void *buff, size_t len)
{
	return libxspi_write(devNum, offs, buff, len);
}


ssize_t extFlash_fn_erase(unsigned int devNum, addr_t offs, size_t len)
{
	return libxspi_erase(devNum, offs, len);
}


int extFlash_fn_chipErase(unsigned int devNum)
{
	return libxspi_chipErase(devNum);
}


int extFlash_fn_sync(unsigned int devNum)
{
	return libxspi_sync(devNum);
}


int extFlash_fn_getInfo(unsigned int devNum, extFlashDef_t *info)
{
	libxspi_flashDef_t libInfo;
	info->nDevices = libxspi_getNumDevices();
	int ret = libxspi_getInfo(devNum, &libInfo);
	if (ret >= 0) {
		memcpy(info->name, libInfo.name, sizeof(info->name));
		info->eraseSize = libInfo.eraseSize;
		info->writeSize = libInfo.writeSize;
		info->pageSize = libInfo.pageSize;
		info->totalSize = libInfo.totalSize;
	}

	return ret;
}
