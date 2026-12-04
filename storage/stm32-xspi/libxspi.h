/*
 * Phoenix-RTOS
 *
 * STM32 XSPI storage controller driver
 *
 * Copyright 2026 Phoenix Systems
 * Author: Jacek Maksymowicz
 *
 * This file is part of Phoenix-RTOS.
 *
 * %LICENSE%
 */


#ifndef _LIBXSPI_H_
#define _LIBXSPI_H_

#include <stdint.h>
#include <stddef.h>
#include <sys/types.h>


typedef struct {
	char name[32];      /* Name of device, for decorative purposes only. */
	uint32_t eraseSize; /* Erase block size in bytes. Every erase must be aligned to this many bytes. */
	uint32_t writeSize; /* Write block size in bytes. Every write must be aligned to this many bytes. */
	uint32_t pageSize;  /* Page size in bytes. */
	uint32_t totalSize; /* Total size of device in bytes. */
} libxspi_flashDef_t;


/*
 * Returns total number of XSPI controllers in the system. May be called before `libxspi_init`.
 * `devNum` arguments to other functions must be less than the returned value.
 */
size_t libxspi_getNumDevices(void);


/*
 * Initialize all XSPI devices in the system. `libxpdma_init` must be called before this function.
 * This function cannot be called multiple times or resource leaks may occur.
 */
int libxspi_init(void);


/*
 * Free resources held by all XSPI devices in the system.
 * It is recommended to register it with `atexit`, as DMA channel reservations will not be freed by the OS.
 */
void libxspi_deinit(void);


ssize_t libxspi_read(unsigned int devNum, uint32_t offs, void *buff, size_t len);


ssize_t libxspi_write(unsigned int devNum, uint32_t offs, const void *buff, size_t len);


ssize_t libxspi_erase(unsigned int devNum, uint32_t offs, size_t len);


int libxspi_chipErase(unsigned int devNum);


int libxspi_sync(unsigned int devNum);


/* Get Flash storage device information. Returns -ENODEV if no device is connected to selected controller. */
int libxspi_getInfo(unsigned int devNum, libxspi_flashDef_t *info);


int libxspi_freeze(unsigned int devNum);


int libxspi_thaw(unsigned int devNum);


#endif /* _LIBXSPI_H_ */
