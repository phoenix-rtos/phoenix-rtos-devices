/*
 * Phoenix-RTOS
 *
 * GRLIB FTMCTRL Flash driver
 *
 * Common auxiliary functions
 *
 * Copyright 2025 Phoenix Systems
 * Author: Lukasz Leczkowski
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include <flashdrv/common.h>


off_t common_getSectorOffset(size_t sectorsz, off_t offs)
{
	return offs & ~(sectorsz - 1);
}


bool common_isValidAddress(size_t memsz, off_t offs, size_t len)
{
	return ((offs < memsz) && ((offs + len) <= memsz));
}
