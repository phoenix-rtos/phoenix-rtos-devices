/*
 * Phoenix-RTOS
 *
 * Riscv64 cache management
 *
 * Copyright 2026 Phoenix Systems
 * Author: Lukasz Leczkowski, Amelia Waszkowska
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include <stdint.h>
#include <board_config.h>
#include <flashdrv/cache_manage.h>


void hal_cpuDCacheInval(void *va, size_t size)
{
#if defined(__riscv) && defined(DCACHE_BLOCK_SIZE)
	if (size == 0U) {
		return;
	}

	uintptr_t addr = (uintptr_t)va;
	size_t blockSize = DCACHE_BLOCK_SIZE;

	uintptr_t alignedAddr = addr & ~(blockSize - 1U);
	uintptr_t end = (addr + size + blockSize - 1U) & ~(blockSize - 1U);

	__asm__ __volatile__("fence iorw, iorw" ::: "memory");

	while (alignedAddr < end) {
		__asm__ __volatile__("cbo.inval 0(%0)" :: "r"(alignedAddr) : "memory");
		alignedAddr += blockSize;
	}

	__asm__ __volatile__("fence iorw, iorw" ::: "memory");
#else
	(void)va;
	(void)size;
#endif
}


/* void hal_cpuDCacheFlush(void *va, size_t size)
 * va must have write access
 */
void hal_cpuDCacheFlush(void *va, size_t size)
{
#if defined(__riscv) && defined(DCACHE_BLOCK_SIZE)
	uintptr_t addr = (uintptr_t)va;
	size_t blockSize = DCACHE_BLOCK_SIZE;

	/* Align size to cache block size */
	size = (size + blockSize - 1U) & ~(blockSize - 1U);

	uintptr_t end = addr + size;

	while (addr < end) {
		__asm__ __volatile__("cbo.flush (%0)" :: "r"(addr) : "memory");
		addr += blockSize;
	}
#else
	(void)va;
	(void)size;
#endif
}