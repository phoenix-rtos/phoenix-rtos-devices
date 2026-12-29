/*
 * Phoenix-RTOS
 *
 * PCI Express core - MMIO access (AArch64)
 *
 * Copyright 2026 Phoenix Systems
 * Author: Norbert Niderla
 * Assisted-by: claude-opus-5.5
 *
 * %LICENSE%
 */

#ifndef PHOENIX_PCIE_IO_H
#define PHOENIX_PCIE_IO_H

#include <stdint.h>


/*
 * Forced inline - also used by ISRs which must live entirely in the
 * .interrupt section on some targets.
 */
#define PCIE_ALWAYS_INLINE static inline __attribute__((always_inline))


PCIE_ALWAYS_INLINE uint32_t pcie_ioRead32(volatile void *addr)
{
	uint32_t val = *(volatile uint32_t *)addr;
	__asm__ volatile("dsb ld" ::: "memory");
	return val;
}


PCIE_ALWAYS_INLINE void pcie_ioWrite32(volatile void *addr, uint32_t val)
{
	__asm__ volatile("dsb st" ::: "memory");
	*(volatile uint32_t *)addr = val;
}

#endif
