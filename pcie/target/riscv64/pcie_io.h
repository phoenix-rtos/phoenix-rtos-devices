/*
 * Phoenix-RTOS
 *
 * PCI Express core - MMIO access (RISC-V)
 *
 * Copyright 2026 Phoenix Systems
 * Author: Mikolaj Matalowski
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
	__asm__ volatile("fence i, ir" ::: "memory");
	return val;
}


PCIE_ALWAYS_INLINE void pcie_ioWrite32(volatile void *addr, uint32_t val)
{
	__asm__ volatile("fence w, o" ::: "memory");
	*(volatile uint32_t *)addr = val;
}

#endif
