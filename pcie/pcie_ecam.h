/*
 * Phoenix-RTOS
 *
 * PCI Express core - register and ECAM access (private)
 *
 * Copyright 2025-2026 Phoenix Systems
 * Author: Dariusz Sabala, Mikolaj Matalowski
 *
 * %LICENSE%
 */

#ifndef PHOENIX_PCIE_ECAM_H
#define PHOENIX_PCIE_ECAM_H

#include <stdint.h>

#include "pcie_io.h" /* Target specific MMIO accessors */


#define PCIE_ECAM_BUS_SHIFT  20
#define PCIE_ECAM_DEV_SHIFT  15
#define PCIE_ECAM_FUNC_SHIFT 12


/* ---- Controller registers ---- */

PCIE_ALWAYS_INLINE uint32_t pcie_regRead(void *base, uint32_t off)
{
	return pcie_ioRead32((void *)((uintptr_t)base + off));
}


PCIE_ALWAYS_INLINE void pcie_regWrite(void *base, uint32_t off, uint32_t val)
{
	pcie_ioWrite32((void *)((uintptr_t)base + off), val);
}


PCIE_ALWAYS_INLINE void pcie_regModify(void *base, uint32_t off, uint32_t clr, uint32_t set)
{
	pcie_regWrite(base, off, (pcie_regRead(base, off) & ~clr) | set);
}


/* ---- ECAM ---- */

PCIE_ALWAYS_INLINE volatile uint32_t *pcie_ecamPtr(void *ecam, uint8_t bus, uint8_t dev, uint8_t fn, uint16_t off)
{
	uintptr_t offs = ((uintptr_t)bus << PCIE_ECAM_BUS_SHIFT) |
			((uintptr_t)(dev & 0x1fu) << PCIE_ECAM_DEV_SHIFT) |
			((uintptr_t)(fn & 0x7u) << PCIE_ECAM_FUNC_SHIFT) |
			(off & 0xffcu);

	return (volatile uint32_t *)((uintptr_t)ecam + offs);
}


PCIE_ALWAYS_INLINE uint32_t pcie_ecamRead32(void *ecam, uint8_t bus, uint8_t dev, uint8_t fn, uint16_t off)
{
	return pcie_ioRead32(pcie_ecamPtr(ecam, bus, dev, fn, off));
}


PCIE_ALWAYS_INLINE uint16_t pcie_ecamRead16(void *ecam, uint8_t bus, uint8_t dev, uint8_t fn, uint16_t off)
{
	return (uint16_t)(pcie_ecamRead32(ecam, bus, dev, fn, off) >> ((off & 2u) * 8u));
}


PCIE_ALWAYS_INLINE uint8_t pcie_ecamRead8(void *ecam, uint8_t bus, uint8_t dev, uint8_t fn, uint16_t off)
{
	return (uint8_t)(pcie_ecamRead32(ecam, bus, dev, fn, off) >> ((off & 3u) * 8u));
}


/* Only dword writes are used - sub-dword writes are read-modify-write in pcie_core.c */
PCIE_ALWAYS_INLINE void pcie_ecamWrite32(void *ecam, uint8_t bus, uint8_t dev, uint8_t fn, uint16_t off, uint32_t val)
{
	pcie_ioWrite32(pcie_ecamPtr(ecam, bus, dev, fn, off), val);
}

#endif
