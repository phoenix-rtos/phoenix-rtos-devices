/*
 * Phoenix-RTOS
 *
 * Xilinx AXI PCIe root complex driver
 *
 * Copyright 2026 Phoenix Systems
 * Author: Mikolaj Matalowski
 *
 * %LICENSE%
 */

#ifndef PHOENIX_PCIE_XILINX_H
#define PHOENIX_PCIE_XILINX_H

#include <stddef.h>
#include <stdint.h>

#include "pcie_rc.h"


/* pcie_rc_t.cfg */
typedef struct {
	uint64_t base; /* ECAM + root port bridge registers */
	size_t size;
	unsigned int irq;
} pcie_xilinxCfg_t;


extern const pcie_rcOps_t pcie_xilinxOps;

#endif
