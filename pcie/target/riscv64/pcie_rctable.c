/*
 * Phoenix-RTOS
 *
 * PCI Express core - root complexes (GR765)
 *
 * Copyright 2026 Phoenix Systems
 * Author: Mikolaj Matalowski
 *
 * %LICENSE%
 */

#include "pcie_rc.h"
#include "xilinx/pcie_xilinx.h"


static const pcie_xilinxCfg_t xilinx0Cfg = {
	.base = 0xB8000000u,
	.size = 0x10000000u,
	.irq = 23,
};


const pcie_rc_t pcie_rcTable[] = {
	{
		.name = "xilinx0",
		.ops = &pcie_xilinxOps,
		.cfg = &xilinx0Cfg,
		/*
		 * MSI writes are intercepted by the root complex, so they never reach the
		 * interconnect nor IOMMU - the value only has to be 4 KiB aligned. It just
		 * has to not overlap with BAR and physical memory accesses.
		 */
		.msiAddr = 0x0u,
		.win = {
			/* AXI address == PCIe address, only the 64-bit prefetchable window is supported */
			[pcie_win_mem64p] = { .base = 0xA0000000u, .limit = 0xB0000000u },
		},
	},
};


const size_t pcie_rcCount = sizeof(pcie_rcTable) / sizeof(pcie_rcTable[0]);
