/*
 * Phoenix-RTOS
 *
 * PCI Express core - root complexes (ZynqMP, Xilinx AXI-PCIe bridge in PL)
 *
 * Copyright 2026 Phoenix Systems
 * Author: Norbert Niderla
 * Assisted-by: claude-opus-5.5
 *
 * %LICENSE%
 */

#include "pcie_rc.h"
#include "xilinx/pcie_xilinx.h"


/*
 * PPA bitstream, Vivado design pilot-hw bd/pilot_usp_rev2.tcl (XDMA 4.1 in AXI Bridge mode):
 * S_AXI_LITE (bridge registers, ECAM) at 0x5_0000_0000, 512 MB, behind HPM1 (128-bit),
 * one AXI BAR (S_AXI_B/BAR0) at 0xB000_0000, 256 MB, M_AXI_B to DDR through HPC1
 */
static const pcie_xilinxCfg_t xilinx0Cfg = {
	.base = 0x500000000ull,
	.size = 0x10000000u,
	/*
	 * xdma_0/interrupt_out -> xlconcat_0/In0 -> pl_ps_irq1[0] = GIC ID 136
	 * (console UART16550 is In1 = 137, see board_config.h)
	 */
	.irq = 136,
};


const pcie_rc_t pcie_rcTable[] = {
	{
		.name = "xilinx0",
		.ops = &pcie_xilinxOps,
		.cfg = &xilinx0Cfg,
		/*
		 * MSI writes are intercepted by the root port; the address only has to be 4 KiB aligned.
		 * It must lie in the 256 MiB the modem maps around SMEM (SMEM & 0xF000_0000, see
		 * smem.c in the Sprd driver): with 0x8000_0000 the modem sent no MSI at all (S4 on
		 * the board). 0 works; should a write ever pass the bridge it hits the first word of
		 * the kernel image (boot code only).
		 */
		.msiAddr = 0x0u,
		.win = {
			/*
			 * The whole AXI BAR, below 4 GiB, so PCIe address == CPU address. It does not
			 * overlap DDR (0x0-0x7FFF_FFFF), which endpoints reach by DMA at the same addresses.
			 * Prefetchable and 64-bit BARs are placed here too.
			 */
			[pcie_win_mem32] = { .base = 0xb0000000ull, .limit = 0xc0000000ull },
		},
	},
};


const size_t pcie_rcCount = sizeof(pcie_rcTable) / sizeof(pcie_rcTable[0]);
