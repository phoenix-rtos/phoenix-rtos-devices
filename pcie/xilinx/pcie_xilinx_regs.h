/*
 * Phoenix-RTOS
 *
 * Xilinx AXI PCIe root complex - register definitions
 *
 * Copyright 2025-2026 Phoenix Systems
 * Author: Mikolaj Matalowski
 *
 * %LICENSE%
 */

#ifndef PHOENIX_PCIE_XILINX_REGS_H
#define PHOENIX_PCIE_XILINX_REGS_H


/* ---- Xilinx AXI bridge root port registers (offsets from the ECAM base) ---- */

#define PCIE_RC_BRIDGE_INFO        0x130
#define PCIE_RC_BRIDGE_INFO_GEN2   (1u << 0)
#define PCIE_RC_BRIDGE_INFO_RP     (1u << 1)
#define PCIE_RC_BRIDGE_INFO_GEN3   (1u << 2)

#define PCIE_RC_BRIDGE_STATUS_CTRL 0x134
#define PCIE_RC_INT_DECODE         0x138
#define PCIE_RC_INT_MASK           0x13c
#define PCIE_RC_INT_LINK_DOWN      (1u << 0)
#define PCIE_RC_INT_MSI            (1u << 17)
#define PCIE_RC_INT_CLEAR_ALL      0x0ff30fe9u

#define PCIE_RC_PHY_STATUS 0x144

#define PCIE_RC_RP_STATUS_CTRL        0x148
#define PCIE_RC_RP_ENABLE             (1u << 0)
#define PCIE_RC_RP_ERR_FIFO_NOT_EMPTY (1u << 16)
#define PCIE_RC_RP_ERR_FIFO_OVERFLOW  (1u << 17)
#define PCIE_RC_RP_INT_FIFO_NOT_EMPTY (1u << 18)
#define PCIE_RC_RP_INT_FIFO_OVERFLOW  (1u << 19)

#define PCIE_RC_RP_MSI_BASE_HI 0x14c
#define PCIE_RC_RP_MSI_BASE_LO 0x150

#define PCIE_RC_RP_ERR_FIFO       0x154
#define PCIE_RC_RP_ERR_FIFO_VALID (1u << 18)

#define PCIE_RC_RP_INT_FIFO1       0x158
#define PCIE_RC_RP_INT_FIFO1_VALID (1u << 31)
#define PCIE_RC_RP_INT_FIFO1_MSI   (1u << 30)
#define PCIE_RC_RP_INT_FIFO1_INTX1 (1u << 27)
#define PCIE_RC_RP_INT_FIFO1_INTX0 (1u << 28)
#define PCIE_RC_RP_INT_FIFO2       0x15c

#define PCIE_RC_RP_MSI_DECODE1 0x178
#define PCIE_RC_RP_MSI_DECODE2 0x17c

/* AXI BAR -> PCIe address translation, n = 0..5 */
#define PCIE_RC_AXIBAR_COUNT    6
#define PCIE_RC_AXIBAR2PCIE_U(n) (0x208 + 8 * (n))
#define PCIE_RC_AXIBAR2PCIE_L(n) (0x20c + 8 * (n))

#endif
