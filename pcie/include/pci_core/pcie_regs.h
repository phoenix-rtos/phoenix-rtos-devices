/*
 * Phoenix-RTOS
 *
 * PCI Express core - configuration space definitions
 *
 * Copyright 2025-2026 Phoenix Systems
 * Author: Mikolaj Matalowski
 * Assisted-by: claude-opus-5.5
 *
 * %LICENSE%
 */

#ifndef PHOENIX_PCIE_REGS_H
#define PHOENIX_PCIE_REGS_H


/* ---- Configuration space: common header ---- */

#define PCIE_CFG_VENDOR_ID   0x00
#define PCIE_CFG_DEVICE_ID   0x02
#define PCIE_CFG_COMMAND     0x04
#define PCIE_CFG_STATUS      0x06
#define PCIE_CFG_CLASS_REV   0x08
#define PCIE_CFG_HEADER_TYPE 0x0e
#define PCIE_CFG_BAR0        0x10
#define PCIE_CFG_CAP_PTR     0x34
#define PCIE_CFG_INT_LINE    0x3c

#define PCIE_HDR_TYPE_MASK   0x7f
#define PCIE_HDR_TYPE_NORMAL 0x00
#define PCIE_HDR_TYPE_BRIDGE 0x01
#define PCIE_HDR_MULTI_FUNC  0x80

#define PCIE_CMD_IO           (1u << 0)
#define PCIE_CMD_MEM          (1u << 1)
#define PCIE_CMD_MASTER       (1u << 2)
#define PCIE_CMD_PARITY       (1u << 6)
#define PCIE_CMD_SERR         (1u << 8)
#define PCIE_CMD_INTX_DISABLE (1u << 10)

#define PCIE_STATUS_CAP_LIST (1u << 4)

/* BAR register bits */
#define PCIE_BAR_SPACE_IO     0x1u
#define PCIE_BAR_MEM_TYPE_64  0x4u
#define PCIE_BAR_MEM_PREFETCH 0x8u
#define PCIE_BAR_MEM_MASK     (~0xfull)
#define PCIE_BAR_IO_MASK      (~0x3ull)


/* ---- Configuration space: type 0 header ---- */

#define PCIE_CFG_SUBSYS_VENDOR 0x2c
#define PCIE_CFG_SUBSYS_ID     0x2e


/* ---- Configuration space: type 1 (bridge) header ---- */

#define PCIE_CFG_PRIMARY_BUS      0x18 /* dword: primary | secondary << 8 | subordinate << 16 | sec latency << 24 */
#define PCIE_CFG_SECONDARY_BUS    0x19
#define PCIE_CFG_SUBORDINATE_BUS  0x1a
#define PCIE_CFG_MEM_BASE         0x20
#define PCIE_CFG_PREF_MEM_BASE    0x24
#define PCIE_CFG_PREF_BASE_UPPER  0x28
#define PCIE_CFG_PREF_LIMIT_UPPER 0x2c
#define PCIE_CFG_BRIDGE_CTRL      0x3e

#define PCIE_BRIDGE_CTRL_SBR (1u << 6) /* Secondary bus reset */


/* ---- Capabilities ---- */

#define PCIE_CAP_LIST_MIN 0x40
#define PCIE_EXT_CAP_BASE 0x100

#define PCIE_CAP_ID_MSI 0x05
#define PCIE_CAP_ID_EXP 0x10

#define PCIE_EXT_CAP_ID_AER 0x0001

/* PCI Express capability */
#define PCIE_EXP_DEVCAP               0x04
#define PCIE_EXP_DEVCAP_PAYLOAD       0x7u
#define PCIE_EXP_DEVCTL               0x08
#define PCIE_EXP_DEVCTL2              0x28
#define PCIE_EXP_DEVCTL_URRE          (1u << 3)
#define PCIE_EXP_DEVCTL_PAYLOAD_SHIFT 5
#define PCIE_EXP_DEVCTL_PAYLOAD       (0x7u << PCIE_EXP_DEVCTL_PAYLOAD_SHIFT)
#define PCIE_EXP_DEVCTL_READRQ_SHIFT  12
#define PCIE_EXP_DEVCTL_READRQ        (0x7u << PCIE_EXP_DEVCTL_READRQ_SHIFT)
#define PCIE_EXP_DEVCTL_READRQ_4096   (0x5u << PCIE_EXP_DEVCTL_READRQ_SHIFT)

/* MSI capability */
#define PCIE_MSI_CTRL           0x00 /* dword: cap id | next << 8 | message control << 16 */
#define PCIE_MSI_CTRL_ENABLE    (1u << 16)
#define PCIE_MSI_CTRL_MMC_SHIFT 17 /* Multiple Message Capable, log2(vectors requested) */
#define PCIE_MSI_CTRL_MME_SHIFT 20 /* Multiple Message Enable, log2(vectors allocated) */
#define PCIE_MSI_CTRL_MM_MASK   0x7u
#define PCIE_MSI_CTRL_64BIT     (1u << 23)
#define PCIE_MSI_DATA_MAX       0x10000u /* Message Data is 16 bit wide */
#define PCIE_MSI_ADDR_LO        0x04
#define PCIE_MSI_ADDR_HI        0x08
#define PCIE_MSI_DATA_32        0x08
#define PCIE_MSI_DATA_64        0x0c

/* AER extended capability */
#define PCIE_AER_UNCOR_MASK         0x08
#define PCIE_AER_UNCOR_COMP_TIMEOUT (1u << 14)

#endif
