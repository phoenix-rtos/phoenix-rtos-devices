/*
 * Phoenix-RTOS
 *
 * Xilinx AXI PCIe root complex - link status
 *
 * Copyright 2025-2026 Phoenix Systems
 * Author: Dariusz Sabala, Mikolaj Matalowski
 *
 * %LICENSE%
 */

#ifndef PHOENIX_PCIE_LINK_H
#define PHOENIX_PCIE_LINK_H

#include <stdint.h>
#include <stdbool.h>


typedef enum {
	/* Detect substates */
	pcie_ltssm_detect_quiet = 0x00,
	pcie_ltssm_detect_active = 0x01,
	/* Polling substates */
	pcie_ltssm_polling_active = 0x02,
	pcie_ltssm_polling_compliance = 0x03,
	pcie_ltssm_polling_configuration = 0x04,
	/* Configuration substates */
	pcie_ltssm_cfg_linkwidth_start = 0x05,
	pcie_ltssm_cfg_linkwidth_accept = 0x06,
	pcie_ltssm_cfg_lanenum_accept = 0x07,
	pcie_ltssm_cfg_lanenum_wait = 0x08,
	pcie_ltssm_cfg_complete = 0x09,
	pcie_ltssm_cfg_idle = 0x0a,
	/* Recovery substates */
	pcie_ltssm_recovery_rcvrlock = 0x0b,
	pcie_ltssm_recovery_speed = 0x0c,
	pcie_ltssm_recovery_rcvrcfg = 0x0d,
	pcie_ltssm_recovery_idle = 0x0e,
	/* L0 state */
	pcie_ltssm_l0 = 0x10,
	/* 0x11-0x16: reserved */
	pcie_ltssm_reserved_11 = 0x11,
	pcie_ltssm_reserved_12 = 0x12,
	pcie_ltssm_reserved_13 = 0x13,
	pcie_ltssm_reserved_14 = 0x14,
	pcie_ltssm_reserved_15 = 0x15,
	pcie_ltssm_reserved_16 = 0x16,
	/* L1 substates */
	pcie_ltssm_l1_entry = 0x17,
	pcie_ltssm_l1_idle = 0x18,
	/* 0x19-0x1a: reserved */
	pcie_ltssm_reserved_19 = 0x19,
	pcie_ltssm_reserved_1a = 0x1a,
	/* Disabled state */
	pcie_ltssm_disabled = 0x20,
	/* Loopback substates */
	pcie_ltssm_loopback_entry_master = 0x21,
	pcie_ltssm_loopback_active_master = 0x22,
	pcie_ltssm_loopback_exit_master = 0x23,
	pcie_ltssm_loopback_entry_slave = 0x24,
	pcie_ltssm_loopback_active_slave = 0x25,
	pcie_ltssm_loopback_exit_slave = 0x26,
	/* Hot reset state */
	pcie_ltssm_hot_reset = 0x27,
	/* Recovery equalization phase substates */
	pcie_ltssm_recovery_eq_phase0 = 0x28,
	pcie_ltssm_recovery_eq_phase1 = 0x29,
	pcie_ltssm_recovery_eq_phase2 = 0x2a,
	pcie_ltssm_recovery_eq_phase3 = 0x2b
} pcie_ltssm_t;

typedef struct {
	uint32_t rate;  /* PCIe generation: 1, 2, 3 */
	uint32_t width; /* Number of lanes */
	pcie_ltssm_t ltssm;
	bool up;
	uint32_t raw; /* Raw PHY status register */
} pcie_linkStatus_t;


const char *pcie_ltssmStr(pcie_ltssm_t state);


pcie_linkStatus_t pcie_linkStatus(void *rc);


/* Log link state, returns true if link is up */
bool pcie_linkLog(void *rc);

#endif
