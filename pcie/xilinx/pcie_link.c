/*
 * Phoenix-RTOS
 *
 * Xilinx AXI PCIe root complex - link status
 *
 * Copyright 2025-2026 Phoenix Systems
 * Author: Dariusz Sabala, Mikolaj Matalowski
 * Assisted-by: claude-opus-5.5
 *
 * %LICENSE%
 */

#include "pcie_link.h"
#include "pcie_xilinx_regs.h"
#include "pcie_ecam.h"
#include "pcie_priv.h"


const char *pcie_ltssmStr(pcie_ltssm_t state)
{
	static const char *const names[] = {
		[pcie_ltssm_detect_quiet] = "Detect.Quiet",
		[pcie_ltssm_detect_active] = "Detect.Active",
		[pcie_ltssm_polling_active] = "Polling.Active",
		[pcie_ltssm_polling_compliance] = "Polling.Compliance",
		[pcie_ltssm_polling_configuration] = "Polling.Configuration",
		[pcie_ltssm_cfg_linkwidth_start] = "Configuration.Linkwidth.Start",
		[pcie_ltssm_cfg_linkwidth_accept] = "Configuration.Linkwidth.Accept",
		[pcie_ltssm_cfg_lanenum_accept] = "Configuration.Lanenum.Accept",
		[pcie_ltssm_cfg_lanenum_wait] = "Configuration.Lanenum.Wait",
		[pcie_ltssm_cfg_complete] = "Configuration.Complete",
		[pcie_ltssm_cfg_idle] = "Configuration.Idle",
		[pcie_ltssm_recovery_rcvrlock] = "Recovery.RcvrLock",
		[pcie_ltssm_recovery_speed] = "Recovery.Speed",
		[pcie_ltssm_recovery_rcvrcfg] = "Recovery.RcvrCfg",
		[pcie_ltssm_recovery_idle] = "Recovery.Idle",
		[pcie_ltssm_l0] = "L0",
		[pcie_ltssm_reserved_11] = "Reserved (0x11)",
		[pcie_ltssm_reserved_12] = "Reserved (0x12)",
		[pcie_ltssm_reserved_13] = "Reserved (0x13)",
		[pcie_ltssm_reserved_14] = "Reserved (0x14)",
		[pcie_ltssm_reserved_15] = "Reserved (0x15)",
		[pcie_ltssm_reserved_16] = "Reserved (0x16)",
		[pcie_ltssm_l1_entry] = "L1.Entry",
		[pcie_ltssm_l1_idle] = "L1.Idle",
		[pcie_ltssm_reserved_19] = "Reserved (0x19)",
		[pcie_ltssm_reserved_1a] = "Reserved (0x1a)",
		[pcie_ltssm_disabled] = "Disabled",
		[pcie_ltssm_loopback_entry_master] = "Loopback_Entry_Master",
		[pcie_ltssm_loopback_active_master] = "Loopback_Active_Master",
		[pcie_ltssm_loopback_exit_master] = "Loopback_Exit_Master",
		[pcie_ltssm_loopback_entry_slave] = "Loopback_Entry_Slave",
		[pcie_ltssm_loopback_active_slave] = "Loopback_Active_Slave",
		[pcie_ltssm_loopback_exit_slave] = "Loopback_Exit_Slave",
		[pcie_ltssm_hot_reset] = "Hot_Reset",
		[pcie_ltssm_recovery_eq_phase0] = "Recovery_Equalization_Phase0",
		[pcie_ltssm_recovery_eq_phase1] = "Recovery_Equalization_Phase1",
		[pcie_ltssm_recovery_eq_phase2] = "Recovery_Equalization_Phase2",
		[pcie_ltssm_recovery_eq_phase3] = "Recovery_Equalization_Phase3",
	};

	if ((state < (pcie_ltssm_t)(sizeof(names) / sizeof(names[0]))) && (names[state] != NULL)) {
		return names[state];
	}

	return "Reserved/Unknown";
}

pcie_linkStatus_t pcie_linkStatus(void *rc)
{
	pcie_linkStatus_t ret = { 0 };
	uint32_t reg = pcie_regRead(rc, PCIE_RC_PHY_STATUS);

	ret.raw = reg;

	/* Bit 0: 5 GT/s, bit 12: 8 GT/s (bits 10:9 are the lane reversal mode) */
	if ((reg & (1u << 12)) != 0u) {
		ret.rate = 3;
	}
	else if ((reg & (1u << 0)) != 0u) {
		ret.rate = 2;
	}
	else {
		ret.rate = 1;
	}

	ret.width = 1u << (((reg >> 1) & 0x3u) | ((reg >> 11) & 0x4u));
	ret.ltssm = (pcie_ltssm_t)((reg >> 3) & 0x3fu);
	ret.up = ((reg >> 11) & 0x1u) != 0u;

	return ret;
}


bool pcie_linkLog(void *rc)
{
	pcie_linkStatus_t st = pcie_linkStatus(rc);

	if (st.up) {
		pcie_log("pcie: link up, gen%u x%u, ltssm %s\n", st.rate, st.width, pcie_ltssmStr(st.ltssm));
	}
	else {
		pcie_log("pcie: link down, phy status 0x%x\n", st.raw);
	}

	return st.up;
}
