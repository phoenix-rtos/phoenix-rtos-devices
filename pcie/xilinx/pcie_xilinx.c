/*
 * Phoenix-RTOS
 *
 * Xilinx AXI PCIe root complex driver
 *
 * Copyright 2025-2026 Phoenix Systems
 * Author: Mikolaj Matalowski
 * Assisted-by: claude-opus-5.5
 *
 * %LICENSE%
 */

#include <errno.h>
#include <stdatomic.h>
#include <unistd.h>
#include <sys/interrupt.h>
#include <sys/mman.h>
#include <sys/threads.h>

#include <pci_core/pcie_regs.h>

#include "pcie_priv.h"
#include "pcie_ecam.h"
#include "pcie_link.h"
#include "pcie_xilinx.h"
#include "pcie_xilinx_regs.h"


/* ctx->ctrlEvents: PCIE_RC_INT_DECODE bits (bits 0-27) and the ones below */
#define PCIE_XIL_EV_FIFO_OVERFLOW (1u << 30) /* Interrupt FIFO overflowed, interrupts were lost */
#define PCIE_XIL_EV_UNMASK        (1u << 31) /* Irq queue was full, unmask once it is drained */


static inline const pcie_xilinxCfg_t *pcie_xilinxCfg(const pcie_ctx_t *ctx)
{
	return ctx->rc->cfg;
}


/* ---- Root complex bring-up ---- */

static void pcie_xilinxReset(pcie_ctx_t *ctx)
{
	/*
	 * PERST is not wired to the endpoint, reset the link with secondary bus
	 * reset in the root port bridge control register (upper half of 0x3c).
	 */
	const uint32_t sbr = (uint32_t)PCIE_BRIDGE_CTRL_SBR << 16;
	uint32_t reg = pcie_ecamRead32(ctx->ecam, 0, 0, 0, PCIE_CFG_INT_LINE);

	pcie_ecamWrite32(ctx->ecam, 0, 0, 0, PCIE_CFG_INT_LINE, reg | sbr);
	pcie_log("pcie: secondary bus reset asserted: %u\n",
			(pcie_ecamRead32(ctx->ecam, 0, 0, 0, PCIE_CFG_INT_LINE) & sbr) != 0u);

	/* Hold reset for at least 1 ms (spec), use 2 ms */
	usleep(2 * 1000);

	pcie_ecamWrite32(ctx->ecam, 0, 0, 0, PCIE_CFG_INT_LINE, reg & ~sbr);
	pcie_log("pcie: secondary bus reset asserted: %u\n",
			(pcie_ecamRead32(ctx->ecam, 0, 0, 0, PCIE_CFG_INT_LINE) & sbr) != 0u);

	/* Wait for the link */
	usleep(50 * 1000);
}


static void pcie_xilinxLogInfo(pcie_ctx_t *ctx)
{
	uint32_t info = pcie_regRead(ctx->ecam, PCIE_RC_BRIDGE_INFO);
	const char *gen = "unknown";

	if ((info & PCIE_RC_BRIDGE_INFO_GEN3) != 0u) {
		gen = "gen3";
	}
	else if ((info & PCIE_RC_BRIDGE_INFO_GEN2) != 0u) {
		gen = "gen2";
	}

	pcie_log("pcie: bridge %s capable, root port %spresent\n", gen,
			((info & PCIE_RC_BRIDGE_INFO_RP) != 0u) ? "" : "not ");
}


static void pcie_xilinxSetup(pcie_ctx_t *ctx)
{
	uint64_t win = ~0ull;

	/*
	 * Identity AXI -> PCIe translation: the AXI BAR starts at the lowest window
	 * of the table (the windows share the bridge's AXI BAR address range)
	 */
	for (int i = 0; i < pcie_win_count; i++) {
		if ((ctx->rc->win[i].limit > ctx->rc->win[i].base) && (ctx->rc->win[i].base < win)) {
			win = ctx->rc->win[i].base;
		}
	}

	/* Disable and clear interrupts */
	pcie_regWrite(ctx->ecam, PCIE_RC_INT_MASK, 0u);
	pcie_regModify(ctx->ecam, PCIE_RC_INT_DECODE, PCIE_RC_INT_CLEAR_ALL, PCIE_RC_INT_CLEAR_ALL);

	/* Route all MSI to the root port interrupt FIFO. TODO: same for INTx */
	pcie_regWrite(ctx->ecam, PCIE_RC_RP_MSI_DECODE1, ~0u);
	pcie_regWrite(ctx->ecam, PCIE_RC_RP_MSI_DECODE2, ~0u);

	/* Root port stays disabled until enumeration is complete */
	pcie_regWrite(ctx->ecam, PCIE_RC_RP_STATUS_CTRL, 0u);

	/* AXI -> PCIe address translation */
	for (int i = 0; i < PCIE_RC_AXIBAR_COUNT; i++) {
		pcie_regWrite(ctx->ecam, PCIE_RC_AXIBAR2PCIE_U(i), (uint32_t)(win >> 32));
		pcie_regWrite(ctx->ecam, PCIE_RC_AXIBAR2PCIE_L(i), (uint32_t)win);
	}

	/* MSI target address intercepted by the root port */
	pcie_regWrite(ctx->ecam, PCIE_RC_RP_MSI_BASE_HI, (uint32_t)(ctx->rc->msiAddr >> 32));
	pcie_regWrite(ctx->ecam, PCIE_RC_RP_MSI_BASE_LO, (uint32_t)ctx->rc->msiAddr);
}


static int pcie_xilinxInit(pcie_ctx_t *ctx)
{
	const pcie_xilinxCfg_t *cfg = pcie_xilinxCfg(ctx);

	/* ECAM space with root port bridge registers on top of bus 0 */
	ctx->ecam = mmap(NULL, cfg->size, PROT_WRITE | PROT_READ,
			MAP_DEVICE | MAP_PHYSMEM | MAP_ANONYMOUS, -1, (off_t)cfg->base);
	if (ctx->ecam == MAP_FAILED) {
		ctx->ecam = NULL;
		return -ENOMEM;
	}

	pcie_xilinxReset(ctx);
	pcie_xilinxLogInfo(ctx);

	if (!pcie_linkLog(ctx->ecam)) {
		(void)munmap(ctx->ecam, cfg->size);
		ctx->ecam = NULL;
		return -EAGAIN;
	}

	pcie_xilinxSetup(ctx);

	return 0;
}


static void pcie_xilinxDone(pcie_ctx_t *ctx)
{
	/* TODO: disable the root port */
	(void)munmap(ctx->ecam, pcie_xilinxCfg(ctx)->size);
	ctx->ecam = NULL;
}


static void pcie_xilinxEnable(pcie_ctx_t *ctx)
{
	pcie_regWrite(ctx->ecam, PCIE_RC_RP_STATUS_CTRL, PCIE_RC_RP_ENABLE);
	pcie_log("pcie: root port enabled\n");
}


/* ---- Interrupts ---- */

__attribute__((section(".interrupt"))) static int pcie_xilinxIsr(unsigned int n, void *arg)
{
	pcie_ctx_t *ctx = arg;
	void *rc = ctx->ecam;
	uint32_t status, events = 0u;
	uint32_t rp;

	(void)n;

	/* Mask, latch and acknowledge later */
	pcie_regWrite(rc, PCIE_RC_INT_MASK, 0u);
	status = pcie_regRead(rc, PCIE_RC_INT_DECODE);

	rp = pcie_regRead(rc, PCIE_RC_RP_STATUS_CTRL);

	/*
	 * Overflow bits are RW1C, bit 0 (bridge enable) is RW - always write it back
	 * so acknowledging an overflow does not disable the root port.
	 */
	if ((rp & PCIE_RC_RP_ERR_FIFO_OVERFLOW) != 0u) {
		pcie_regWrite(rc, PCIE_RC_RP_STATUS_CTRL, (rp & PCIE_RC_RP_ENABLE) | PCIE_RC_RP_ERR_FIFO_OVERFLOW);
	}

	/* Drain error FIFO (reads are non-destructive, write back to pop) */
	while ((rp & PCIE_RC_RP_ERR_FIFO_NOT_EMPTY) != 0u) {
		uint32_t msg = pcie_regRead(rc, PCIE_RC_RP_ERR_FIFO);
		while ((msg & PCIE_RC_RP_ERR_FIFO_VALID) != 0u) {
			pcie_regWrite(rc, PCIE_RC_RP_ERR_FIFO, msg);
			msg = pcie_regRead(rc, PCIE_RC_RP_ERR_FIFO);
		}

		pcie_regWrite(rc, PCIE_RC_RP_STATUS_CTRL, (rp & PCIE_RC_RP_ENABLE) | PCIE_RC_RP_ERR_FIFO_OVERFLOW);
		rp = pcie_regRead(rc, PCIE_RC_RP_STATUS_CTRL);
	}

	if ((rp & PCIE_RC_RP_INT_FIFO_OVERFLOW) != 0u) {
		events |= PCIE_XIL_EV_FIFO_OVERFLOW;
		pcie_regWrite(rc, PCIE_RC_RP_STATUS_CTRL, (rp & PCIE_RC_RP_ENABLE) | PCIE_RC_RP_INT_FIFO_OVERFLOW);
	}

	/* Move endpoint interrupts from the RC FIFO to the irq thread ring */
	while ((pcie_regRead(rc, PCIE_RC_RP_STATUS_CTRL) & PCIE_RC_RP_INT_FIFO_NOT_EMPTY) != 0u) {
		uint32_t fifo = pcie_regRead(rc, PCIE_RC_RP_INT_FIFO1);
		int rd = atomic_load(&ctx->irqRd);
		int wr = atomic_load(&ctx->irqWr);
		pcie_irqInfo_t *info;

		if (rd == ((wr + 1) % PCIE_IRQ_QUEUE_SIZE)) {
			/* Ring full - leave interrupts masked, irq thread unmasks after draining */
			(void)atomic_fetch_or(&ctx->ctrlEvents, status | events | PCIE_XIL_EV_UNMASK);
			return 1;
		}

		info = &ctx->irqQueue[wr];
		info->requesterId = (uint16_t)(fifo & 0xffffu);

		if ((fifo & PCIE_RC_RP_INT_FIFO1_MSI) != 0u) {
			info->type = pcie_irq_msi;
			info->msi.addr = (fifo >> 16) & 0x3ffu;
			info->msi.payload = pcie_regRead(rc, PCIE_RC_RP_INT_FIFO2);
		}
		else {
			info->type = pcie_irq_intx;
			if ((fifo & PCIE_RC_RP_INT_FIFO1_INTX1) == 0u) {
				info->intx = ((fifo & PCIE_RC_RP_INT_FIFO1_INTX0) != 0u) ? pcie_intx_b : pcie_intx_a;
			}
			else {
				info->intx = ((fifo & PCIE_RC_RP_INT_FIFO1_INTX0) != 0u) ? pcie_intx_d : pcie_intx_c;
			}
		}

		/* Publish only after the slot is filled */
		atomic_store(&ctx->irqWr, (wr + 1) % PCIE_IRQ_QUEUE_SIZE);

		/* Pop the RC FIFO entry */
		pcie_regWrite(rc, PCIE_RC_RP_INT_FIFO1, PCIE_RC_RP_INT_FIFO1_VALID);
	}

	/* Acknowledge handled sources. TODO: handle sources other than endpoint interrupts */
	pcie_regWrite(rc, PCIE_RC_INT_DECODE, status);

	/* Unmask only supported interrupts */
	pcie_regWrite(rc, PCIE_RC_INT_MASK, PCIE_RC_INT_MSI | PCIE_RC_INT_LINK_DOWN);

	if ((status | events) != 0u) {
		(void)atomic_fetch_or(&ctx->ctrlEvents, status | events);
	}

	return (status != 0u) ? 1 : 0;
}


static int pcie_xilinxIrqAttach(pcie_ctx_t *ctx)
{
	unsigned int irq = pcie_xilinxCfg(ctx)->irq;
	int err;

	err = interrupt(irq, pcie_xilinxIsr, ctx, ctx->queue, &ctx->irqHandle);
	if (err < 0) {
		pcie_log("pcie: failed to register irq %u: %d\n", irq, err);
		return err;
	}

	/* Only MSI is handled for now - mask other sources until the first interrupt */
	pcie_regWrite(ctx->ecam, PCIE_RC_INT_MASK, PCIE_RC_INT_MSI);
	pcie_regWrite(ctx->ecam, PCIE_RC_BRIDGE_STATUS_CTRL, 0u);

	return 0;
}


static void pcie_xilinxIrqDetach(pcie_ctx_t *ctx)
{
	pcie_regWrite(ctx->ecam, PCIE_RC_INT_MASK, 0u);
	(void)resourceDestroy(ctx->irqHandle);
}


static void pcie_xilinxIrqService(pcie_ctx_t *ctx, uint32_t events)
{
	if ((events & PCIE_XIL_EV_FIFO_OVERFLOW) != 0u) {
		/* TODO: recover - interrupts were lost */
		pcie_log("pcie: interrupt FIFO overflow\n");
	}

	if ((events & PCIE_RC_INT_LINK_DOWN) != 0u) {
		(void)pcie_linkLog(ctx->ecam);
	}

	if ((events & PCIE_XIL_EV_UNMASK) != 0u) {
		pcie_regWrite(ctx->ecam, PCIE_RC_INT_MASK, PCIE_RC_INT_MSI | PCIE_RC_INT_LINK_DOWN);
	}
}


const pcie_rcOps_t pcie_xilinxOps = {
	.init = pcie_xilinxInit,
	.done = pcie_xilinxDone,
	.enable = pcie_xilinxEnable,
	.irqAttach = pcie_xilinxIrqAttach,
	.irqDetach = pcie_xilinxIrqDetach,
	.irqService = pcie_xilinxIrqService,
};
