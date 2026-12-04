/*
 * Phoenix-RTOS
 *
 * PCI Express core - root complex driver interface (private)
 *
 * Copyright 2026 Phoenix Systems
 * Author: Mikolaj Matalowski
 *
 * %LICENSE%
 */

#ifndef PHOENIX_PCIE_RC_H
#define PHOENIX_PCIE_RC_H

#include <stddef.h>
#include <stdint.h>

#include <pci_core/pci.h>


typedef enum {
	pcie_win_io,
	pcie_win_mem32,
	pcie_win_mem32p,
	pcie_win_mem64p,
	pcie_win_count
} pcie_win_t;


/*
 * Root complex driver callbacks. The core calls them in order:
 * init -> (enumeration) -> irqAttach -> enable ... irqDetach -> done.
 *
 * The ISR registered by irqAttach puts endpoint interrupts into ctx->irqQueue and
 * ORs driver-defined event bits into ctx->ctrlEvents. The irq thread dispatches the
 * queue and then passes the events to irqService.
 */
typedef struct {
	int (*init)(pcie_ctx_t *ctx);      /* Map, reset, link up, program BAR/MSI translation, set ctx->ecam */
	void (*done)(pcie_ctx_t *ctx);     /* Release what init acquired */
	void (*enable)(pcie_ctx_t *ctx);   /* Enumeration done, irq handling running */
	int (*irqAttach)(pcie_ctx_t *ctx); /* Register ISR on ctx->queue (handle in ctx->irqHandle), unmask */
	void (*irqDetach)(pcie_ctx_t *ctx);
	void (*irqService)(pcie_ctx_t *ctx, uint32_t events); /* Irq thread context, ctx->lock held */
} pcie_rcOps_t;


/* Root complex instance */
typedef struct {
	const char *name;
	const pcie_rcOps_t *ops;
	const void *cfg;  /* Driver specific configuration */
	uint64_t msiAddr; /* MSI target address programmed into endpoints */
	struct {
		uint64_t base; /* Address on PCIe == CPU physical address */
		uint64_t limit;
	} win[pcie_win_count]; /* BAR windows, base == limit means unsupported */
} pcie_rc_t;


/* Root complexes initialized by pcie_init(), defined per target */
extern const pcie_rc_t pcie_rcTable[];
extern const size_t pcie_rcCount;

#endif
