/*
 * Phoenix-RTOS
 *
 * PCI Express core - internal definitions (private)
 *
 * Copyright 2025-2026 Phoenix Systems
 * Author: Dariusz Sabala, Mikolaj Matalowski
 *
 * %LICENSE%
 */

#ifndef PHOENIX_PCIE_PRIV_H
#define PHOENIX_PCIE_PRIV_H

#include <stdint.h>
#include <stdbool.h>
#include <sys/rb.h>
#include <sys/types.h>

#include "logger.h"
#include "pcie_rc.h"


#define PCIE_IRQ_THREAD_PRIO      1
#define PCIE_IRQ_THREAD_STACKSZ   8192
#define PCIE_IRQ_QUEUE_SIZE       128

#define PCIE_ALIGN_UP(x, a) (((x) + ((a) - 1u)) & ~((a) - 1u))


extern logger_ctx_t pcie_logger;

#define pcie_log(...) ((void)logger_log(pcie_logger, __VA_ARGS__))


typedef enum {
	pcie_intx_a,
	pcie_intx_b,
	pcie_intx_c,
	pcie_intx_d
} pcie_intx_t;


typedef enum {
	pcie_irq_intx,
	pcie_irq_msi,
} pcie_irqType_t;


/* Interrupt record passed from ISR to irq thread */
typedef struct {
	uint16_t requesterId;
	pcie_irqType_t type;
	union {
		struct {
			uint32_t addr;
			uint32_t payload;
		} msi;
		pcie_intx_t intx;
	};
} pcie_irqInfo_t;


struct _pcie_ctx_t {
	const pcie_rc_t *rc; /* Root complex driver and configuration */
	pcie_ctx_t *next;    /* Next initialized root complex */
	void *ecam;          /* ECAM space, set by the root complex driver */

	pcie_dev_t root; /* Pseudo-node, children are devices on bus 0 */

	/* Enumeration state */
	uint8_t nextBus;
	struct {
		uint64_t cur;
		uint64_t limit;
	} win[pcie_win_count];

	/* MSI */
	uint32_t nextMsiPayload;
	rbtree_t msiTree; /* pcie_dev_t by msi.base..msi.base + msi.nvec range */

	/* Irq thread */
	handle_t lock;
	handle_t queue;
	handle_t handlerDone;   /* Signalled when inHandler is cleared */
	pcie_dev_t *inHandler;  /* Device whose MSI handler is running */
	unsigned int syncWaiters;
	handle_t irqHandle;
	int irqTid;
	void *irqStack;
	volatile bool stop;
	bool irqRunning;

	/* ISR -> irq thread */
	volatile uint32_t ctrlEvents; /* Root complex driver defined, see pcie_rcOps_t.irqService */
	pcie_irqInfo_t irqQueue[PCIE_IRQ_QUEUE_SIZE];
	volatile int irqRd;
	volatile int irqWr;
};


/* pcie_enum.c */
int pcie_enumerate(pcie_ctx_t *ctx);
void pcie_freeTree(pcie_ctx_t *ctx);
void pcie_logBars(const pcie_dev_t *d);

/* pcie_irq.c */
void pcie_msiInit(pcie_ctx_t *ctx);
int pcie_irqStart(pcie_ctx_t *ctx);
void pcie_irqStop(pcie_ctx_t *ctx);

#endif
