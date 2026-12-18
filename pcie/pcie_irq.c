/*
 * Phoenix-RTOS
 *
 * PCI Express core - MSI and interrupt dispatching
 *
 * Copyright 2025-2026 Phoenix Systems
 * Author: Mikolaj Matalowski
 *
 * %LICENSE%
 */

#include <errno.h>
#include <stdatomic.h>
#include <stdlib.h>
#include <sys/interrupt.h>
#include <sys/threads.h>

#include <pci_core/pcie_regs.h>

#include "pcie_priv.h"


/* ---- MSI bookkeeping ---- */

/*
 * Payload blocks never overlap, so ordering by range is consistent and a lookup
 * with a single-payload key finds the block containing it.
 */
static int pcie_msiCmp(rbnode_t *n1, rbnode_t *n2)
{
	const pcie_dev_t *d1 = lib_treeof(pcie_dev_t, msi.node, n1);
	const pcie_dev_t *d2 = lib_treeof(pcie_dev_t, msi.node, n2);

	if ((d1->msi.base + d1->msi.nvec) <= d2->msi.base) {
		return -1;
	}

	return ((d2->msi.base + d2->msi.nvec) <= d1->msi.base) ? 1 : 0;
}


void pcie_msiInit(pcie_ctx_t *ctx)
{
	ctx->nextMsiPayload = 0;
	lib_rbInit(&ctx->msiTree, pcie_msiCmp, NULL);
}


/* Must be called with ctx->lock held */
static pcie_dev_t *pcie_msiFind(pcie_ctx_t *ctx, uint32_t payload)
{
	pcie_dev_t key;
	rbnode_t *node;

	key.msi.base = payload;
	key.msi.nvec = 1u;
	node = lib_rbFind(&ctx->msiTree, &key.msi.node);

	return (node == NULL) ? NULL : lib_treeof(pcie_dev_t, msi.node, node);
}


int pcie_msiEnable(pcie_dev_t *d, unsigned int nvec, pcie_irqHandler_t handler, void *arg)
{
	pcie_ctx_t *ctx = d->ctx;
	uint32_t ctrl, base, n, log2n, mmc;
	uint16_t cmd;
	uint8_t cap = d->msiCap;

	if (cap == 0u) {
		return -ENODEV;
	}

	if (nvec == 0u) {
		return -EINVAL;
	}

	ctrl = pcie_cfgRead32(d, cap + PCIE_MSI_CTRL);

	/* Clamp to device capability (log2 encoded, 0..5) and round down to a power of 2 */
	mmc = (ctrl >> PCIE_MSI_CTRL_MMC_SHIFT) & PCIE_MSI_CTRL_MM_MASK;
	if (mmc > 5u) {
		mmc = 5u; /* Reserved encodings */
	}
	log2n = 0u;
	while ((log2n < mmc) && ((2u << log2n) <= nvec)) {
		log2n++;
	}
	n = 1u << log2n;

	mutexLock(ctx->lock);
	if (d->msi.enabled) {
		if (d->msi.nvec != n) {
			/* TODO: support reallocation */
			mutexUnlock(ctx->lock);
			return -EBUSY;
		}
	}
	else {
		/* Block must be aligned - the device puts the vector number in the low payload bits */
		base = (ctx->nextMsiPayload + n - 1u) & ~(n - 1u);
		if ((base + n) > PCIE_MSI_DATA_MAX) {
			mutexUnlock(ctx->lock);
			return -ENOSPC;
		}
		ctx->nextMsiPayload = base + n;
		d->msi.base = base;
		d->msi.nvec = n;
		(void)lib_rbInsert(&ctx->msiTree, &d->msi.node);
		d->msi.enabled = true;
	}
	d->msi.handler = handler;
	d->msi.arg = arg;
	base = d->msi.base;
	mutexUnlock(ctx->lock);

	/* Disable INTx assertion */
	cmd = pcie_cfgRead16(d, PCIE_CFG_COMMAND);
	pcie_cfgWrite16(d, PCIE_CFG_COMMAND, cmd | PCIE_CMD_INTX_DISABLE);

	/*
	 * Program address/data (must match root port MSI base). Message Data is 16 bit,
	 * the upper half of the dword is Extended Message Data - don't touch it.
	 */
	pcie_cfgWrite32(d, cap + PCIE_MSI_ADDR_LO, (uint32_t)ctx->rc->msiAddr);
	if ((ctrl & PCIE_MSI_CTRL_64BIT) != 0u) {
		pcie_cfgWrite32(d, cap + PCIE_MSI_ADDR_HI, (uint32_t)(ctx->rc->msiAddr >> 32));
		pcie_cfgWrite16(d, cap + PCIE_MSI_DATA_64, (uint16_t)base);
	}
	else {
		pcie_cfgWrite16(d, cap + PCIE_MSI_DATA_32, (uint16_t)base);
	}

	/* Multiple Message Enable = log2(vectors), enable MSI */
	ctrl &= ~(PCIE_MSI_CTRL_MM_MASK << PCIE_MSI_CTRL_MME_SHIFT);
	ctrl |= log2n << PCIE_MSI_CTRL_MME_SHIFT;
	pcie_cfgWrite32(d, cap + PCIE_MSI_CTRL, ctrl | PCIE_MSI_CTRL_ENABLE);

	return (int)n;
}


int pcie_msiDisable(pcie_dev_t *d)
{
	pcie_ctx_t *ctx = d->ctx;
	uint32_t ctrl;
	uint8_t cap = d->msiCap;

	if (cap == 0u) {
		return -ENODEV;
	}

	/* Stop MSI generation first, then drop Multiple Message Enable to 0 (1 vector) */
	ctrl = pcie_cfgRead32(d, cap + PCIE_MSI_CTRL);
	ctrl &= ~PCIE_MSI_CTRL_ENABLE;
	pcie_cfgWrite32(d, cap + PCIE_MSI_CTRL, ctrl);
	ctrl &= ~(PCIE_MSI_CTRL_MM_MASK << PCIE_MSI_CTRL_MME_SHIFT);
	pcie_cfgWrite32(d, cap + PCIE_MSI_CTRL, ctrl);

	/*
	 * Unregister handler. The payload block is not returned to the allocator,
	 * msi.base/nvec are kept - the tree comparator needs them for removal.
	 */
	mutexLock(ctx->lock);
	if (d->msi.enabled) {
		lib_rbRemove(&ctx->msiTree, &d->msi.node);
		d->msi.enabled = false;
	}
	d->msi.handler = NULL;
	d->msi.arg = NULL;
	mutexUnlock(ctx->lock);

	return pcie_msiSynchronize(d);
}


int pcie_msiSynchronize(pcie_dev_t *d)
{
	pcie_ctx_t *ctx = d->ctx;

	if (gettid() == ctx->irqTid) {
		return -EDEADLK;
	}

	mutexLock(ctx->lock);
	ctx->syncWaiters++;
	while (ctx->inHandler == d) {
		(void)condWait(ctx->handlerDone, ctx->lock, 0);
	}
	ctx->syncWaiters--;
	mutexUnlock(ctx->lock);

	return 0;
}


/* ---- Irq thread ---- */

static bool pcie_irqPending(pcie_ctx_t *ctx)
{
	return ctx->stop || (atomic_load(&ctx->ctrlEvents) != 0u) || (atomic_load(&ctx->irqRd) != atomic_load(&ctx->irqWr));
}


static void pcie_irqDispatch(pcie_ctx_t *ctx, const pcie_irqInfo_t *info)
{
	pcie_irqHandler_t handler = NULL;
	pcie_dev_t *d = NULL;
	void *arg = NULL;
	unsigned int vector = 0u;

	if (info->type != pcie_irq_msi) {
		/*
		 * TODO: INTx - the source can't be identified, every handler sharing
		 * the line would have to check its device.
		 */
		return;
	}

	d = pcie_msiFind(ctx, info->msi.payload);
	if (d != NULL) {
		handler = d->msi.handler;
		arg = d->msi.arg;
		/* Device puts the vector number in the low bits of its payload block */
		vector = info->msi.payload - d->msi.base;
	}

	if (handler != NULL) {
		/* Call without the lock - handlers may call back into the core */
		ctx->inHandler = d;
		mutexUnlock(ctx->lock);
		handler(d, vector, arg);
		mutexLock(ctx->lock);
		ctx->inHandler = NULL;
		if (ctx->syncWaiters != 0u) {
			(void)condBroadcast(ctx->handlerDone);
		}
	}
}


static void pcie_irqThread(void *arg)
{
	pcie_ctx_t *ctx = arg;

	mutexLock(ctx->lock);

	for (;;) {
		uint32_t events;

		while (!pcie_irqPending(ctx)) {
			(void)interrupt_queueWaitLocked(ctx->queue, ctx->lock, 0);
		}

		if (ctx->stop) {
			break;
		}

		for (;;) {
			int rd = atomic_load(&ctx->irqRd);

			if (rd == atomic_load(&ctx->irqWr)) {
				break;
			}

			pcie_irqDispatch(ctx, &ctx->irqQueue[rd]);

			/* Consume after handling */
			atomic_store(&ctx->irqRd, (rd + 1) % PCIE_IRQ_QUEUE_SIZE);
		}

		/* Root complex events (errors, link state, unmasking after the queue was full) */
		events = atomic_exchange(&ctx->ctrlEvents, 0u);
		if (events != 0u) {
			ctx->rc->ops->irqService(ctx, events);
		}
	}

	mutexUnlock(ctx->lock);
	pcie_log("pcie: irq thread exit\n");
	endthread();
}


int pcie_irqStart(pcie_ctx_t *ctx)
{
	handle_t tid;
	int err;

	err = mutexCreate(&ctx->lock);
	if (err < 0) {
		return err;
	}

	err = condCreate(&ctx->handlerDone);
	if (err < 0) {
		goto fail_cond;
	}
	ctx->inHandler = NULL;
	ctx->syncWaiters = 0u;

	err = interrupt_queueCreateLocked(&ctx->queue, PH_CLOCK_RELATIVE);
	if (err < 0) {
		goto fail_queue;
	}

	ctx->irqStack = malloc(PCIE_IRQ_THREAD_STACKSZ);
	if (ctx->irqStack == NULL) {
		err = -ENOMEM;
		goto fail_stack;
	}

	ctx->stop = false;
	err = beginthreadex(pcie_irqThread, PCIE_IRQ_THREAD_PRIO, ctx->irqStack, PCIE_IRQ_THREAD_STACKSZ, ctx, &tid);
	if (err < 0) {
		goto fail_thread;
	}
	ctx->irqTid = tid;

	err = ctx->rc->ops->irqAttach(ctx);
	if (err < 0) {
		pcie_log("pcie: failed to attach irq: %d\n", err);
		mutexLock(ctx->lock);
		ctx->stop = true;
		mutexUnlock(ctx->lock);
		(void)interrupt_queueSignal(ctx->queue);
		(void)threadJoin(ctx->irqTid, 0);
		goto fail_thread;
	}

	ctx->irqRunning = true;

	return 0;

fail_thread:
	free(ctx->irqStack);
	ctx->irqStack = NULL;
fail_stack:
	(void)resourceDestroy(ctx->queue);
fail_queue:
	(void)resourceDestroy(ctx->handlerDone);
fail_cond:
	(void)resourceDestroy(ctx->lock);
	return err;
}


void pcie_irqStop(pcie_ctx_t *ctx)
{
	if (!ctx->irqRunning) {
		return;
	}

	ctx->rc->ops->irqDetach(ctx);

	mutexLock(ctx->lock);
	ctx->stop = true;
	mutexUnlock(ctx->lock);
	(void)interrupt_queueSignal(ctx->queue);
	(void)threadJoin(ctx->irqTid, 0);

	(void)resourceDestroy(ctx->queue);
	(void)resourceDestroy(ctx->handlerDone);
	(void)resourceDestroy(ctx->lock);
	free(ctx->irqStack);
	ctx->irqStack = NULL;
	ctx->irqRunning = false;
}
