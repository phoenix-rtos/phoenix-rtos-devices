/*
 * Phoenix-RTOS
 *
 * PCI Express core - context, configuration space access, lookup
 *
 * Copyright 2025-2026 Phoenix Systems
 * Author: Mikolaj Matalowski
 *
 * %LICENSE%
 */

#include <errno.h>
#include <fcntl.h>
#include <stdlib.h>
#include <unistd.h>
#include <sys/mman.h>

#include <pci_core/pcie_regs.h>

#include "pcie_priv.h"
#include "pcie_ecam.h"


#define PCIE_LOG_FILE_PATH "pcie_root.log"

#define PCIE_CAP_MAX_ITER     48  /* (256 - 64) / 4 */
#define PCIE_EXT_CAP_MAX_ITER 960 /* (4096 - 256) / 4 */


logger_ctx_t pcie_logger = NULL;


/* ---- Logger ---- */

static int pcie_logWrite(logger_ctx_t ctx, const void *buf, size_t len, void *arg)
{
	int fd = (int)(intptr_t)arg;
	size_t done = 0;

	(void)ctx;

	while (done < len) {
		ssize_t ret = write(fd, (const char *)buf + done, len - done);
		if (ret < 0) {
			if (errno == EINTR) {
				continue;
			}
			return -EAGAIN;
		}
		done += (size_t)ret;
	}

	return 0;
}


static void pcie_logInit(void)
{
	struct logger_options_t opts = { .delay_milis = 100, .queue_size = _PAGE_SIZE };
	int fd;

	if (pcie_logger != NULL) {
		return;
	}

	pcie_logger = logger_init(&opts);
	if (pcie_logger == NULL) {
		return;
	}

	fd = open(PCIE_LOG_FILE_PATH, O_CREAT | O_RDWR | O_APPEND, 0644);
	if (fd >= 0) {
		(void)logger_push_callback(pcie_logger, pcie_logWrite, (void *)(intptr_t)fd);
	}
}


/* ---- Configuration space access ---- */

uint32_t pcie_cfgRead32(const pcie_dev_t *d, uint16_t off)
{
	return pcie_ecamRead32(d->ctx->ecam, d->bus, d->dev, d->func, off);
}


uint16_t pcie_cfgRead16(const pcie_dev_t *d, uint16_t off)
{
	return pcie_ecamRead16(d->ctx->ecam, d->bus, d->dev, d->func, off);
}


uint8_t pcie_cfgRead8(const pcie_dev_t *d, uint16_t off)
{
	return pcie_ecamRead8(d->ctx->ecam, d->bus, d->dev, d->func, off);
}


void pcie_cfgWrite32(const pcie_dev_t *d, uint16_t off, uint32_t val)
{
	pcie_ecamWrite32(d->ctx->ecam, d->bus, d->dev, d->func, off, val);
}


/*
 * Sub-dword writes are emulated with read-modify-write of the whole dword.
 * Bits that are RW1C in the other half of the dword (status registers) must be
 * written as 0, otherwise the write would clear them.
 */
static uint32_t pcie_rw1cMask(const pcie_dev_t *d, uint16_t dw)
{
	if (dw == PCIE_CFG_COMMAND) {
		return 0xffff0000u; /* Status */
	}

	if ((d->hdrType == PCIE_HDR_TYPE_BRIDGE) && (dw == 0x1cu)) {
		return 0xffff0000u; /* Secondary status */
	}

	if ((d->pcieCap != 0u) &&
			((dw == d->pcieCap + PCIE_EXP_DEVCTL) || (dw == d->pcieCap + 0x10u) || (dw == d->pcieCap + 0x18u))) {
		return 0xffff0000u; /* Device / link / slot status */
	}

	return 0u;
}


static void pcie_cfgWriteMasked(const pcie_dev_t *d, uint16_t off, uint32_t mask, uint32_t val)
{
	uint16_t dw = off & ~0x3u;
	unsigned int shift = (off & 0x3u) * 8u;
	uint32_t reg = pcie_cfgRead32(d, dw) & ~pcie_rw1cMask(d, dw);

	reg = (reg & ~(mask << shift)) | ((val & mask) << shift);
	pcie_cfgWrite32(d, dw, reg);
}


void pcie_cfgWrite16(const pcie_dev_t *d, uint16_t off, uint16_t val)
{
	pcie_cfgWriteMasked(d, off & ~0x1u, 0xffffu, val);
}


void pcie_cfgWrite8(const pcie_dev_t *d, uint16_t off, uint8_t val)
{
	pcie_cfgWriteMasked(d, off, 0xffu, val);
}


/* ---- Capabilities ---- */

uint8_t pcie_findCap(const pcie_dev_t *d, uint8_t id)
{
	uint8_t ptr;

	if ((pcie_cfgRead16(d, PCIE_CFG_STATUS) & PCIE_STATUS_CAP_LIST) == 0u) {
		return 0;
	}

	ptr = pcie_cfgRead8(d, PCIE_CFG_CAP_PTR) & ~0x3u;
	for (int i = 0; (i < PCIE_CAP_MAX_ITER) && (ptr >= PCIE_CAP_LIST_MIN); i++) {
		uint16_t hdr = pcie_cfgRead16(d, ptr);

		if ((hdr & 0xffu) == id) {
			return ptr;
		}

		ptr = (uint8_t)(hdr >> 8) & ~0x3u;
	}

	return 0;
}


uint16_t pcie_findExtCap(const pcie_dev_t *d, uint16_t id)
{
	uint16_t off = PCIE_EXT_CAP_BASE;

	/* Extended configuration space exists only on PCI Express functions */
	if (d->pcieCap == 0u) {
		return 0;
	}

	for (int i = 0; i < PCIE_EXT_CAP_MAX_ITER; i++) {
		uint32_t hdr = pcie_cfgRead32(d, off);

		if ((hdr == 0u) || (hdr == ~0u)) {
			return 0;
		}

		if ((hdr & 0xffffu) == id) {
			return off;
		}

		off = (uint16_t)((hdr >> 20) & 0xffcu);
		if (off < PCIE_EXT_CAP_BASE) {
			return 0;
		}
	}

	return 0;
}


/* ---- Lookup ---- */

pcie_dev_t *pcie_rootDev(pcie_ctx_t *ctx)
{
	return &ctx->root;
}


pcie_dev_t *pcie_nextDev(pcie_ctx_t *ctx, pcie_dev_t *prev)
{
	if (prev == NULL) {
		return ctx->root.child;
	}

	if (prev->child != NULL) {
		return prev->child;
	}

	/* Devices on bus 0 have no parent - climbing stops at the root */
	while (prev != NULL) {
		if (prev->next != NULL) {
			return prev->next;
		}
		prev = prev->parent;
	}

	return NULL;
}


pcie_dev_t *pcie_findDev(pcie_ctx_t *ctx, uint16_t vendor, uint16_t device, pcie_dev_t *from)
{
	for (pcie_dev_t *d = pcie_nextDev(ctx, from); d != NULL; d = pcie_nextDev(ctx, d)) {
		if (((vendor == PCIE_ANY_ID) || (d->vendor == vendor)) &&
				((device == PCIE_ANY_ID) || (d->device == device))) {
			return d;
		}
	}

	return NULL;
}


/* Pre-order successor of prev, restricted to devices behind root */
static pcie_dev_t *pcie_nextDevBelow(const pcie_dev_t *root, pcie_dev_t *prev)
{
	if (prev->child != NULL) {
		return prev->child;
	}

	while ((prev != NULL) && (prev != root)) {
		if (prev->next != NULL) {
			return prev->next;
		}
		prev = prev->parent;
	}

	return NULL;
}


int pcie_walkBridge(pcie_ctx_t *ctx, pcie_dev_t *root, int (*cb)(pcie_dev_t *, void *), void *arg)
{
	int ret = 0;

	(void)ctx;

	for (pcie_dev_t *d = root->child; d != NULL; d = pcie_nextDevBelow(root, d)) {
		ret = cb(d, arg);
		if (ret < 0) {
			break;
		}
	}

	return ret;
}


void pcie_printTree(pcie_ctx_t *ctx)
{
	for (pcie_dev_t *d = pcie_nextDev(ctx, NULL); d != NULL; d = pcie_nextDev(ctx, d)) {
		int depth = 0;

		for (const pcie_dev_t *p = d->parent; p != NULL; p = p->parent) {
			depth++;
		}

		if (pcie_isBridge(d)) {
			pcie_log("pcie: %*s-%02x:%02x.%u [%04x:%04x] bridge, buses %u-%u\n", depth * 2, "",
					d->bus, d->dev, d->func, d->vendor, d->device, d->secBus, d->subBus);
		}
		else {
			pcie_log("pcie: %*s-%02x:%02x.%u [%04x:%04x] class %06x\n", depth * 2, "",
					d->bus, d->dev, d->func, d->vendor, d->device, d->classRev >> 8);
			pcie_logBars(d);
		}
	}
}


/* ---- Context ---- */

pcie_ctx_t *pcie_nextCtx(pcie_ctx_t *ctx)
{
	return ctx->next;
}


__attribute__((unused)) static int pcie_tuneMpsNoP2P(pcie_dev_t *d, void *arg)
{
	uint16_t ctl;
	uint16_t mps;

	(void)arg;

	if (d->pcieCap == 0u) {
		return 0;
	}

	/* Largest payload this function supports, capped by the upstream port (already tuned, pre-order) */
	mps = (uint16_t)(pcie_cfgRead32(d, d->pcieCap + PCIE_EXP_DEVCAP) & PCIE_EXP_DEVCAP_PAYLOAD);
	if ((d->parent != NULL) && (d->parent->pcieCap != 0u)) {
		uint16_t pmps = (pcie_cfgRead16(d->parent, d->parent->pcieCap + PCIE_EXP_DEVCTL) &
								PCIE_EXP_DEVCTL_PAYLOAD) >>
				PCIE_EXP_DEVCTL_PAYLOAD_SHIFT;
		if (pmps < mps) {
			mps = pmps;
		}
	}

	/* MRRS = MPS: completions from the RC then never exceed this function's MPS */
	ctl = pcie_cfgRead16(d, d->pcieCap + PCIE_EXP_DEVCTL);
	ctl &= ~(PCIE_EXP_DEVCTL_PAYLOAD | PCIE_EXP_DEVCTL_READRQ);
	ctl |= (mps << PCIE_EXP_DEVCTL_PAYLOAD_SHIFT) | (mps << PCIE_EXP_DEVCTL_READRQ_SHIFT);
	pcie_cfgWrite16(d, d->pcieCap + PCIE_EXP_DEVCTL, ctl);

	pcie_log("pcie: %02x:%02x.%u MPS/MRRS %u B\n", d->bus, d->dev, d->func, 128u << mps);

	return 0;
}


static int pcie_initRc(const pcie_rc_t *rc, pcie_ctx_t **out)
{
	pcie_ctx_t *ctx;
	int err;

	ctx = calloc(1, sizeof(*ctx));
	if (ctx == NULL) {
		return -ENOMEM;
	}
	ctx->rc = rc;

	err = rc->ops->init(ctx);
	if (err < 0) {
		goto fail_rc;
	}

	pcie_msiInit(ctx);

	err = pcie_enumerate(ctx);
	if (err < 0) {
		pcie_log("pcie: enumeration failed: %d\n", err);
		goto fail_enum;
	}
	pcie_log("pcie: enumeration done\n");

#ifdef PCIE_TUNE_MPS_NO_P2P
	pcie_log("pcie: Tuning MPS (no p2p transfers)\n");
	pcie_walkBridge(ctx, pcie_rootDev(ctx), pcie_tuneMpsNoP2P, NULL);
#endif

	err = pcie_irqStart(ctx);
	if (err < 0) {
		pcie_log("pcie: failed to start irq handling: %d\n", err);
		goto fail_enum;
	}

	rc->ops->enable(ctx);

	*out = ctx;

	return 0;

fail_enum:
	pcie_freeTree(ctx);
	rc->ops->done(ctx);
fail_rc:
	free(ctx);
	return err;
}

#include <stdio.h>

int pcie_init(pcie_ctx_t **out)
{
	pcie_ctx_t **tail;
	int err = -ENODEV;

	if (out == NULL) {
		return -EINVAL;
	}

	pcie_logInit();

	*out = NULL;
	tail = out;

	for (size_t i = 0; i < pcie_rcCount; i++) {
		printf("Initialize %s\n", pcie_rcTable[i].name);
		int ret = pcie_initRc(&pcie_rcTable[i], tail);

		if (ret < 0) {
			pcie_log("pcie: %s: init failed: %d\n", pcie_rcTable[i].name, ret);
			err = ret;
			continue;
		}

		pcie_log("pcie: %s: ready\n", pcie_rcTable[i].name);
		tail = &(*tail)->next;
	}
	printf("All PCIe root complexes have been initialized\n");

	return (*out != NULL) ? 0 : err;
}


void pcie_done(pcie_ctx_t *ctx)
{
	while (ctx != NULL) {
		pcie_ctx_t *next = ctx->next;

		/* TODO: put devices into a safe state */
		pcie_irqStop(ctx);
		pcie_freeTree(ctx);
		ctx->rc->ops->done(ctx);
		free(ctx);

		ctx = next;
	}
}
