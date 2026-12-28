/*
 * Phoenix-RTOS
 *
 * PCI Express core - fabric enumeration and resource assignment
 *
 * Copyright 2025-2026 Phoenix Systems
 * Author: Mikolaj Matalowski
 * Assisted-by: claude-opus-5.5
 *
 * %LICENSE%
 */

#include <errno.h>
#include <stdlib.h>
#include <sys/mman.h>

#include <pci_core/pcie_regs.h>

#include "pcie_priv.h"
#include "pcie_ecam.h"


#define PCIE_BAR_MIN_ALIGN 0x1000u /* Keep every BAR on its own page(s) so it can be mmap'ed separately */


static int pcie_scanBus(pcie_ctx_t *ctx, pcie_dev_t *parent, uint8_t bus, int depth);


/* ---- BAR window allocator ---- */

static bool pcie_winValid(const pcie_ctx_t *ctx, pcie_win_t win)
{
	return ctx->rc->win[win].limit > ctx->rc->win[win].base;
}


/*
 * Window for a memory BAR. A prefetchable BAR may be placed in a non-prefetchable
 * window (PCIe allows it), and a 64-bit BAR may take an address below 4 GiB, so a
 * target with a single 32-bit window can still assign every memory BAR.
 */
static pcie_win_t pcie_winSelect(const pcie_ctx_t *ctx, bool is64, bool pref)
{
	if (is64 && pcie_winValid(ctx, pcie_win_mem64p)) {
		return pcie_win_mem64p;
	}
	if (pref) {
		if (pcie_winValid(ctx, pcie_win_mem32p)) {
			return pcie_win_mem32p;
		}
		if (pcie_winValid(ctx, pcie_win_mem64p) && (ctx->rc->win[pcie_win_mem64p].limit <= (1ull << 32))) {
			return pcie_win_mem64p;
		}
	}
	return pcie_win_mem32;
}


static int pcie_winAlloc(pcie_ctx_t *ctx, pcie_win_t win, uint64_t size, uint64_t *addr)
{
	uint64_t align = (size < PCIE_BAR_MIN_ALIGN) ? PCIE_BAR_MIN_ALIGN : size;
	uint64_t base;

	/* BAR sizes are powers of two */
	if ((size == 0u) || ((size & (size - 1u)) != 0u)) {
		return -EINVAL;
	}

	base = PCIE_ALIGN_UP(ctx->win[win].cur, align);
	if ((base < ctx->win[win].cur) || (base + size < base) || (base + size > ctx->win[win].limit)) {
		return -ENOMEM;
	}

	ctx->win[win].cur = base + size;
	*addr = base;

	return 0;
}


/* ---- Common device setup ---- */

static void pcie_setMps(pcie_dev_t *d)
{
	uint16_t ctl;

	if (d->pcieCap == 0u) {
		return;
	}

	/*
	 * All devices on the fabric (RC included) have to use the same MPS, which
	 * should be the minimum supported by all of them. For now use 128 B for
	 * everyone and allow 4096 B read requests (encoding 5, 6 and 7 are reserved).
	 */
	ctl = pcie_cfgRead16(d, d->pcieCap + PCIE_EXP_DEVCTL);
	ctl |= PCIE_EXP_DEVCTL_URRE;
	ctl &= ~(PCIE_EXP_DEVCTL_PAYLOAD | PCIE_EXP_DEVCTL_READRQ);
	ctl |= PCIE_EXP_DEVCTL_READRQ_4096;
	pcie_cfgWrite16(d, d->pcieCap + PCIE_EXP_DEVCTL, ctl);

	pcie_log("pcie: %02x:%02x.%u devctl 0x%04x (wanted 0x%04x)\n", d->bus, d->dev, d->func,
			pcie_cfgRead16(d, d->pcieCap + PCIE_EXP_DEVCTL), ctl);
}


/* Make sure completion timeouts are reported by AER */
static void pcie_aerUnmaskCompTimeout(pcie_dev_t *d)
{
	uint16_t aer = pcie_findExtCap(d, PCIE_EXT_CAP_ID_AER);
	uint32_t mask;

	if (aer == 0u) {
		return;
	}

	mask = pcie_cfgRead32(d, aer + PCIE_AER_UNCOR_MASK);
	pcie_cfgWrite32(d, aer + PCIE_AER_UNCOR_MASK, mask & ~PCIE_AER_UNCOR_COMP_TIMEOUT);

	pcie_log("pcie: %02x:%02x.%u AER uncorrectable mask 0x%08x -> 0x%08x\n", d->bus, d->dev, d->func,
			mask, pcie_cfgRead32(d, aer + PCIE_AER_UNCOR_MASK));
}


static void pcie_enableDecode(pcie_dev_t *d)
{
	uint16_t cmd = pcie_cfgRead16(d, PCIE_CFG_COMMAND);

	cmd |= PCIE_CMD_IO | PCIE_CMD_MEM | PCIE_CMD_MASTER | PCIE_CMD_PARITY | PCIE_CMD_SERR;
	pcie_cfgWrite16(d, PCIE_CFG_COMMAND, cmd);
}


/* ---- Endpoint ---- */

void pcie_logBars(const pcie_dev_t *d)
{
	for (int i = 0; i < PCIE_MAX_BARS; i++) {
		const pcie_bar_t *b = &d->bar[i];
		if (b->size == 0u) {
			continue;
		}
		pcie_log("pcie: %02x:%02x.%u BAR%d %s%s%s 0x%016llx size 0x%llx -> %p\n",
				d->bus, d->dev, d->func, i,
				((b->flags & PCIE_BAR_IO) != 0u) ? "I/O" : "MEM",
				((b->flags & PCIE_BAR_MEM64) != 0u) ? " 64-bit" : "",
				((b->flags & PCIE_BAR_PREFETCH) != 0u) ? " pref" : "",
				(unsigned long long)b->phys, (unsigned long long)b->size, b->virt);
	}
}


static void pcie_allocBars(pcie_ctx_t *ctx, pcie_dev_t *d)
{
	const int count = (d->hdrType == PCIE_HDR_TYPE_NORMAL) ? 6 : 2;

	for (int i = 0; i < count; i++) {
		uint16_t off = PCIE_CFG_BAR0 + 4 * i;
		uint32_t flags = 0;
		uint64_t mask, size, addr;
		pcie_win_t win;
		bool is64;
		uint32_t lo;

		/* Size the BAR - decoding is disabled at this point */
		pcie_cfgWrite32(d, off, ~0u);
		lo = pcie_cfgRead32(d, off);
		if (lo == 0u) {
			/* Not implemented */
			continue;
		}

		is64 = ((lo & PCIE_BAR_SPACE_IO) == 0u) && ((lo & PCIE_BAR_MEM_TYPE_64) != 0u) && (i + 1 < count);

		if ((lo & PCIE_BAR_SPACE_IO) != 0u) {
			flags |= PCIE_BAR_IO;
			mask = lo & PCIE_BAR_IO_MASK;
			if ((mask & 0xffff0000u) == 0u) {
				/* 16-bit I/O decoder */
				mask |= 0xffff0000u;
			}
			mask |= ~0ull << 32;
			win = pcie_win_io;
		}
		else {
			if ((lo & PCIE_BAR_MEM_PREFETCH) != 0u) {
				flags |= PCIE_BAR_PREFETCH;
			}
			if (is64) {
				flags |= PCIE_BAR_MEM64;
				pcie_cfgWrite32(d, off + 4, ~0u);
				mask = ((uint64_t)pcie_cfgRead32(d, off + 4) << 32) | (lo & PCIE_BAR_MEM_MASK);
			}
			else {
				mask = (~0ull << 32) | (lo & PCIE_BAR_MEM_MASK);
			}
			win = pcie_winSelect(ctx, is64, (flags & PCIE_BAR_PREFETCH) != 0u);
		}

		size = ~mask + 1u;

		if (pcie_winAlloc(ctx, win, size, &addr) < 0) {
			pcie_log("pcie: %02x:%02x.%u failed to allocate 0x%llx bytes for BAR%d (window %d)\n",
					d->bus, d->dev, d->func, (unsigned long long)size, i, (int)win);
			pcie_cfgWrite32(d, off, 0u);
			if (is64) {
				pcie_cfgWrite32(d, off + 4, 0u);
				i++;
			}
			continue;
		}

		pcie_cfgWrite32(d, off, (uint32_t)addr);
		if (is64) {
			pcie_cfgWrite32(d, off + 4, (uint32_t)(addr >> 32));
		}

		d->bar[i].phys = addr;
		d->bar[i].size = size;
		d->bar[i].flags = flags;
		d->bar[i].virt = NULL;

		if ((flags & PCIE_BAR_IO) == 0u) {
			void *va = mmap(NULL, PCIE_ALIGN_UP(size, (uint64_t)_PAGE_SIZE), PROT_WRITE | PROT_READ,
					MAP_DEVICE | MAP_PHYSMEM | MAP_ANONYMOUS, -1, (off_t)addr);
			if (va == MAP_FAILED) {
				pcie_log("pcie: %02x:%02x.%u failed to map BAR%d 0x%llx:0x%llx\n",
						d->bus, d->dev, d->func, i, (unsigned long long)addr, (unsigned long long)size);
			}
			else {
				d->bar[i].virt = va;
			}
		}

		if (is64) {
			i++;
		}
	}
}


static void pcie_configEndpoint(pcie_ctx_t *ctx, pcie_dev_t *d)
{
	pcie_allocBars(ctx, d);
	pcie_setMps(d);
	pcie_enableDecode(d);
	pcie_logBars(d);
}


/* ---- Bridge ---- */

static void pcie_bridgeWindows(pcie_dev_t *d)
{
	const uint64_t memBase = d->ctx->rc->win[pcie_win_mem32].base;
	const uint64_t memLimit = d->ctx->rc->win[pcie_win_mem32].limit;
	const uint64_t prefBase = d->ctx->rc->win[pcie_win_mem64p].base;
	const uint64_t prefLimit = d->ctx->rc->win[pcie_win_mem64p].limit;

	/* I/O window is not supported (I/O BARs are deprecated) */

	/* Non-prefetchable 32-bit window */
	if (memLimit > memBase) {
		pcie_cfgWrite32(d, PCIE_CFG_MEM_BASE,
				((uint32_t)(memBase >> 16) & 0xfff0u) |
						((uint32_t)(memLimit - 1u) & 0xfff00000u));
	}
	else {
		/* base > limit - window disabled */
		pcie_cfgWrite32(d, PCIE_CFG_MEM_BASE, 0x0000fff0u);
	}

	/* Prefetchable 64-bit window (prefetchable and 64-bit BARs go there when it exists) */
	if (prefLimit > prefBase) {
		pcie_cfgWrite32(d, PCIE_CFG_PREF_MEM_BASE,
				((uint32_t)(prefBase >> 16) & 0xfff0u) |
						((uint32_t)(prefLimit - 1u) & 0xfff00000u));
		pcie_cfgWrite32(d, PCIE_CFG_PREF_BASE_UPPER, (uint32_t)(prefBase >> 32));
		pcie_cfgWrite32(d, PCIE_CFG_PREF_LIMIT_UPPER, (uint32_t)((prefLimit - 1u) >> 32));
	}
	else {
		/* base > limit - window disabled */
		pcie_cfgWrite32(d, PCIE_CFG_PREF_MEM_BASE, 0x0000fff0u);
		pcie_cfgWrite32(d, PCIE_CFG_PREF_BASE_UPPER, 0u);
		pcie_cfgWrite32(d, PCIE_CFG_PREF_LIMIT_UPPER, 0u);
	}
}


static int pcie_configBridge(pcie_ctx_t *ctx, pcie_dev_t *d, int depth)
{
	uint32_t busReg;
	uint8_t sec;
	int err;

	sec = pcie_cfgRead8(d, PCIE_CFG_SECONDARY_BUS);
	if (sec == 0u) {
		if (ctx->nextBus == 0u) {
			pcie_log("pcie: %02x:%02x.%u out of bus numbers\n", d->bus, d->dev, d->func);
			return -ENOSPC;
		}
		sec = ctx->nextBus++;

		/* Program primary/secondary, open subordinate until the subtree is scanned */
		busReg = pcie_cfgRead32(d, PCIE_CFG_PRIMARY_BUS) & 0xff000000u;
		busReg |= (0xffu << 16) | ((uint32_t)sec << 8) | d->bus;
		pcie_cfgWrite32(d, PCIE_CFG_PRIMARY_BUS, busReg);
	}
	else if (sec >= ctx->nextBus) {
		/* Preconfigured bridge - don't hand its bus number out again */
		ctx->nextBus = sec + 1u;
	}

	d->secBus = sec;
	pcie_log("pcie: %02x:%02x.%u bridge, secondary bus %u\n", d->bus, d->dev, d->func, sec);

	err = pcie_scanBus(ctx, d, sec, depth + 1);

	/* Subordinate = highest bus number found behind this bridge */
	d->subBus = (ctx->nextBus == 0u) ? 0xffu : (uint8_t)(ctx->nextBus - 1u);
	busReg = pcie_cfgRead32(d, PCIE_CFG_PRIMARY_BUS) & 0xff00ffffu;
	pcie_cfgWrite32(d, PCIE_CFG_PRIMARY_BUS, busReg | ((uint32_t)d->subBus << 16));

	/*
	 * TODO: every bridge forwards the whole window - fine for a linear topology,
	 * sibling downstream ports would need windows sized to their subtrees.
	 */
	pcie_bridgeWindows(d);

	if (d->pcieCap != 0u) {
		pcie_log("pcie: %02x:%02x.%u devctl2 0x%08x\n", d->bus, d->dev, d->func,
				pcie_cfgRead32(d, d->pcieCap + PCIE_EXP_DEVCTL2));
	}

	pcie_enableDecode(d);
	pcie_aerUnmaskCompTimeout(d);
	pcie_setMps(d);

	return err;
}


/* ---- Scanning ---- */

static void pcie_readIds(pcie_dev_t *d)
{
	d->vendor = pcie_cfgRead16(d, PCIE_CFG_VENDOR_ID);
	d->device = pcie_cfgRead16(d, PCIE_CFG_DEVICE_ID);
	d->classRev = pcie_cfgRead32(d, PCIE_CFG_CLASS_REV);
	d->hdrType = pcie_cfgRead8(d, PCIE_CFG_HEADER_TYPE) & PCIE_HDR_TYPE_MASK;

	if (d->hdrType == PCIE_HDR_TYPE_NORMAL) {
		d->subVendor = pcie_cfgRead16(d, PCIE_CFG_SUBSYS_VENDOR);
		d->subDevice = pcie_cfgRead16(d, PCIE_CFG_SUBSYS_ID);
	}

	d->pcieCap = pcie_findCap(d, PCIE_CAP_ID_EXP);
	d->msiCap = pcie_findCap(d, PCIE_CAP_ID_MSI);
}


static int pcie_scanFunc(pcie_ctx_t *ctx, pcie_dev_t *d, int depth)
{
	pcie_readIds(d);

	pcie_log("pcie: %02x:%02x.%u ven %04x dev %04x class %06x hdr 0x%02x\n",
			d->bus, d->dev, d->func, d->vendor, d->device, d->classRev >> 8, d->hdrType);

	/* Disable decoding while resources are being assigned */
	pcie_cfgWrite16(d, PCIE_CFG_COMMAND, 0u);

	if (d->hdrType == PCIE_HDR_TYPE_BRIDGE) {
		return pcie_configBridge(ctx, d, depth);
	}

	pcie_configEndpoint(ctx, d);

	return 0;
}


static int pcie_scanBus(pcie_ctx_t *ctx, pcie_dev_t *parent, uint8_t bus, int depth)
{
	/* Only the root port lives on bus 0 */
	const uint8_t devCount = (bus == 0u) ? 1u : 32u;
	pcie_dev_t **tail = &parent->child;

	while (*tail != NULL) {
		tail = &(*tail)->next;
	}

	for (uint8_t dev = 0; dev < devCount; dev++) {
		for (uint8_t fn = 0; fn < 8u; fn++) {
			pcie_dev_t *d;
			int err;

			if (pcie_ecamRead16(ctx->ecam, bus, dev, fn, PCIE_CFG_VENDOR_ID) == 0xffffu) {
				if (fn == 0u) {
					break; /* No device */
				}
				continue; /* Functions may be sparse */
			}

			d = calloc(1, sizeof(*d));
			if (d == NULL) {
				pcie_log("pcie: out of memory at %02x:%02x.%u (depth %d)\n", bus, dev, fn, depth);
				return -ENOMEM;
			}

			d->ctx = ctx;
			d->parent = (parent == &ctx->root) ? NULL : parent;
			d->bus = bus;
			d->dev = dev;
			d->func = fn;

			*tail = d;
			tail = &d->next;

			err = pcie_scanFunc(ctx, d, depth);
			if (err < 0) {
				return err;
			}

			if ((fn == 0u) && ((pcie_ecamRead8(ctx->ecam, bus, dev, 0, PCIE_CFG_HEADER_TYPE) & PCIE_HDR_MULTI_FUNC) == 0u)) {
				break;
			}
		}
	}

	return 0;
}


int pcie_enumerate(pcie_ctx_t *ctx)
{
	ctx->nextBus = 1;

	for (int i = 0; i < pcie_win_count; i++) {
		ctx->win[i].cur = ctx->rc->win[i].base;
		ctx->win[i].limit = ctx->rc->win[i].limit;
	}

	ctx->root.ctx = ctx;
	ctx->root.bus = 0xff;
	ctx->root.dev = 0xff;
	ctx->root.func = 0xff;
	ctx->root.hdrType = 0xff;
	ctx->root.secBus = 0;

	return pcie_scanBus(ctx, &ctx->root, 0, 0);
}


static void pcie_freeDev(pcie_dev_t *d)
{
	while (d != NULL) {
		pcie_dev_t *next = d->next;

		pcie_freeDev(d->child);

		for (int i = 0; i < PCIE_MAX_BARS; i++) {
			if (d->bar[i].virt != NULL) {
				(void)munmap(d->bar[i].virt, PCIE_ALIGN_UP(d->bar[i].size, (uint64_t)_PAGE_SIZE));
			}
		}
		free(d);

		d = next;
	}
}


void pcie_freeTree(pcie_ctx_t *ctx)
{
	pcie_freeDev(ctx->root.child);
	ctx->root.child = NULL;
}
