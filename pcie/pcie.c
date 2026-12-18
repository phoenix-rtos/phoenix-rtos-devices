/*
 * Phoenix-RTOS
 *
 * ZynqMP PCI Express driver - enumeration smoke test
 *
 * Copyright 2025-2026 Phoenix Systems
 * Author: Mikolaj Matalowski
 *
 * %LICENSE%
 */

#include <stdio.h>

#include <pci_core/pci.h>


static void printDev(const pcie_dev_t *d)
{
	int depth = 0;

	for (const pcie_dev_t *p = d->parent; p != NULL; p = p->parent) {
		depth++;
	}

	printf("%*s%02x:%02x.%u [%04x:%04x] class %06x%s\n", depth * 2, "",
			d->bus, d->dev, d->func, d->vendor, d->device, (unsigned int)(d->classRev >> 8),
			pcie_isBridge(d) ? " (bridge)" : "");

	for (int i = 0; i < PCIE_MAX_BARS; i++) {
		const pcie_bar_t *b = &d->bar[i];
		if (b->size == 0u) {
			continue;
		}
		printf("%*s  BAR%d %s 0x%016llx size 0x%llx virt %p\n", depth * 2, "", i,
				((b->flags & PCIE_BAR_IO) != 0u) ? "I/O" : "MEM",
				(unsigned long long)b->phys, (unsigned long long)b->size, b->virt);
	}
}


int main(int argc, char **argv)
{
	pcie_ctx_t *ctx;
	int err;

	(void)argc;
	(void)argv;

	err = pcie_init(&ctx);
	if (err < 0) {
		fprintf(stderr, "pcie: init failed: %d\n", err);
		return 1;
	}

	for (pcie_dev_t *d = pcie_nextDev(ctx, NULL); d != NULL; d = pcie_nextDev(ctx, d)) {
		printDev(d);
	}
	pcie_printTree(ctx);

	pcie_done(ctx);

	return 0;
}
