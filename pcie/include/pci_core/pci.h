/*
 * Phoenix-RTOS
 *
 * PCI Express core - public API
 *
 * Copyright 2025-2026 Phoenix Systems
 * Author: Mikolaj Matalowski
 *
 * %LICENSE%
 */

#ifndef PHOENIX_PCIE_H
#define PHOENIX_PCIE_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include <sys/rb.h>

#ifdef __cplusplus
extern "C" {
#endif


/*
 * NOTE: everything exported by this header uses the pcie_ / PCIE_ prefix so
 * it can be included together with Linux compatibility headers (pci_* / PCI_*).
 */

#define PCIE_MAX_BARS 6
#define PCIE_ANY_ID   0xffffu

/* pcie_bar_t.flags */
#define PCIE_BAR_IO       (1u << 0)
#define PCIE_BAR_MEM64    (1u << 1)
#define PCIE_BAR_PREFETCH (1u << 2)

/* Linux-style devfn encoding */
#define PCIE_DEVFN(d, f) ((((unsigned int)(d) & 0x1fu) << 3) | ((unsigned int)(f) & 0x07u))


typedef struct _pcie_ctx_t pcie_ctx_t;
typedef struct _pcie_dev_t pcie_dev_t;


/* MSI handler, called from the PCIe irq thread (not from ISR context) */
typedef void (*pcie_irqHandler_t)(pcie_dev_t *dev, unsigned int vector, void *arg);


typedef struct {
	uint64_t phys;  /* Address on PCIe == CPU physical address (identity window) */
	void *virt;     /* mmap'ed address, NULL if not mapped */
	uint64_t size;  /* 0 if BAR not implemented */
	uint32_t flags; /* PCIE_BAR_* */
} pcie_bar_t;


struct _pcie_dev_t {
	pcie_ctx_t *ctx;

	/* Topology */
	pcie_dev_t *parent; /* Upstream bridge, NULL for devices on bus 0 */
	pcie_dev_t *child;  /* First device behind this bridge, NULL for endpoints */
	pcie_dev_t *next;   /* Next sibling on the same bus */

	/* ECAM (BDF) addressing */
	uint8_t bus;
	uint8_t dev;
	uint8_t func;
	uint8_t hdrType; /* Header layout, without multi-function bit */

	/* Bridges only */
	uint8_t secBus;
	uint8_t subBus;

	/* Identification */
	uint16_t vendor;
	uint16_t device;
	uint16_t subVendor; /* Type 0 header only */
	uint16_t subDevice; /* Type 0 header only */
	uint32_t classRev;  /* class code << 8 | revision */

	/* Cached capability offsets, 0 if absent */
	uint8_t pcieCap;
	uint8_t msiCap;

	pcie_bar_t bar[PCIE_MAX_BARS];

	struct {
		bool enabled;
		uint32_t base; /* First payload of the block, aligned to nvec */
		uint32_t nvec; /* Number of vectors, power of 2 */
		rbnode_t node;
		pcie_irqHandler_t handler;
		void *arg;
	} msi;

	void *priv; /* Owner of the device, e.g. Linux struct pci_dev */
};


/*
 * Bring up every root complex configured for the target: link, enumeration, BARs
 * and irq handling. Root complexes that fail are skipped. On success *ctx is the
 * first initialized one, use pcie_nextCtx() to get the others.
 */
int pcie_init(pcie_ctx_t **ctx);


/* Next initialized root complex, NULL if none */
pcie_ctx_t *pcie_nextCtx(pcie_ctx_t *ctx);


/* Stop irq handling and release ctx and all root complexes after it */
void pcie_done(pcie_ctx_t *ctx);


/* Pseudo-node whose children are devices on bus 0 */
pcie_dev_t *pcie_rootDev(pcie_ctx_t *ctx);


/* Depth-first iteration over all enumerated devices; pass NULL to get the first one */
pcie_dev_t *pcie_nextDev(pcie_ctx_t *ctx, pcie_dev_t *prev);


/* Find next device after `from` (NULL - from the start) matching vendor/device, PCIE_ANY_ID matches anything */
pcie_dev_t *pcie_findDev(pcie_ctx_t *ctx, uint16_t vendor, uint16_t device, pcie_dev_t *from);


/* Walk bridge in post-oreder and apply callback on each step */
int pcie_walkBridge(pcie_ctx_t *ctx, pcie_dev_t *root, int (*cb)(pcie_dev_t *, void *), void *arg);


/* Log topology and BARs */
void pcie_printTree(pcie_ctx_t *ctx);


static inline bool pcie_isBridge(const pcie_dev_t *d)
{
	return d->hdrType == 1;
}


/* Configuration space access (offsets 0x000 - 0xfff) */
uint8_t pcie_cfgRead8(const pcie_dev_t *d, uint16_t off);
uint16_t pcie_cfgRead16(const pcie_dev_t *d, uint16_t off);
uint32_t pcie_cfgRead32(const pcie_dev_t *d, uint16_t off);
void pcie_cfgWrite8(const pcie_dev_t *d, uint16_t off, uint8_t val);
void pcie_cfgWrite16(const pcie_dev_t *d, uint16_t off, uint16_t val);
void pcie_cfgWrite32(const pcie_dev_t *d, uint16_t off, uint32_t val);


/* Offset of standard capability with given ID, 0 if absent */
uint8_t pcie_findCap(const pcie_dev_t *d, uint8_t id);


/* Offset of extended capability (config space >= 0x100) with given ID, 0 if absent */
uint16_t pcie_findExtCap(const pcie_dev_t *d, uint16_t id);


/*
 * Enable MSI for the device and register handler. Up to nvec vectors are allocated
 * (clamped to what the device supports, rounded down to a power of 2), the handler
 * receives vector number 0..n-1. Returns number of allocated vectors or negative errno.
 */
int pcie_msiEnable(pcie_dev_t *d, unsigned int nvec, pcie_irqHandler_t handler, void *arg);

/*
 * Under lock remove the callback and disable MSI interrupt generation for the device.
 * We do not free/release the underlying MSI payload allocated for this device. We perform
 * strictly increasing allocation of payloads.
 * On return the handler is not running. Must not be called from the handler.
 */
int pcie_msiDisable(pcie_dev_t *d);


/* Wait until the device's MSI handler is not running. Returns -EDEADLK from the irq thread. */
int pcie_msiSynchronize(pcie_dev_t *d);


#ifdef __cplusplus
}
#endif

#endif
