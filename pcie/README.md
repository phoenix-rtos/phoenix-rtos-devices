# Description
This library delivers basic functionality of the PCIe fabric used by device drivers. PCIe device drivers may require complex interrupt handling with low latency, so the library is linked statically into the process (or library) acting as the device driver. It provides:
1. Root complex and link bring-up.
2. Enumeration of the PCIe fabric (bridges, multi-function devices).
3. Allocation and mapping of BARs for each endpoint.
4. Configuration space and capability access.
5. A thread for interrupt handling (MSI; INTx is received but not dispatched, MSI-X not supported).

All exported names use the `pcie_` / `PCIE_` prefix, so the public header can be included together with Linux compatibility headers (`pci_*` / `PCI_*`).

# Layout
| File | Content |
|---|---|
| `include/pci_core/pci.h` | Public API |
| `include/pci_core/pcie_regs.h` | Configuration space and capability definitions |
| `pcie_rc.h` | Root complex driver interface (`pcie_rcOps_t`, `pcie_rc_t`) and the RC table |
| `pcie_priv.h` | Context structure and internal prototypes |
| `pcie_ecam.h` | Inline register / ECAM accessors (ISR safe) |
| `pcie_core.c` | Init/teardown over the RC table, config space access, capabilities, lookup |
| `pcie_enum.c` | Enumeration, bridge setup, BAR allocation |
| `pcie_irq.c` | MSI allocation, irq thread, dispatching |
| `xilinx/` | Xilinx AXI PCIe (PCIe 3.0 AXI bridge) root complex driver: reset, setup, link status, ISR |
| `target/<family>/pcie_io.h` | Target specific MMIO accessors and barriers |
| `target/<family>/pcie_rctable.c` | Root complexes present on the target (driver, addresses, irq, BAR/MSI windows) |
| `pcie.c` | `pcie` smoke test binary - enumerates and prints the fabric |

# Root complexes
`pcie_init()` walks `pcie_rcTable[]` and brings up every root complex in it, a failing one is logged and skipped. Each initialized root complex gets its own context, the next one is returned by `pcie_nextCtx()`.

To add a controller:
1. Implement `pcie_rcOps_t` (see `pcie_rc.h` and `xilinx/pcie_xilinx.c`). The ISR puts endpoint interrupts into the context irq queue and ORs driver-defined bits into `ctrlEvents`, which are handed to `irqService` in the irq thread.
2. Add an entry to `target/<family>/pcie_rctable.c` and the driver sources to the `Makefile`.

# Using the library
```c
#include <pci_core/pci.h>

pcie_ctx_t *ctx;
if (pcie_init(&ctx) < 0) {
	/* link down or out of resources */
}

pcie_dev_t *dev = pcie_findDev(ctx, 0x1f9d, PCIE_ANY_ID, NULL);
/* dev->bus/dev/func, dev->bar[i].phys/virt/size/flags, dev->vendor/device ... */

uint16_t cmd = pcie_cfgRead16(dev, 0x04);
uint8_t msi = pcie_findCap(dev, 0x05);
```

`pcie_nextDev()` iterates over all devices depth-first. `dev->priv` is free for the owner (e.g. a Linux compatibility `struct pci_dev`).

# Interrupts
## Legacy
Currently there is no mechanism of finding which device signalled an interrupt in legacy mode. This would require:
1. Finding which interrupt line was asserted.
2. Getting all devices that have this interrupt line assigned.
3. Running interrupt handler for each device.

## MSI
Call `pcie_msiEnable(dev, handler, arg)`. The handler runs in the PCIe irq thread context (not in the ISR). Only a single vector per device is supported for now.

# Notes
1. This driver depends on `liblog` from `phoenix-rtos-corelibs`. Logs are written to `pcie_root.log`.
2. Many PCIe features are not implemented, but `pcie_findCap` / `pcie_findExtCap` and the config space accessors give access to everything else.
3. Every bridge forwards the whole memory windows - correct for a linear topology only.
4. Window addresses are PCIe addresses equal to CPU addresses (no translation offset). A memory BAR goes to the 64-bit prefetchable window if it is 64-bit and the window exists, else (prefetchable) to the 32-bit prefetchable window or a 64-bit prefetchable window below 4 GiB, else to the 32-bit window, so a target with a single 32-bit window assigns every memory BAR.
