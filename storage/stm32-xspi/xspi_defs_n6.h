/*
 * Phoenix-RTOS
 *
 * STM32 XSPI hardware definitions for STM32N6 header file
 *
 * Copyright 2026 Phoenix Systems
 * Author: Jacek Maksymowicz
 *
 * This file is part of Phoenix-RTOS.
 *
 * %LICENSE%
 */


#ifndef _XSPI_DEFS_N6_H_
#define _XSPI_DEFS_N6_H_

#include "xspi_defs.h"

#include <phoenix/arch/armv8m/stm32/n6/stm32n6.h>

#define N_XSPI_CONTROLLERS 3

#define XSPI1_REG_SIZE (256 * 1024 * 1024)
#define XSPI2_REG_SIZE (256 * 1024 * 1024)
#define XSPI3_REG_SIZE (256 * 1024 * 1024)

#define XSPI1_BASE     ((void *)0x58025000)
#define XSPI1_REG_BASE ((void *)0x90000000)
#define XSPI2_BASE     ((void *)0x5802a000)
#define XSPI2_REG_BASE ((void *)0x70000000)
#define XSPI3_BASE     ((void *)0x5802d000)
#define XSPI3_REG_BASE ((void *)0x80000000)
#define XSPIM_BASE     ((void *)0x5802b400)

#define XSPI1_POS 0
#define XSPI2_POS (XSPI1_POS + XSPI1_STORAGE)
#define XSPI3_POS (XSPI2_POS + XSPI2_STORAGE)

#define N_XSPI_ACTIVE (XSPI1_STORAGE + XSPI2_STORAGE + XSPI3_STORAGE)

enum {
	ipclk_sel_hclk5 = 0x0,
	ipclk_sel_per_ck = 0x1,
	ipclk_sel_ic3_ck = 0x2,
	ipclk_sel_ic4_ck = 0x3,
};

static const unsigned int xspi_ctrlPos[N_XSPI_CONTROLLERS] = {
	(XSPI1_STORAGE != 0) ? XSPI1_POS : N_XSPI_ACTIVE,
	(XSPI2_STORAGE != 0) ? XSPI2_POS : N_XSPI_ACTIVE,
	(XSPI3_STORAGE != 0) ? XSPI3_POS : N_XSPI_ACTIVE,
};


static const xspi_ctrlParams_t xspi_ctrlParams[N_XSPI_CONTROLLERS] = {
#if XSPI1_STORAGE
	[XSPI1_POS] = {
		.start = XSPI1_REG_BASE,
		.size = XSPI1_REG_SIZE,
		.clksel = { .sel = pctl_ipclk_xspi1sel, .val = ipclk_sel_hclk5 },
		.divider_slow = 6,
		.divider = XSPI1_CLOCK_DIV,
		.dev = pctl_xspi1,
		.irq = xspi1_irq,
		.ctrl = XSPI1_BASE,
		.resetPin = { pctl_gpioo, 5 },
		.spiPort = XSPIM_PORT1,
		.chipSelect = XSPI_CHIPSELECT_NCS1,
		.isHyperbus = XSPI1_IS_HYPERBUS,
		.mceDev = pctl_mce1,
	},
#endif
#if XSPI2_STORAGE
	[XSPI2_POS] = {
		.start = XSPI2_REG_BASE,
		.size = XSPI2_REG_SIZE,
		.clksel = { .sel = pctl_ipclk_xspi2sel, .val = ipclk_sel_hclk5 },
		.divider_slow = 6,
		.divider = XSPI2_CLOCK_DIV,
		.dev = pctl_xspi2,
		.irq = xspi2_irq,
		.ctrl = XSPI2_BASE,
		.resetPin = { pctl_gpion, 12 },
		.spiPort = XSPIM_PORT2,
		.chipSelect = XSPI_CHIPSELECT_NCS1,
		.isHyperbus = XSPI2_IS_HYPERBUS,
		.mceDev = pctl_mce2,
	},
#endif
#if XSPI3_STORAGE
	[XSPI3_POS] = {
		.start = XSPI3_REG_BASE,
		.size = XSPI3_REG_SIZE,
		.clksel = { .sel = pctl_ipclk_xspi3sel, .val = ipclk_sel_hclk5 },
		.divider_slow = 6,
		.divider = XSPI3_CLOCK_DIV,
		.dev = pctl_xspi3,
		.irq = xspi3_irq,
		.ctrl = XSPI3_BASE,
		.resetPin = { -1, -1 },
		.spiPort = XSPIM_PORT2,
		.chipSelect = XSPI_CHIPSELECT_NCS1,
		.isHyperbus = XSPI3_IS_HYPERBUS,
		.mceDev = pctl_mce3,
	},
#endif
};

#endif /* _XSPI_DEFS_N6_H_ */
