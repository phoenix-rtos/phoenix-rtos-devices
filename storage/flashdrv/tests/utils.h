/*
 * Phoenix-RTOS
 *
 * GR765 test utilities
 *
 * Copyright 2020-2026 Phoenix Systems
 * Author: Hubert Buczynski, Lukasz Leczkowski, Amelia Waszkowska
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#ifndef _GR716_FLASH_TEST_UTILS_H_
#define _GR716_FLASH_TEST_UTILS_H_

#include <stdio.h>

static int testCounter = 1;
static int categoryCounter = 0;

#define TEST_CATEGORY(category) \
	do { \
		printf("\n\n##        %d. %s :", ++categoryCounter, category); \
		testCounter = 1; \
	} while (0)


#define TEST_CASE(test) \
	do { \
		printf("\nTEST CASE %d.%d: %-20s\t", categoryCounter, testCounter++, #test); \
		if ((test) == 0) { \
			printf("-- PASSED"); \
		} \
		else { \
			printf("-- FAILED"); \
		} \
		printf("\n"); \
		fflush(stdout); \
	} while (0)


#endif
