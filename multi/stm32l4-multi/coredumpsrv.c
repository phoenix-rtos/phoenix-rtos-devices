/*
 * Phoenix-RTOS
 *
 * STM32L4 builtin coredump server (libcoredumpsrv)
 *
 * Copyright 2026 Phoenix Systems
 * Author: Jakub Klimek
 *
 * This file is part of Phoenix-RTOS.
 *
 * %LICENSE%
 */

#include "config.h"

#if BUILTIN_COREDUMPSRV

#include <sys/threads.h>

#include <coredumpsrv/coredump.h>
#include <coredumpsrv/ctrl.h>
#include <coredumpsrv/outputs/console.h>


#ifndef BUILTIN_COREDUMPSRV_FILE
#define BUILTIN_COREDUMPSRV_FILE 0
#endif


#if BUILTIN_COREDUMPSRV_FILE
#include <coredumpsrv/outputs/file.h>
#endif


#ifndef BUILTIN_COREDUMPSRV_RAM
#define BUILTIN_COREDUMPSRV_RAM 0
#endif


#if BUILTIN_COREDUMPSRV_RAM
#include <errno.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <coredumpsrv/outputs/ram.h>
#endif


#ifndef BUILTIN_COREDUMPSRV_CTRL
#define BUILTIN_COREDUMPSRV_CTRL 0
#endif


#ifndef COREDUMPSRV_PRIO
#define COREDUMPSRV_PRIO 30
#endif


#ifndef COREDUMPSRV_STACKSZ
#if BUILTIN_COREDUMPSRV_FILE
#define COREDUMPSRV_STACKSZ 1280
#else
#define COREDUMPSRV_STACKSZ 640
#endif
#endif


#ifndef COREDUMPSRV_CTRL_STACKSZ
#if BUILTIN_COREDUMPSRV_FILE
#define COREDUMPSRV_CTRL_STACKSZ 1280
#else
#define COREDUMPSRV_CTRL_STACKSZ 640
#endif
#endif

/* Dumps are kept on the root filesystem, possibly in RAM - limit their number */
#ifndef COREDUMPSRV_FILE_MAX
#define COREDUMPSRV_FILE_MAX 4
#endif


#if BUILTIN_COREDUMPSRV_RAM && !defined(COREDUMPSRV_RAM_MAP)
#error "COREDUMPSRV_RAM_MAP must be defined in board_config.h to use BUILTIN_COREDUMPSRV_RAM"
#endif


#ifndef COREDUMPSRV_RAM_RESEND
#define COREDUMPSRV_RAM_RESEND "CONSOLE"
#endif


#ifndef COREDUMPSRV_RAM_RESEND_DELAY_US
#define COREDUMPSRV_RAM_RESEND_DELAY_US (1000U * 1000U)
#endif


static char coredumpsrv_stack[COREDUMPSRV_STACKSZ] __attribute__((aligned(8)));
#if BUILTIN_COREDUMPSRV_CTRL
static char coredumpsrv_ctrlStack[COREDUMPSRV_CTRL_STACKSZ] __attribute__((aligned(8)));
#endif


#if BUILTIN_COREDUMPSRV_RAM
static int coredumpsrv_findRam(coredump_ram_opts_t *opts)
{
	meminfo_t info = { .page.mapsz = -1, .entry.mapsz = -1, .entry.kmapsz = -1 };
	mapinfo_t *maps;
	int i, cnt, ret = -ENOENT;

	/* Get only the number of maps */
	meminfo(&info);
	cnt = info.maps.mapsz;

	maps = calloc(cnt, sizeof(*maps));
	if (maps == NULL) {
		return -ENOMEM;
	}
	info.maps.map = maps;
	meminfo(&info);

	for (i = 0; i < cnt; i++) {
		if (strcmp(maps[i].name, COREDUMPSRV_RAM_MAP) == 0) {
			opts->mem = (void *)maps[i].vstart;
			opts->size = maps[i].vend - maps[i].vstart;
			ret = 0;
			break;
		}
	}
	free(maps);

	return ret;
}


static int coredumpsrv_registerRam(void)
{
	coredump_ram_opts_t opts = {
		.resendTo = COREDUMPSRV_RAM_RESEND,
		.resendDelayUs = COREDUMPSRV_RAM_RESEND_DELAY_US,
	};
	int ret = coredumpsrv_findRam(&opts);

	if (ret == 0) {
		ret = coredump_registerRamOutput(&opts, NULL);
	}
	return ret;
}
#endif


static int coredumpsrv_init(void)
{
	int ret = coredump_init(NULL, &coredump_rleCodec);

	if (ret == 0) {
		ret = coredump_registerConsoleOutput(NULL, NULL);
	}
#if BUILTIN_COREDUMPSRV_FILE
	if (ret == 0) {
		coredump_file_opts_t opts = coredump_defaultFileOpts;

		opts.maxFiles = COREDUMPSRV_FILE_MAX;
		ret = coredump_registerFileOutput(&opts, NULL);
	}
#endif
#if BUILTIN_COREDUMPSRV_RAM
	if (ret == 0) {
		int err = coredumpsrv_registerRam();
		if (err < 0) {
			coredump_printErr("RAM", err);
		}
	}
#endif
#if BUILTIN_COREDUMPSRV_CTRL
	if (ret == 0) {
		ret = coredump_ctrlStart(COREDUMPSRV_PRIO, coredumpsrv_ctrlStack, sizeof(coredumpsrv_ctrlStack));
	}
#endif
	return ret;
}


static void coredumpsrv_thr(void *arg)
{
	(void)arg;

	coredump_printErr("stopped", coredump_serverthr());
	endthread();
}


int coredumpsrv_start(void)
{
	int ret = coredumpsrv_init();

	if (ret == 0) {
		ret = beginthread(coredumpsrv_thr, COREDUMPSRV_PRIO, coredumpsrv_stack, sizeof(coredumpsrv_stack), NULL);
	}
	if (ret < 0) {
		coredump_printErr("not started", ret);
	}
	return ret;
}

#endif
