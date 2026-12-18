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

#include <coredumpsrv/coredump.h>
#include <coredumpsrv/ctrl.h>
#include <coredumpsrv/outputs/console.h>
#include <coredumpsrv/outputs/file.h>
#include <sys/threads.h>

#ifndef COREDUMPSRV_PRIO
#define COREDUMPSRV_PRIO 30
#endif


#ifndef COREDUMPSRV_STACKSZ
#define COREDUMPSRV_STACKSZ 1536
#endif

/* Dumps are kept on the root filesystem, possibly in RAM - limit their number */
#ifndef COREDUMPSRV_FILE_MAX
#define COREDUMPSRV_FILE_MAX 4
#endif


static struct {
	char stack[COREDUMPSRV_STACKSZ] __attribute__((aligned(8)));
} coredumpsrv_common;


static void coredumpsrv_thr(void *arg)
{
	coredump_file_opts_t fileOpts = coredump_defaultFileOpts;

	(void)arg;

	fileOpts.maxFiles = COREDUMPSRV_FILE_MAX;

	if ((coredump_init(NULL) == 0) && (coredump_registerConsoleOutput(NULL, NULL) == 0) &&
			(coredump_registerFileOutput(&fileOpts, NULL) == 0)) {
#if BUILTIN_COREDUMPSRV_CTRL
		if (coredump_ctrlStart() == 0) {
			coredump_serverthr();
			coredump_ctrlStop();
		}
#else
		coredump_serverthr();
#endif
	}
	endthread();
}


int coredumpsrv_start(void)
{
	return beginthread(coredumpsrv_thr, COREDUMPSRV_PRIO, coredumpsrv_common.stack, sizeof(coredumpsrv_common.stack), NULL);
}

#endif
