/*
 * Phoenix-RTOS
 *
 * Phoenix-RTOS klog driver
 *
 * Copyright 2021 Phoenix Systems
 * Author: Maciej Purski
 *
 * This file is part of Phoenix-RTOS.
 *
 * %LICENSE%
 */

#include <errno.h>
#include <fcntl.h>
#include <paths.h>
#include <stdint.h>
#include <string.h>
#include <sys/msg.h>
#include <sys/threads.h>
#include <sys/types.h>
#include <unistd.h>
#include <poll.h>
#include <sys/file.h>

#include <posix/utils.h>

#include "libklog.h"

#define ERROR_MSG "libklog: Fatal error, exiting\n"

static struct {
	char __attribute__((aligned(8))) stack[2048];
	int klogFd;
	libklog_write_t ttywrite;
	volatile int enabled;
	handle_t cond;
	handle_t lock;
	oid_t ctrl;
} libklog_common;


extern int sys_open(const char *filename, int oflag, ...);


static int openKlog(void) {
	int fd = open(_PATH_KLOG, O_RDONLY);
	if (fd >= 0) {
		return fd;
	}

	/* On some architectures devFS might not be bound
	 * to /dev directory yet, which makes /dev/kmsg path not resolvable.
	 * To make devfs/kmsg resolvable, we need to register it first.
	 */
	char buf[sizeof(_PATH_KLOG) + sizeof("devfs")];
	strcpy(buf, "devfs");
	char *name = strrchr(_PATH_KLOG, '/');
	if (name == NULL) {
		return -1;
	}
	strcat(buf, name);

	oid_t dev = {.id = 0, .port = 0 };
	if (portRegister(0, buf, &dev) != 0) {
		return -1;
	}

	/* open() treats paths not starting with '/' slash as local */
	return sys_open(buf, O_RDONLY, 0);
}


static void pumpthr(void *arg)
{
	struct __errno_t errnoStorage;
	_errno_new(&errnoStorage);
	while (1) {
		char buf[256];
		int ret = read(libklog_common.klogFd, buf, sizeof(buf));
		if (ret <= 0) {
			if ((ret == 0) || (errno == EINTR) || (errno == EPIPE)) {
				continue;
			}
			else {
				libklog_common.ttywrite(ERROR_MSG, sizeof(ERROR_MSG));
				break;
			}
		}

		/* Just stop here while dmesg on the console is disabled */
		if (libklog_common.enabled == 0) {
			mutexLock(libklog_common.lock);
			while (libklog_common.enabled == 0) {
				condWait(libklog_common.cond, libklog_common.lock, 0);
			}
			mutexUnlock(libklog_common.lock);
		}

		libklog_common.ttywrite(buf, ret);
	}

	close(libklog_common.klogFd);
	libklog_common.klogFd = -1;
	_errno_remove(&errnoStorage);
	endthread();
}


int libklog_ctrlHandle(uint32_t port, msg_t *msg, msg_rid_t rid)
{
	int handled = 0;

	if (port != libklog_common.ctrl.port) {
		/* Failsafe - oid not registered */
		return -1;
	}

	switch (msg->type) {
		case mtOpen:
		case mtClose:
			if (msg->oid.id == libklog_common.ctrl.id) {
				msg->o.err = 0;
				handled = 1;
			}
			break;

		case mtRead:
			if (msg->oid.id == libklog_common.ctrl.id) {
				if ((msg->o.size != 0) && (msg->o.data != NULL)) {
					strncpy(msg->o.data, (libklog_common.enabled != 0) ? "1" : "0", msg->o.size);
					msg->o.err = (msg->o.size > 1) ? 2 : 1;
				}
				else {
					msg->o.err = -EINVAL;
				}
				handled = 1;
			}
			break;

		case mtWrite:
			if (msg->oid.id == libklog_common.ctrl.id) {
				if ((msg->i.size != 0) && (msg->i.data != NULL)) {
					switch (((const char *)msg->i.data)[0]) {
						case '0':
							libklog_common.enabled = 0;
							break;

						case '1':
							libklog_common.enabled = 1;
							condSignal(libklog_common.cond);
							break;

						default:
							break;
					}
					msg->o.err = msg->i.size;
				}
				else {
					msg->o.err = -EINVAL;
				}
				handled = 1;
			}
			break;

		case mtGetAttr:
			if (msg->oid.id == libklog_common.ctrl.id) {
				if (msg->i.attr.type == atPollStatus) {
					msg->o.attr.val = POLLIN | POLLRDNORM | POLLOUT | POLLWRNORM;
					msg->o.err = 0;
				}
				else {
					msg->o.err = -EINVAL;
				}
				handled = 1;
			}
			break;

		default:
			break;
	}

	if (handled != 0) {
		msgRespond(port, msg, rid);
	}

	return (handled != 0) ? 0 : -1;
}


int libklog_ctrlRegister(oid_t *oid)
{
	int err = create_dev(oid, "kmsgctrl");
	if (err >= 0) {
		libklog_common.ctrl = *oid;
	}
	return err;
}


int libklog_init(libklog_write_t clbk)
{
	oid_t dev;
	int err;

	libklog_common.ttywrite = clbk;
	libklog_common.enabled = 1;

	err = mutexCreate(&libklog_common.lock);
	if (err < 0) {
		return err;
	}

	err = condCreate(&libklog_common.cond);
	if (err < 0) {
		resourceDestroy(libklog_common.lock);
		return err;
	}

	/* kmsg device is handled inside kernel */
	dev.port = 0;
	dev.id = 0;
	err = create_dev(&dev, _PATH_KLOG);
	if (err < 0) {
		resourceDestroy(libklog_common.lock);
		resourceDestroy(libklog_common.cond);
		return err;
	}

	libklog_common.klogFd = openKlog();
	if (libklog_common.klogFd < 0) {
		resourceDestroy(libklog_common.lock);
		resourceDestroy(libklog_common.cond);
		return -EIO;
	}

	/* Pump klog messages from kernel buffer to tty driver */
	if (beginthread(pumpthr, 4, libklog_common.stack, sizeof(libklog_common.stack), NULL) != 0) {
		resourceDestroy(libklog_common.lock);
		resourceDestroy(libklog_common.cond);
		close(libklog_common.klogFd);
		return -ENOMEM;
	}

	return 0;
}
