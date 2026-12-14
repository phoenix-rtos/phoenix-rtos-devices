#
# Makefile for Phoenix-RTOS libklog
#
# Copyright 2021 Phoenix Systems
#

LIBKLOG_THREAD_STACK_SIZE ?= 2048

LOCAL_CFLAGS += -DLIBKLOG_THREAD_STACK_SIZE=$(LIBKLOG_THREAD_STACK_SIZE)

NAME := libklog
LOCAL_SRCS := libklog.c
LOCAL_HEADERS := libklog.h

include $(static-lib.mk)
