#
# Makefile for Phoenix-RTOS stm32-multi
#
# Copyright 2018, 2020 Phoenix Systems
#

LOCAL_PATH := $(call my-dir)

STM32L4_MULTI_DUMMYFS_MSGTHR_STACKSZ ?= 4096

LOCAL_CFLAGS += -DDUMMYFS_MSGTHR_STACKSZ=$(STM32L4_MULTI_DUMMYFS_MSGTHR_STACKSZ)
NAME := stm32l4-multi
SRCS := $(wildcard $(LOCAL_PATH)*.c)
LOCAL_HEADERS := stm32l4-multi.h
DEP_LIBS := libstm32l4-multi libtty libklog
LIBS := libdummyfs libklog libposixsrv

include $(binary.mk)
