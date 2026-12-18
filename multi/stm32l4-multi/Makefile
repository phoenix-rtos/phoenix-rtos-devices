#
# Makefile for Phoenix-RTOS stm32-multi
#
# Copyright 2018, 2020 Phoenix Systems
#

LOCAL_PATH := $(call my-dir)

STM32L4_MULTI_DUMMYFS_MSGTHR_STACKSZ ?= 4096

LOCAL_CFLAGS += -DDUMMYFS_MSGTHR_STACKSZ=$(STM32L4_MULTI_DUMMYFS_MSGTHR_STACKSZ)
NAME := stm32l4-multi

LOCAL_SRCS = exti.c fs.c gpio.c i2c.c posixsrv.c rng.c rtc.c spi.c stm32l4-multi.c tty.c uart.c coredumpsrv.c
DEP_LIBS := libstm32l4-multi libtty libklog i2c-common
ifeq ($(TARGET_SUBFAMILY),stm32l4x6)
  LOCAL_CFLAGS += -DMULTIDRV_STACKSZ=640
  LOCAL_SRCS += adc_l4.c flash.c
else ifeq ($(TARGET_SUBFAMILY),stm32n6)
  LOCAL_CFLAGS += -DMULTIDRV_STACKSZ=2048
  LOCAL_SRCS += adc_n6.c pwm_n6.c ext_flash_xspi.c
  DEP_LIBS += libstm32-xpdma libstm32-xspi
else ifeq ($(TARGET_SUBFAMILY),stm32u3)
  LOCAL_CFLAGS += -DMULTIDRV_STACKSZ=2048
  LOCAL_SRCS += adc_n6.c
  DEP_LIBS += libstm32-xpdma
endif

LOCAL_HEADERS := stm32l4-multi.h
LIBS := libdummyfs libklog libposixsrv

ifeq ($(COREDUMP_SUPPORT),y)
	LIBS += libcoredumpsrv
else
	LOCAL_CFLAGS += -DBUILTIN_COREDUMPSRV=0
endif

include $(binary.mk)
