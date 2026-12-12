#
# Makefile for Phoenix-RTOS ftmctrl-flash driver
#
# Copyright 2023-2025 Phoenix Systems
#

NAME := flashdrv
LOCAL_SRCS := common.c flashsrv.c cacheManage.c
LIBS := libstorage libmtd libptable libcache
ifneq ($(filter $(TARGET_SUBFAMILY), grfpga gr712rc gr740 gr765),)
	DEP_LIBS := libftmctrl libspimctrl libcfiflash libsfdpflash
	LOCAL_CFLAGS += -DFLASHSRV_ENABLE_JFFS2=1
	LIBS += libjffs2
else ifneq ($(filter $(TARGET_SUBFAMILY), stm32n6),)
# Set stack size - on ARMv8-M targets the default stack size given by the kernel may be too small
# when filesystem support is added
	FLASHSRV_STORAGE_STACK_SIZE := 4096
	LOCAL_LDFLAGS += -z stack-size=$(FLASHSRV_STORAGE_STACK_SIZE) -z noexecstack
	LOCAL_CFLAGS += -DFLASHSRV_STORAGE_STACK_SIZE=$(FLASHSRV_STORAGE_STACK_SIZE)
	DEP_LIBS := libstm32_extflash libstm32-xspi libstm32-xpdma
	LOCAL_CFLAGS += -DFLASHSRV_ENABLE_LITTLEFS=1
	LIBS += liblfs
endif

include $(binary.mk)



