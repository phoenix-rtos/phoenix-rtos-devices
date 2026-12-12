#
# Makefile for Phoenix-RTOS PCI Express core and root complex drivers
#
# Copyright 2025-2026 Phoenix Systems
#

LOCAL_PATH := $(call my-dir)

NAME := pcie-core
LOCAL_SRCS := pcie_core.c pcie_enum.c pcie_irq.c
# Root complex drivers referenced by target/$(TARGET_FAMILY)/pcie_rctable.c
LOCAL_SRCS += xilinx/pcie_xilinx.c xilinx/pcie_link.c
LOCAL_SRCS += target/$(TARGET_FAMILY)/pcie_rctable.c
LOCAL_CFLAGS := -Wno-error -I$(LOCAL_PATH) -I$(LOCAL_PATH)target/$(TARGET_FAMILY)
include $(static-lib.mk)

NAME := pcie
LOCAL_SRCS := pcie.c
LOCAL_HEADERS_DIR := nothing # Installed by pcie-core
LOCAL_CFLAGS := -Wno-error -I$(LOCAL_PATH)include
DEP_LIBS := pcie-core
LIBS := liblog
include $(binary.mk)
