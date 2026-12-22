# SPDX-FileCopyrightText: 2026 ETH Zurich and University of Bologna
# SPDX-License-Identifier: Apache-2.0

GVSOC_ROOT ?= ../../../..
GVSOC_CORE ?= $(GVSOC_ROOT)/core
TARGET = test
CASE ?= read_any
TARGET := $(TARGET):case=$(CASE)
runner_args = --asserts-mode
include $(GVSOC_CORE)/tests/common.mk
