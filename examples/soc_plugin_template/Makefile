# Standalone Cross-Platform Makefile for OC-RISC-V External SoC Plugins
# Zero link dependency on libocriscv!

CC ?= cc
PYTHON ?= python3
DTC ?= dtc

# Works out-of-the-box both standalone (./include) and in-tree (../../include)
ifneq ($(wildcard ./include/ocriscv_plugin.h),)
  OCRISCV_INC ?= ./include
else
  OCRISCV_INC ?= ../../include
endif

ifneq ($(wildcard ../../build/aerorv),)
  OCRISCV_CLI ?= ../../build/aerorv
else
  OCRISCV_CLI ?= ../../build/ocriscv-cli
endif

UNAME_S := $(shell uname -s 2>/dev/null || echo Unknown)
ifeq ($(OS),Windows_NT)
  SHARED_EXT := dll
  SHARED_FLAGS := -shared
else ifeq ($(UNAME_S),Darwin)
  SHARED_EXT := dylib
  SHARED_FLAGS := -dynamiclib -fPIC
else
  SHARED_EXT := so
  SHARED_FLAGS := -shared -fPIC
endif

CFLAGS ?= -std=c11 -O3 -Wall -Wextra
BUILD_DIR := build
PLUGIN_LIB := $(BUILD_DIR)/vendor_soc_plugin.$(SHARED_EXT)
SMOKE_BIN := $(BUILD_DIR)/guest_smoke.bin
DEMO_DTB := $(BUILD_DIR)/vendor-demo.dtb
EXPORT_DTB := $(BUILD_DIR)/exported-from-board.dtb

.PHONY: all test clean

all: $(PLUGIN_LIB)

$(BUILD_DIR):
	mkdir -p $(BUILD_DIR)

$(PLUGIN_LIB): src/vendor_soc_plugin.c $(OCRISCV_INC)/ocriscv_plugin.h | $(BUILD_DIR)
	$(CC) $(CFLAGS) $(SHARED_FLAGS) -I$(OCRISCV_INC) src/vendor_soc_plugin.c -o $@

$(SMOKE_BIN): tests/gen_guest_smoke.py | $(BUILD_DIR)
	$(PYTHON) tests/gen_guest_smoke.py $@

test: $(PLUGIN_LIB) $(SMOKE_BIN)
	@test -x "$(OCRISCV_CLI)" || { echo "Error: OCRISCV_CLI not found at $(OCRISCV_CLI) (pass OCRISCV_CLI=/path/to/ocriscv-cli)" >&2; exit 1; }
	@"$(OCRISCV_CLI)" --plugin "$(PLUGIN_LIB)" --list-cpus | grep -q "vendor-rv64-core"
	@"$(OCRISCV_CLI)" --plugin "$(PLUGIN_LIB)" -M boards/vendor-demo.board --dtb "$(EXPORT_DTB)"
	@out1=$$("$(OCRISCV_CLI)" --plugin "$(PLUGIN_LIB)" -M boards/vendor-demo.board --raw "$(SMOKE_BIN)"); \
	  test "$$out1" = "VENDOR_PLUGIN_TEMPLATE_OK" || { echo "Board test failed: $$out1" >&2; exit 1; }
	@if command -v "$(DTC)" >/dev/null 2>&1; then \
	  "$(DTC)" -q -I dts -O dtb -o "$(DEMO_DTB)" dts/vendor-demo.dts; \
	  out2=$$("$(OCRISCV_CLI)" --plugin "$(PLUGIN_LIB)" --board-dtb "$(DEMO_DTB)" --raw "$(SMOKE_BIN)"); \
	  test "$$out2" = "VENDOR_PLUGIN_TEMPLATE_OK" || { echo "DTB test failed: $$out2" >&2; exit 1; }; \
	fi
	@echo "SOC_PLUGIN_TEMPLATE_TEST_OK"

clean:
	rm -rf $(BUILD_DIR)
