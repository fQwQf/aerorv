# Standalone Cross-Platform Makefile for AeroVM External SoC Plugins
# Zero link dependency on libaerovm!

CC ?= cc
PYTHON ?= python3
DTC ?= dtc

# Works out-of-the-box both standalone (./include) and in-tree (../../include)
ifneq ($(wildcard ./include/aerovm_plugin.h),)
  AEROVM_INC ?= ./include
else
  AEROVM_INC ?= ../../include
endif

ifneq ($(wildcard ../../build/aerovm),)
  AEROVM_CLI ?= ../../build/aerovm
else
  AEROVM_CLI ?= ../../build/aerovm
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

$(PLUGIN_LIB): src/vendor_soc_plugin.c $(AEROVM_INC)/aerovm_plugin.h | $(BUILD_DIR)
	$(CC) $(CFLAGS) $(SHARED_FLAGS) -I$(AEROVM_INC) src/vendor_soc_plugin.c -o $@

$(SMOKE_BIN): tests/gen_guest_smoke.py | $(BUILD_DIR)
	$(PYTHON) tests/gen_guest_smoke.py $@

test: $(PLUGIN_LIB) $(SMOKE_BIN)
	@test -x "$(AEROVM_CLI)" || { echo "Error: AEROVM_CLI not found at $(AEROVM_CLI) (pass AEROVM_CLI=/path/to/aerovm)" >&2; exit 1; }
	@"$(AEROVM_CLI)" --plugin "$(PLUGIN_LIB)" --list-cpus | grep -q "vendor-rv64-core"
	@"$(AEROVM_CLI)" --plugin "$(PLUGIN_LIB)" -M boards/vendor-demo.board --dtb "$(EXPORT_DTB)"
	@out1=$$("$(AEROVM_CLI)" --plugin "$(PLUGIN_LIB)" -M boards/vendor-demo.board --raw "$(SMOKE_BIN)"); \
	  test "$$out1" = "VENDOR_PLUGIN_TEMPLATE_OK" || { echo "Board test failed: $$out1" >&2; exit 1; }
	@if command -v "$(DTC)" >/dev/null 2>&1; then \
	  "$(DTC)" -q -I dts -O dtb -o "$(DEMO_DTB)" dts/vendor-demo.dts; \
	  out2=$$("$(AEROVM_CLI)" --plugin "$(PLUGIN_LIB)" --board-dtb "$(DEMO_DTB)" --raw "$(SMOKE_BIN)"); \
	  test "$$out2" = "VENDOR_PLUGIN_TEMPLATE_OK" || { echo "DTB test failed: $$out2" >&2; exit 1; }; \
	fi
	@echo "SOC_PLUGIN_TEMPLATE_TEST_OK"

clean:
	rm -rf $(BUILD_DIR)
