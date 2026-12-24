# AeroVM — Featherweight Multi-Architecture Pure-C11 JIT VMM (RISC-V & LoongArch64)
#
# Targets (zero third-party compile-time dependencies):
#   make / make all     -> build/aerovm & build/libaerovm.{a,so} (-O3, full device & GUI/VNC/GDB suite)
#   make full-size      -> build/aerovm-full-os (-Os --gc-sections, full QEMU-parity suite)
#   make minimal        -> build/aerovm-minimal (-O3 -DAEROVM_MINIMAL, headless server VMM)
#   make minimal-size   -> build/aerovm-tiny (-Os -DAEROVM_MINIMAL, tiny server VMM)
#   make test           -> run core, minimal, JIT differential parity, and macOS HAL checks
#   make install        -> install aerovm binary, libraries, and headers under $(PREFIX)

PREFIX ?= /usr/local
BINDIR ?= $(PREFIX)/bin
LIBDIR ?= $(PREFIX)/lib
INCDIR ?= $(PREFIX)/include

INC_DIRS := -Iinclude -Isrc -Isrc/host -Isrc/vm -Isrc/guest/riscv64 -Isrc/guest/loongarch64 \
	-Isrc/sbi -Isrc/bus -Isrc/boards \
	-Isrc/devices/virtio -Isrc/devices/pci -Isrc/devices/soc -Isrc/devices/ipc -Isrc/backends -Icli

SBI_SRC := src/sbi/aerovm_sbi.c
BUS_SRC := src/bus/aerovm_platform.c src/bus/aerovm_plic.c src/bus/aerovm_pci.c
BOARDS_SRC := src/boards/aerovm_fdt.c src/boards/aerovm_boot.c src/boards/aerovm_uefi.c \
	src/boards/aerovm_control.c src/boards/aerovm_control_mt.c src/boards/aerovm_control_st.c src/boards/aerovm_snapshot_devices.c src/boards/aerovm_board.c \
	src/boards/aerovm_ext_loader.c src/boards/aerovm_gdb.c src/boards/aerovm_semihost.c
VIRTIO_SRC := src/devices/virtio/aerovm_virtio_block.c src/devices/virtio/aerovm_virtio_console.c \
	src/devices/virtio/aerovm_virtio_net.c src/devices/virtio/aerovm_virtio_input.c \
	src/devices/virtio/aerovm_virtio_gpu.c src/devices/virtio/aerovm_virtio_sound.c \
	src/devices/virtio/aerovm_virtio_scsi.c src/devices/virtio/aerovm_multiport.c \
	src/devices/virtio/aerovm_virtio_fs.c src/devices/virtio/aerovm_virtio_9p.c
PCI_DEV_SRC := src/devices/pci/aerovm_pci_devices.c src/devices/pci/aerovm_xhci.c \
	src/devices/pci/aerovm_usb.c src/devices/pci/aerovm_hda.c src/devices/pci/aerovm_ac97.c
SOC_DEV_SRC := src/devices/soc/aerovm_uart.c src/devices/soc/aerovm_basic_dev.c \
	src/devices/soc/aerovm_pflash.c src/devices/soc/aerovm_framebuffer.c src/devices/soc/aerovm_sb16.c src/devices/soc/aerovm_soc_dma.c
IPC_DEV_SRC := src/devices/ipc/aerovm_ipc_bridge.c src/devices/ipc/aerovm_ipc_value.c \
	src/devices/ipc/aerovm_gfx.c src/devices/ipc/aerovm_terminal.c src/devices/ipc/aerovm_screen_stream.c
BACKEND_SRC := src/backends/aerovm_disk_images.c src/backends/aerovm_storage_extra.c \
	src/backends/aerovm_iso_backend.c src/backends/aerovm_optical_archive.c \
	src/backends/aerovm_gpt.c src/backends/aerovm_zlib.c src/backends/aerovm_net_stack.c \
	src/backends/aerovm_net_posix.c src/backends/aerovm_audio_channel.c \
	src/backends/aerovm_vnc_server.c src/backends/aerovm_sdl_frontend.c
MEDIA_SRC := src/backends/aerovm_h264.c src/backends/aerovm_opus.c

PLATFORM_SRC := $(SBI_SRC) $(BUS_SRC) $(BOARDS_SRC) $(VIRTIO_SRC) $(PCI_DEV_SRC) $(SOC_DEV_SRC) $(IPC_DEV_SRC) $(BACKEND_SRC)
SRC := src/aerovm_core.c src/aerovm_jit.c $(PLATFORM_SRC) $(MEDIA_SRC)

PUBLIC_SUB_HDR := $(wildcard include/aerovm/*.h)
CORE_MOD_HDR := $(wildcard src/host/*.h src/vm/*.h src/guest/*/*.h)
JIT_MOD_HDR := $(wildcard src/jit/*.h src/jit/passes/*.h src/jit/batch/*.h src/jit/host/*/*.h src/guest/*/*.h)
SUBSYS_HDR := $(wildcard src/sbi/*.h src/bus/*.h src/boards/*.h src/devices/*/*.h src/backends/*.h src/backends/*/*.h)
CLI_SRC := cli/aerovm-cli.c cli/cli_args.c cli/cli_loader.c cli/cli_console.c cli/cli_qemu_shim.c
CLI_HDR := cli/cli_internal.h
HDR := src/aerovm_core.h src/aerovm_jit.h include/aerovm.h include/aerovm_plugin.h $(PUBLIC_SUB_HDR) $(CORE_MOD_HDR) $(JIT_MOD_HDR) $(SUBSYS_HDR)

CC_LINUX      ?= gcc
AR            ?= ar
LTO           ?= 0
EXTRA_CFLAGS  ?=
LTO_FLAGS     := $(if $(filter 1 true yes,$(LTO)),-flto=auto,)
UNWIND_FLAGS  := -fno-unwind-tables -fno-asynchronous-unwind-tables
GC_CFLAGS     := -ffunction-sections -fdata-sections
GC_LDFLAGS    := -Wl,--gc-sections
CFLAGS_COMMON := -O3 -fomit-frame-pointer -fno-math-errno $(UNWIND_FLAGS) -std=c11 -Wall -Wextra $(INC_DIRS) $(LTO_FLAGS) $(EXTRA_CFLAGS)

HOST_ARCH := $(shell uname -m)
HOST_OS   := $(shell uname -s 2>/dev/null || echo Linux)
ifeq ($(HOST_OS),Darwin)
  LIB_DL :=
else
  LIB_DL := -ldl
endif

CORE_DIR   := build
AEROVM_LIB := $(CORE_DIR)/libaerovm.a
AEROVM_SO  := $(CORE_DIR)/libaerovm.so
AEROVM_BIN := $(CORE_DIR)/aerovm

CORE_CFLAGS := -O3 -fomit-frame-pointer -fno-math-errno $(UNWIND_FLAGS) -std=c11 -Wall -Wextra -pthread -fPIC $(INC_DIRS) $(LTO_FLAGS) $(EXTRA_CFLAGS)
CORE_PLAT_CFLAGS := $(CORE_CFLAGS) $(GC_CFLAGS)

.PHONY: all standalone core cli full-size minimal minimal-size plugins check-budget test test-core test-minimal test-jit check-headers check-macos-hal install clean

all: standalone

standalone: core cli

clean:
	rm -rf $(CORE_DIR)

check-macos-hal:
	@sh tests/check_macos_hal.sh

core: $(AEROVM_LIB) $(AEROVM_SO)

cli: $(AEROVM_BIN)

$(CORE_DIR)/aerovm_core.o: src/aerovm_core.c src/aerovm_core.h src/aerovm_jit.h include/aerovm.h $(CORE_MOD_HDR) $(JIT_MOD_HDR) $(SUBSYS_HDR)
	@mkdir -p $(dir $@)
	$(CC_LINUX) $(CORE_CFLAGS) -c $< -o $@

$(CORE_DIR)/aerovm_jit.o: src/aerovm_jit.c src/aerovm_jit.h src/aerovm_core.h $(JIT_MOD_HDR)
	@mkdir -p $(dir $@)
	$(CC_LINUX) $(CORE_CFLAGS) $(if $(filter aarch64 arm64,$(HOST_ARCH)),-march=armv8-a,) -c $< -o $@

CORE_OBJS := $(CORE_DIR)/aerovm_core.o $(CORE_DIR)/aerovm_jit.o \
	$(patsubst src/%.c,$(CORE_DIR)/%.o,$(PLATFORM_SRC) $(MEDIA_SRC))

$(CORE_DIR)/%.o: src/%.c include/aerovm.h $(SUBSYS_HDR)
	@mkdir -p $(dir $@)
	$(CC_LINUX) $(CORE_PLAT_CFLAGS) -c $< -o $@

$(AEROVM_LIB): $(CORE_OBJS)
	$(AR) rcs $@ $^

$(AEROVM_SO): $(CORE_OBJS)
	$(CC_LINUX) $(LTO_FLAGS) -shared -pthread -o $@ $^ -lm $(LIB_DL)

$(AEROVM_BIN): $(CLI_SRC) $(CLI_HDR) $(AEROVM_LIB) include/aerovm.h
	@mkdir -p $(CORE_DIR)
	$(CC_LINUX) $(CORE_PLAT_CFLAGS) $(CLI_SRC) $(AEROVM_LIB) -pthread $(GC_LDFLAGS) -lm $(LIB_DL) -o $@

# Size-optimized Full QEMU-Parity profile (-Os --gc-sections)
FULL_OS_DIR := $(CORE_DIR)/full_os
FULL_OS_LIB := $(CORE_DIR)/libaerovm-full-os.a
FULL_OS_BIN := $(CORE_DIR)/aerovm-full-os
FULL_OS_CFLAGS := -Os -fomit-frame-pointer -fno-math-errno $(GC_CFLAGS) $(UNWIND_FLAGS) \
	-std=c11 -Wall -Wextra -pthread -fPIE $(INC_DIRS) $(LTO_FLAGS) $(EXTRA_CFLAGS)
FULL_OS_LDFLAGS := $(LTO_FLAGS) -Wl,--gc-sections
FULL_OS_OBJS := $(FULL_OS_DIR)/aerovm_core.o $(FULL_OS_DIR)/aerovm_jit.o \
	$(patsubst src/%.c,$(FULL_OS_DIR)/%.o,$(PLATFORM_SRC) $(MEDIA_SRC))

full-size: $(FULL_OS_LIB) $(FULL_OS_BIN)

$(FULL_OS_DIR)/aerovm_core.o: src/aerovm_core.c src/aerovm_core.h src/aerovm_jit.h include/aerovm.h $(CORE_MOD_HDR) $(JIT_MOD_HDR) $(SUBSYS_HDR)
	@mkdir -p $(dir $@)
	$(CC_LINUX) $(FULL_OS_CFLAGS) -c $< -o $@

$(FULL_OS_DIR)/aerovm_jit.o: src/aerovm_jit.c src/aerovm_jit.h src/aerovm_core.h $(JIT_MOD_HDR)
	@mkdir -p $(dir $@)
	$(CC_LINUX) $(FULL_OS_CFLAGS) $(if $(filter aarch64 arm64,$(HOST_ARCH)),-march=armv8-a,) -c $< -o $@

$(FULL_OS_DIR)/%.o: src/%.c include/aerovm.h $(SUBSYS_HDR)
	@mkdir -p $(dir $@)
	$(CC_LINUX) $(FULL_OS_CFLAGS) -c $< -o $@

$(FULL_OS_LIB): $(FULL_OS_OBJS)
	$(AR) rcs $@ $^

$(FULL_OS_BIN): $(CLI_SRC) $(CLI_HDR) $(FULL_OS_LIB) include/aerovm.h
	@mkdir -p $(CORE_DIR)
	$(CC_LINUX) $(FULL_OS_CFLAGS) $(CLI_SRC) $(FULL_OS_LIB) -pthread $(FULL_OS_LDFLAGS) -lm $(LIB_DL) -o $@

check-headers:
	@set -e; for h in include/aerovm.h include/aerovm_plugin.h include/aerovm/*.h src/host/host_platform.h src/aerovm_core.h src/aerovm_jit.h; do \
		$(CC_LINUX) -fsyntax-only -std=c11 -Wall -Wextra $(INC_DIRS) $(EXTRA_CFLAGS) "$$h"; \
	done; echo "STANDALONE_HEADERS_OK"

PLUGIN_XTHEAD_SO := $(CORE_DIR)/plugins/xthead_cv1800b.so

plugins: $(PLUGIN_XTHEAD_SO)

$(PLUGIN_XTHEAD_SO): plugins/xthead_cv1800b_plugin.c include/aerovm_plugin.h
	@mkdir -p $(dir $@)
	$(CC_LINUX) -O3 $(UNWIND_FLAGS) -std=c11 -Wall -Wextra -shared -fPIC -Iinclude $< -o $@

check-budget: standalone full-size minimal minimal-size plugins
	@set -e; tmp=$$(mktemp -d); trap 'rm -rf "$$tmp"' EXIT; \
	for pair in "$(AEROVM_BIN):1700000" "$(MIN_AEROVM_BIN):1400000" "$(FULL_OS_BIN):1100000" "$(TINY_AEROVM_BIN):850000"; do \
		bin="$${pair%%:*}"; cap="$${pair#*:}"; \
		cp "$$bin" "$$tmp/b"; strip "$$tmp/b"; sz=$$(wc -c < "$$tmp/b"); \
		printf "  [budget] %-24s stripped=%8d B  (cap=%s B)\n" "$$bin" "$$sz" "$$cap"; \
		test "$$sz" -le "$$cap"; \
	done; \
	if nm -u $(CORE_DIR)/aerovm_core.o $(CORE_DIR)/aerovm_jit.o | grep -qE 'aerovm_semihost_|aerovm_boot_|cli_qemu_'; then \
		echo "ERROR: hot core/JIT object references cold platform/CLI symbols!" >&2; exit 1; \
	fi; \
	echo "CORE_MODULAR_BUDGET_OK"

test: check-headers test-core test-minimal test-jit check-macos-hal check-budget

test-core: core cli
	@set -e; tmp=$$(mktemp -d); trap 'rm -rf "$$tmp"' EXIT; \
	$(CC_LINUX) $(CORE_CFLAGS) tests/core_api_test.c $(AEROVM_LIB) -lm $(LIB_DL) -o "$$tmp/core_test"; \
	"$$tmp/core_test"; \
	$(CC_LINUX) $(CORE_CFLAGS) tests/platform_test.c $(AEROVM_LIB) -lm $(LIB_DL) -o "$$tmp/platform_test"; \
	"$$tmp/platform_test"; \
	$(CC_LINUX) $(CORE_CFLAGS) tests/hw_extensibility_test.c $(AEROVM_LIB) -lm $(LIB_DL) -o "$$tmp/hw_ext_test"; \
	"$$tmp/hw_ext_test"; \
	$(CC_LINUX) -O2 -std=c11 -Wall -Wextra -shared -fPIC -Iinclude tests/sample_acme_plugin.c -o "$$tmp/acme_plugin.so"; \
	$(CC_LINUX) $(CORE_CFLAGS) tests/zero_recompile_ext_test.c $(AEROVM_LIB) -lm $(LIB_DL) -o "$$tmp/zero_recomp_test"; \
	"$$tmp/zero_recomp_test" "$$tmp/acme_plugin.so"; \
	$(CC_LINUX) -O2 -std=c11 -Wall -Wextra -shared -fPIC -Iinclude tests/sample_jit_ext_plugin.c -o "$$tmp/jit_ext_plugin.so"; \
	$(CC_LINUX) $(CORE_CFLAGS) tests/pluggable_jit_test.c $(AEROVM_LIB) -lm $(LIB_DL) -o "$$tmp/pluggable_jit_test"; \
	"$$tmp/pluggable_jit_test" "$$tmp/jit_ext_plugin.so"; \
	$(CC_LINUX) $(CORE_CFLAGS) tests/sbi_v3_conformance_test.c $(AEROVM_LIB) -lm $(LIB_DL) -o "$$tmp/sbi_v3_test"; \
	"$$tmp/sbi_v3_test" "$$tmp/jit_ext_plugin.so"; \
	$(CC_LINUX) $(CORE_CFLAGS) tests/qemu_parity_test.c $(AEROVM_LIB) -lm $(LIB_DL) -o "$$tmp/qemu_parity_test"; \
	"$$tmp/qemu_parity_test"; \
	$(CC_LINUX) $(CORE_CFLAGS) tests/loongarch64_test.c $(AEROVM_LIB) -lm $(LIB_DL) -o "$$tmp/loongarch64_test"; \
	"$$tmp/loongarch64_test" "$(AEROVM_BIN)"; \
	$(CC_LINUX) -O3 $(UNWIND_FLAGS) -std=c11 -Wall -Wextra -shared -fPIC -Iinclude plugins/xthead_cv1800b_plugin.c -o "$$tmp/xthead_cv1800b.so"; \
	$(CC_LINUX) $(CORE_CFLAGS) tests/modular_features_test.c $(AEROVM_LIB) -lm $(LIB_DL) -o "$$tmp/modular_features_test"; \
	"$$tmp/modular_features_test" "$(AEROVM_BIN)" "$$tmp/xthead_cv1800b.so"; \
	sh tests/run_core_cli_test.sh "$(AEROVM_BIN)"; \
	echo "Core/CLI tests OK"

test-jit:
	@set -e; runner=$$(mktemp); trap 'rm -f "$$runner"' EXIT; \
	$(CC_LINUX) $(CFLAGS_COMMON) \
		tests/jit_parity.c src/aerovm_jit.c $(PLATFORM_SRC) -lm $(LIB_DL) -pthread -o "$$runner"; "$$runner"

# Optional Headless Linux Server VMM profile (-DAEROVM_MINIMAL)
MINIMAL_BUS_SRC := src/bus/aerovm_platform.c src/bus/aerovm_plic.c
MINIMAL_VIRTIO_SRC := src/devices/virtio/aerovm_virtio_block.c src/devices/virtio/aerovm_virtio_console.c \
	src/devices/virtio/aerovm_virtio_net.c src/devices/virtio/aerovm_multiport.c \
	src/devices/virtio/aerovm_virtio_fs.c src/devices/virtio/aerovm_virtio_9p.c
MINIMAL_SOC_DEV_SRC := src/devices/soc/aerovm_uart.c src/devices/soc/aerovm_basic_dev.c \
	src/devices/soc/aerovm_pflash.c src/devices/soc/aerovm_soc_dma.c
MINIMAL_BACKEND_SRC := src/backends/aerovm_disk_images.c src/backends/aerovm_storage_extra.c \
	src/backends/aerovm_iso_backend.c src/backends/aerovm_gpt.c src/backends/aerovm_zlib.c \
	src/backends/aerovm_net_stack.c src/backends/aerovm_net_posix.c
MINIMAL_PLATFORM_SRC := $(SBI_SRC) $(MINIMAL_BUS_SRC) $(BOARDS_SRC) $(MINIMAL_VIRTIO_SRC) \
	$(MINIMAL_SOC_DEV_SRC) $(MINIMAL_BACKEND_SRC)

MIN_DIR        := $(CORE_DIR)/minimal
MIN_LIB        := $(CORE_DIR)/libaerovm-minimal.a
MIN_SO         := $(CORE_DIR)/libaerovm-minimal.so
MIN_AEROVM_BIN := $(CORE_DIR)/aerovm-minimal
MIN_CORE_CFLAGS := -O3 -fomit-frame-pointer -fno-math-errno $(UNWIND_FLAGS) \
	-std=c11 -Wall -Wextra -pthread -DAEROVM_MINIMAL -fPIC $(INC_DIRS) $(LTO_FLAGS) $(EXTRA_CFLAGS)
MIN_CFLAGS := $(MIN_CORE_CFLAGS) -ffunction-sections -fdata-sections
MIN_LDFLAGS := $(LTO_FLAGS) -Wl,--gc-sections

TINY_DIR        := $(CORE_DIR)/tiny
TINY_LIB        := $(CORE_DIR)/libaerovm-tiny.a
TINY_SO         := $(CORE_DIR)/libaerovm-tiny.so
TINY_AEROVM_BIN := $(CORE_DIR)/aerovm-tiny
TINY_CFLAGS := -Os -fomit-frame-pointer -fno-math-errno $(GC_CFLAGS) $(UNWIND_FLAGS) \
	-std=c11 -Wall -Wextra -pthread -DAEROVM_MINIMAL -fPIC $(INC_DIRS) $(LTO_FLAGS) $(EXTRA_CFLAGS)
TINY_LDFLAGS := $(LTO_FLAGS) -Wl,--gc-sections

MIN_OBJS := $(MIN_DIR)/aerovm_core.o $(MIN_DIR)/aerovm_jit.o \
	$(patsubst src/%.c,$(MIN_DIR)/%.o,$(MINIMAL_PLATFORM_SRC))
TINY_OBJS := $(TINY_DIR)/aerovm_core.o $(TINY_DIR)/aerovm_jit.o \
	$(patsubst src/%.c,$(TINY_DIR)/%.o,$(MINIMAL_PLATFORM_SRC))

minimal: $(MIN_LIB) $(MIN_SO) $(MIN_AEROVM_BIN)
minimal-size: $(TINY_LIB) $(TINY_SO) $(TINY_AEROVM_BIN)

$(MIN_DIR)/aerovm_core.o: src/aerovm_core.c src/aerovm_core.h src/aerovm_jit.h include/aerovm.h $(CORE_MOD_HDR) $(JIT_MOD_HDR) $(SUBSYS_HDR)
	@mkdir -p $(dir $@)
	$(CC_LINUX) $(MIN_CORE_CFLAGS) -c $< -o $@

$(MIN_DIR)/aerovm_jit.o: src/aerovm_jit.c src/aerovm_jit.h src/aerovm_core.h $(JIT_MOD_HDR)
	@mkdir -p $(dir $@)
	$(CC_LINUX) $(MIN_CORE_CFLAGS) $(if $(filter aarch64 arm64,$(HOST_ARCH)),-march=armv8-a,) -c $< -o $@

$(MIN_DIR)/%.o: src/%.c include/aerovm.h $(SUBSYS_HDR)
	@mkdir -p $(dir $@)
	$(CC_LINUX) $(MIN_CFLAGS) -c $< -o $@

$(MIN_LIB): $(MIN_OBJS)
	$(AR) rcs $@ $^

$(MIN_SO): $(MIN_OBJS)
	$(CC_LINUX) -shared -pthread $(MIN_LDFLAGS) -o $@ $^ -lm $(LIB_DL)

$(MIN_AEROVM_BIN): $(CLI_SRC) $(CLI_HDR) $(MIN_LIB) include/aerovm.h
	@mkdir -p $(CORE_DIR)
	$(CC_LINUX) $(MIN_CFLAGS) $(CLI_SRC) $(MIN_LIB) -pthread $(MIN_LDFLAGS) -lm $(LIB_DL) -o $@

$(TINY_DIR)/aerovm_core.o: src/aerovm_core.c src/aerovm_core.h src/aerovm_jit.h include/aerovm.h $(CORE_MOD_HDR) $(JIT_MOD_HDR) $(SUBSYS_HDR)
	@mkdir -p $(dir $@)
	$(CC_LINUX) $(TINY_CFLAGS) -c $< -o $@

$(TINY_DIR)/aerovm_jit.o: src/aerovm_jit.c src/aerovm_jit.h src/aerovm_core.h $(JIT_MOD_HDR)
	@mkdir -p $(dir $@)
	$(CC_LINUX) $(TINY_CFLAGS) $(if $(filter aarch64 arm64,$(HOST_ARCH)),-march=armv8-a,) -c $< -o $@

$(TINY_DIR)/%.o: src/%.c include/aerovm.h $(SUBSYS_HDR)
	@mkdir -p $(dir $@)
	$(CC_LINUX) $(TINY_CFLAGS) -c $< -o $@

$(TINY_LIB): $(TINY_OBJS)
	$(AR) rcs $@ $^

$(TINY_SO): $(TINY_OBJS)
	$(CC_LINUX) -shared -pthread $(TINY_LDFLAGS) -o $@ $^ -lm $(LIB_DL)

$(TINY_AEROVM_BIN): $(CLI_SRC) $(CLI_HDR) $(TINY_LIB) include/aerovm.h
	@mkdir -p $(CORE_DIR)
	$(CC_LINUX) $(TINY_CFLAGS) $(CLI_SRC) $(TINY_LIB) -pthread $(TINY_LDFLAGS) -lm $(LIB_DL) -o $@

test-minimal: minimal minimal-size
	@set -e; tmp=$$(mktemp -d); trap 'rm -rf "$$tmp"' EXIT; \
	$(CC_LINUX) -O2 -std=c11 -Wall -Wextra -shared -fPIC -Iinclude tests/sample_acme_plugin.c -o "$$tmp/acme_plugin.so"; \
	$(CC_LINUX) -O2 -std=c11 -Wall -Wextra -shared -fPIC -Iinclude tests/sample_jit_ext_plugin.c -o "$$tmp/jit_ext_plugin.so"; \
	for pair in "$(MIN_LIB):$(MIN_AEROVM_BIN)" "$(TINY_LIB):$(TINY_AEROVM_BIN)"; do \
		lib="$${pair%%:*}"; cli_bin="$${pair#*:}"; \
		$(CC_LINUX) $(MIN_CFLAGS) tests/core_api_test.c "$$lib" $(MIN_LDFLAGS) -lm $(LIB_DL) -o "$$tmp/core_test"; \
		"$$tmp/core_test"; \
		$(CC_LINUX) $(MIN_CFLAGS) tests/zero_recompile_ext_test.c "$$lib" $(MIN_LDFLAGS) -lm $(LIB_DL) -o "$$tmp/zero_recomp_test"; \
		"$$tmp/zero_recomp_test" "$$tmp/acme_plugin.so"; \
		$(CC_LINUX) $(MIN_CFLAGS) tests/pluggable_jit_test.c "$$lib" $(MIN_LDFLAGS) -lm $(LIB_DL) -o "$$tmp/pluggable_jit_test"; \
		"$$tmp/pluggable_jit_test" "$$tmp/jit_ext_plugin.so"; \
		$(CC_LINUX) $(MIN_CFLAGS) tests/sbi_v3_conformance_test.c "$$lib" $(MIN_LDFLAGS) -lm $(LIB_DL) -o "$$tmp/sbi_v3_test"; \
		"$$tmp/sbi_v3_test" "$$tmp/jit_ext_plugin.so"; \
		$(CC_LINUX) $(MIN_CFLAGS) tests/qemu_parity_test.c "$$lib" $(MIN_LDFLAGS) -lm $(LIB_DL) -o "$$tmp/qemu_parity_test"; \
		"$$tmp/qemu_parity_test"; \
		$(CC_LINUX) $(MIN_CFLAGS) tests/loongarch64_test.c "$$lib" $(MIN_LDFLAGS) -lm $(LIB_DL) -o "$$tmp/loongarch64_test"; \
		"$$tmp/loongarch64_test" "$$cli_bin"; \
		$(CC_LINUX) -O3 $(UNWIND_FLAGS) -std=c11 -Wall -Wextra -shared -fPIC -Iinclude plugins/xthead_cv1800b_plugin.c -o "$$tmp/xthead_cv1800b.so"; \
		$(CC_LINUX) $(MIN_CFLAGS) tests/modular_features_test.c "$$lib" $(MIN_LDFLAGS) -lm $(LIB_DL) -o "$$tmp/modular_features_test"; \
		"$$tmp/modular_features_test" "$$cli_bin" "$$tmp/xthead_cv1800b.so"; \
		AEROVM_TEST_MINIMAL=1 sh tests/run_core_cli_test.sh "$$cli_bin"; \
	done; \
	echo "Minimal/Tiny Server VMM tests OK"

install: standalone
	install -d "$(DESTDIR)$(BINDIR)" "$(DESTDIR)$(LIBDIR)" "$(DESTDIR)$(INCDIR)"
	install -m 0755 $(AEROVM_BIN) "$(DESTDIR)$(BINDIR)/aerovm"
	install -m 0644 $(AEROVM_LIB) "$(DESTDIR)$(LIBDIR)/libaerovm.a"
	install -m 0755 $(AEROVM_SO) "$(DESTDIR)$(LIBDIR)/libaerovm.so"
	install -d "$(DESTDIR)$(INCDIR)/aerovm"
	install -m 0644 include/aerovm.h include/aerovm_plugin.h include/aerovm_h264.h include/aerovm_opus.h "$(DESTDIR)$(INCDIR)/"
	install -m 0644 include/aerovm/*.h "$(DESTDIR)$(INCDIR)/aerovm/"
