# AeroRV — Featherweight Pure-C11 RV64GCV Cross-Architecture JIT VMM & SBI v3.0 SEE
#
# Standalone Pure-C11 targets (zero JDK / zero third-party dependencies):
#   make / make all     -> build/aerorv (+ ocriscv-cli alias) & libaerorv/libocriscv.{a,so} (-O3)
#   make full-size      -> build/aerorv-full-os (-Os --gc-sections, full QEMU-parity ~703 KiB stripped)
#   make minimal        -> build/aerorv-minimal (-O3 -DOCRISCV_MINIMAL, headless server VMM ~963 KiB)
#   make minimal-size   -> build/aerorv-tiny (-Os -DOCRISCV_MINIMAL, tiny server VMM ~531 KiB)
#   make test           -> run core, minimal, JIT differential parity, and macOS HAL checks
#   make install        -> install aerorv binary, libraries, and headers under $(PREFIX)
#
# Submodule / JNI targets (preserved 1:1 for Lone-Air/opencomputers-riscv at native/):
#   make jni / linux / linux-aarch64 / windows / verify

PREFIX ?= /usr/local
BINDIR ?= $(PREFIX)/bin
LIBDIR ?= $(PREFIX)/lib
INCDIR ?= $(PREFIX)/include

INC_DIRS := -Iinclude -Isrc -Isrc/core -Isrc/sbi -Isrc/bus -Isrc/boards \
	-Isrc/devices/virtio -Isrc/devices/pci -Isrc/devices/soc -Isrc/devices/oc -Isrc/backends

SBI_SRC := src/sbi/ocriscv_sbi.c
BUS_SRC := src/bus/ocriscv_platform.c src/bus/ocriscv_plic.c src/bus/ocriscv_pci.c
BOARDS_SRC := src/boards/ocriscv_fdt.c src/boards/ocriscv_boot.c src/boards/ocriscv_uefi.c \
	src/boards/ocriscv_control.c src/boards/ocriscv_snapshot_devices.c src/boards/ocriscv_board.c \
	src/boards/ocriscv_ext_loader.c src/boards/ocriscv_gdb.c
VIRTIO_SRC := src/devices/virtio/ocriscv_virtio_block.c src/devices/virtio/ocriscv_virtio_console.c \
	src/devices/virtio/ocriscv_virtio_net.c src/devices/virtio/ocriscv_virtio_input.c \
	src/devices/virtio/ocriscv_virtio_gpu.c src/devices/virtio/ocriscv_virtio_sound.c \
	src/devices/virtio/ocriscv_virtio_scsi.c src/devices/virtio/ocriscv_multiport.c \
	src/devices/virtio/ocriscv_virtio_fs.c
PCI_DEV_SRC := src/devices/pci/ocriscv_pci_devices.c src/devices/pci/ocriscv_xhci.c \
	src/devices/pci/ocriscv_usb.c src/devices/pci/ocriscv_hda.c src/devices/pci/ocriscv_ac97.c
SOC_DEV_SRC := src/devices/soc/ocriscv_uart.c src/devices/soc/ocriscv_basic_dev.c \
	src/devices/soc/ocriscv_pflash.c src/devices/soc/ocriscv_framebuffer.c src/devices/soc/ocriscv_sb16.c src/devices/soc/ocriscv_soc_dma.c
OC_DEV_SRC := src/devices/oc/ocriscv_oc_bridge.c src/devices/oc/ocriscv_oc_value.c \
	src/devices/oc/ocriscv_gfx.c src/devices/oc/ocriscv_terminal.c src/devices/oc/ocriscv_screen_stream.c
BACKEND_SRC := src/backends/ocriscv_disk_images.c src/backends/ocriscv_storage_extra.c \
	src/backends/ocriscv_iso_backend.c src/backends/ocriscv_optical_archive.c \
	src/backends/ocriscv_gpt.c src/backends/ocriscv_zlib.c src/backends/ocriscv_net_stack.c \
	src/backends/ocriscv_net_posix.c src/backends/ocriscv_audio_channel.c \
	src/backends/ocriscv_display_host.c
MEDIA_SRC := src/backends/ocriscv_h264.c src/backends/ocriscv_opus.c

PLATFORM_SRC := $(SBI_SRC) $(BUS_SRC) $(BOARDS_SRC) $(VIRTIO_SRC) $(PCI_DEV_SRC) $(SOC_DEV_SRC) $(OC_DEV_SRC) $(BACKEND_SRC)
SRC := src/ocriscv_native.c src/ocriscv_jit.c $(PLATFORM_SRC) $(MEDIA_SRC)

CORE_MOD_HDR := $(wildcard src/core/*.h)
JNI_HDR := $(wildcard src/jni/*.h)
JIT_MOD_HDR := $(wildcard src/jit/*.h src/jit/passes/*.h src/jit/batch/*.h src/jit/arch/*/*.h)
SUBSYS_HDR := $(wildcard src/sbi/*.h src/bus/*.h src/boards/*.h src/devices/*/*.h src/backends/*.h)
HDR := src/ocriscv_native.h src/ocriscv_jit.h include/aerorv.h include/ocriscv.h include/ocriscv_plugin.h $(CORE_MOD_HDR) $(JNI_HDR) $(JIT_MOD_HDR) $(SUBSYS_HDR)

MOD_RESOURCES_DIR ?= ../src/main/resources/assets/ocriscv/natives
LINUX_OUT := $(MOD_RESOURCES_DIR)/linux-x86_64/libocriscv_native.so
ARM_OUT   := $(MOD_RESOURCES_DIR)/linux-aarch64/libocriscv_native.so
WIN_OUT   := $(MOD_RESOURCES_DIR)/windows-x86_64/ocriscv_native.dll

JAVA_HOME_LINUX ?= $(if $(JAVA_HOME),$(JAVA_HOME),$(patsubst %/include/jni.h,%,$(firstword $(wildcard /usr/lib/jvm/*/include/jni.h) $(wildcard /usr/lib/jvm/*/*/include/jni.h))))
CC_LINUX        ?= gcc
AR              ?= ar
CFLAGS_COMMON   := -O3 -fomit-frame-pointer -fno-math-errno -std=c11 -Wall -Wextra $(INC_DIRS)

WIN_GCC         ?= x86_64-w64-mingw32-gcc
JAVA_HOME_WIN   ?= $(JAVA_HOME)

HOST_ARCH := $(shell uname -m)
HOST_OS   := $(shell uname -s 2>/dev/null || echo Linux)
ifeq ($(HOST_OS),Darwin)
  LIB_DL :=
else
  LIB_DL := -ldl
endif

# Default standalone pure-C11 targets (zero Java/JNI dependency)
CORE_DIR   := build
CORE_LIB   := $(CORE_DIR)/libocriscv.a
CORE_SO    := $(CORE_DIR)/libocriscv.so
AERORV_LIB := $(CORE_DIR)/libaerorv.a
AERORV_SO  := $(CORE_DIR)/libaerorv.so
AERORV_BIN := $(CORE_DIR)/aerorv
CLI_BIN    := $(CORE_DIR)/ocriscv-cli

CORE_CFLAGS := -O3 -fomit-frame-pointer -fno-math-errno -std=c11 -Wall -Wextra -pthread \
	-DOCRISCV_NO_JNI -DOCRISCV_H264_NO_JNI -DOCRISCV_OPUS_NO_JNI -fPIC $(INC_DIRS)

.PHONY: all standalone core cli full-size minimal minimal-size test test-core test-minimal test-jit check-macos-hal install jni linux linux-aarch64 windows verify verify-aarch64 clean clean-jni

all: standalone

standalone: core cli

# Optional Submodule / Minecraft Mod JNI targets (preserved 1:1 for opencomputers-riscv)
jni: linux $(if $(filter aarch64 arm64,$(HOST_ARCH)),,windows)

CC_AARCH64 ?= $(if $(filter aarch64 arm64,$(HOST_ARCH)),$(CC_LINUX),aarch64-linux-gnu-gcc)
linux: $(if $(filter aarch64 arm64,$(HOST_ARCH)),$(ARM_OUT),$(LINUX_OUT))
linux-aarch64: $(ARM_OUT)

$(ARM_OUT): src/backends/h264_neon.h $(SRC) $(HDR) Makefile
	@mkdir -p $(dir $@)
	$(CC_AARCH64) $(CFLAGS_COMMON) -pthread -march=armv8-a -fPIC -shared -Wl,-z,defs \
		-I"$(JAVA_HOME_LINUX)/include" -I"$(JAVA_HOME_LINUX)/include/linux" \
		$(SRC) -lm -ldl -o $@

$(LINUX_OUT): $(SRC) $(HDR)
	@mkdir -p $(dir $(LINUX_OUT))
	$(CC_LINUX) $(CFLAGS_COMMON) -pthread -march=x86-64 -fPIC -shared \
		-I"$(JAVA_HOME_LINUX)/include" \
		-I"$(JAVA_HOME_LINUX)/include/linux" \
		$(SRC) -lm -ldl -o $(LINUX_OUT)

windows: $(WIN_OUT)

$(WIN_OUT): $(SRC) $(HDR)
	@mkdir -p $(dir $(WIN_OUT))
	"$(WIN_GCC)" $(CFLAGS_COMMON) -march=x86-64 -shared -static -static-libgcc -Wl,--kill-at \
		-I"$(JAVA_HOME_WIN)/include" \
		-I"$(JAVA_HOME_WIN)/include/win32" \
		$(SRC) -lws2_32 -lm -o $(WIN_OUT) </dev/null

verify-aarch64: $(ARM_OUT)
	@set -eu; dir=$$(mktemp -d); trap 'rm -rf "$$dir"' EXIT; \
	readelf -h $(ARM_OUT) | grep -q AArch64; \
	for arch in x86_64 aarch64; do \
		nm -D --defined-only $(MOD_RESOURCES_DIR)/linux-$$arch/libocriscv_native.so | \
		awk '$$2 == "T" && $$3 ~ /^Java_/ {print $$3}' | LC_ALL=C sort > "$$dir/$$arch"; \
	done; \
	test -s "$$dir/aarch64"; diff -u "$$dir/x86_64" "$$dir/aarch64"; \
	echo "Linux JNI symbol parity OK ($$(wc -l < "$$dir/aarch64") symbols)"

ifneq ($(filter aarch64 arm64,$(HOST_ARCH)),)
verify: verify-aarch64
else
verify: $(LINUX_OUT) $(WIN_OUT)
	file $(LINUX_OUT) $(WIN_OUT)
	@so_syms=$$(mktemp) && dll_syms=$$(mktemp) && \
	trap 'rm -f "$$so_syms" "$$dll_syms"' EXIT && \
	nm -D --defined-only $(LINUX_OUT) | awk '$$2 == "T" && $$3 ~ /^Java_/ {print $$3}' | LC_ALL=C sort > "$$so_syms" && \
	objdump -p $(WIN_OUT) | awk '/Java_/ {for (i=1; i<=NF; i++) if ($$i ~ /^Java_/) print $$i}' | tr -d '\r' | LC_ALL=C sort > "$$dll_syms" && \
	so_count=$$(wc -l < "$$so_syms") && dll_count=$$(wc -l < "$$dll_syms") && \
	echo "JNI exports: Linux .so=$$so_count, Windows .dll=$$dll_count" && \
	diff_out=$$(comm -3 "$$so_syms" "$$dll_syms") && \
	if [ -n "$$diff_out" ]; then \
		echo "ERROR: JNI symbol mismatch between $(LINUX_OUT) and $(WIN_OUT):" >&2; \
		echo "$$diff_out" >&2; \
		exit 1; \
	fi && \
	echo "JNI symbol parity OK ($$so_count symbols)"
endif

clean:
	rm -rf $(CORE_DIR)

clean-jni:
	rm -f $(LINUX_OUT) $(WIN_OUT) $(ARM_OUT)

check-macos-hal:
	@sh tests/check_macos_hal.sh

core: $(CORE_LIB) $(CORE_SO) $(AERORV_LIB) $(AERORV_SO)

cli: $(AERORV_BIN) $(CLI_BIN)

$(CORE_DIR)/ocriscv_native.o: src/ocriscv_native.c src/ocriscv_native.h src/ocriscv_jit.h include/ocriscv.h $(CORE_MOD_HDR) $(JIT_MOD_HDR) $(SUBSYS_HDR)
	@mkdir -p $(dir $@)
	$(CC_LINUX) $(CORE_CFLAGS) -c $< -o $@

$(CORE_DIR)/ocriscv_jit.o: src/ocriscv_jit.c src/ocriscv_jit.h src/ocriscv_native.h $(JIT_MOD_HDR)
	@mkdir -p $(dir $@)
	$(CC_LINUX) $(CORE_CFLAGS) $(if $(filter aarch64 arm64,$(HOST_ARCH)),-march=armv8-a,) -c $< -o $@

CORE_OBJS := $(CORE_DIR)/ocriscv_native.o $(CORE_DIR)/ocriscv_jit.o \
	$(patsubst src/%.c,$(CORE_DIR)/%.o,$(PLATFORM_SRC) $(MEDIA_SRC))

$(CORE_DIR)/%.o: src/%.c include/ocriscv.h $(SUBSYS_HDR)
	@mkdir -p $(dir $@)
	$(CC_LINUX) $(CORE_CFLAGS) -c $< -o $@

$(CORE_LIB): $(CORE_OBJS)
	$(AR) rcs $@ $^

$(AERORV_LIB): $(CORE_LIB)
	cp -f $< $@

$(CORE_SO): $(CORE_OBJS)
	$(CC_LINUX) -shared -pthread -o $@ $^ -lm $(LIB_DL)

$(AERORV_SO): $(CORE_SO)
	cp -f $< $@

$(AERORV_BIN): cli/ocriscv-cli.c $(CORE_LIB) include/ocriscv.h include/aerorv.h
	@mkdir -p $(CORE_DIR)
	$(CC_LINUX) $(CORE_CFLAGS) $< $(CORE_LIB) -pthread -lm $(LIB_DL) -o $@

$(CLI_BIN): $(AERORV_BIN)
	cp -f $< $@

# Size-optimized Full QEMU-Parity profile (-Os --gc-sections, ~703 KiB stripped, 100% devices intact)
FULL_OS_DIR := $(CORE_DIR)/full_os
FULL_OS_LIB := $(CORE_DIR)/libaerorv-full-os.a
FULL_OS_BIN := $(CORE_DIR)/aerorv-full-os
FULL_OS_CFLAGS := -Os -fomit-frame-pointer -fno-math-errno -ffunction-sections -fdata-sections \
	-fno-unwind-tables -fno-asynchronous-unwind-tables \
	-std=c11 -Wall -Wextra -pthread -DOCRISCV_NO_JNI -DOCRISCV_H264_NO_JNI -DOCRISCV_OPUS_NO_JNI -fPIC $(INC_DIRS)
FULL_OS_LDFLAGS := -Wl,--gc-sections
FULL_OS_OBJS := $(FULL_OS_DIR)/ocriscv_native.o $(FULL_OS_DIR)/ocriscv_jit.o \
	$(patsubst src/%.c,$(FULL_OS_DIR)/%.o,$(PLATFORM_SRC) $(MEDIA_SRC))

full-size: $(FULL_OS_LIB) $(FULL_OS_BIN)

$(FULL_OS_DIR)/ocriscv_native.o: src/ocriscv_native.c src/ocriscv_native.h src/ocriscv_jit.h include/ocriscv.h $(CORE_MOD_HDR) $(JIT_MOD_HDR) $(SUBSYS_HDR)
	@mkdir -p $(dir $@)
	$(CC_LINUX) $(FULL_OS_CFLAGS) -c $< -o $@

$(FULL_OS_DIR)/ocriscv_jit.o: src/ocriscv_jit.c src/ocriscv_jit.h src/ocriscv_native.h $(JIT_MOD_HDR)
	@mkdir -p $(dir $@)
	$(CC_LINUX) $(FULL_OS_CFLAGS) $(if $(filter aarch64 arm64,$(HOST_ARCH)),-march=armv8-a,) -c $< -o $@

$(FULL_OS_DIR)/%.o: src/%.c include/ocriscv.h $(SUBSYS_HDR)
	@mkdir -p $(dir $@)
	$(CC_LINUX) $(FULL_OS_CFLAGS) -c $< -o $@

$(FULL_OS_LIB): $(FULL_OS_OBJS)
	$(AR) rcs $@ $^

$(FULL_OS_BIN): cli/ocriscv-cli.c $(FULL_OS_LIB) include/ocriscv.h include/aerorv.h
	@mkdir -p $(CORE_DIR)
	$(CC_LINUX) $(FULL_OS_CFLAGS) $< $(FULL_OS_LIB) -pthread $(FULL_OS_LDFLAGS) -lm $(LIB_DL) -o $@

test: test-core test-minimal test-jit check-macos-hal

test-core: core cli
	@set -e; tmp=$$(mktemp -d); trap 'rm -rf "$$tmp"' EXIT; \
	$(CC_LINUX) $(CORE_CFLAGS) tests/core_api_test.c $(CORE_LIB) -lm $(LIB_DL) -o "$$tmp/core_test"; \
	"$$tmp/core_test"; \
	$(CC_LINUX) $(CORE_CFLAGS) tests/platform_test.c $(CORE_LIB) -lm $(LIB_DL) -o "$$tmp/platform_test"; \
	"$$tmp/platform_test"; \
	$(CC_LINUX) $(CORE_CFLAGS) tests/hw_extensibility_test.c $(CORE_LIB) -lm $(LIB_DL) -o "$$tmp/hw_ext_test"; \
	"$$tmp/hw_ext_test"; \
	$(CC_LINUX) -O2 -std=c11 -Wall -Wextra -shared -fPIC -Iinclude tests/sample_acme_plugin.c -o "$$tmp/acme_plugin.so"; \
	$(CC_LINUX) $(CORE_CFLAGS) tests/zero_recompile_ext_test.c $(CORE_LIB) -lm $(LIB_DL) -o "$$tmp/zero_recomp_test"; \
	"$$tmp/zero_recomp_test" "$$tmp/acme_plugin.so"; \
	$(CC_LINUX) -O2 -std=c11 -Wall -Wextra -shared -fPIC -Iinclude tests/sample_jit_ext_plugin.c -o "$$tmp/jit_ext_plugin.so"; \
	$(CC_LINUX) $(CORE_CFLAGS) tests/pluggable_jit_test.c $(CORE_LIB) -lm $(LIB_DL) -o "$$tmp/pluggable_jit_test"; \
	"$$tmp/pluggable_jit_test" "$$tmp/jit_ext_plugin.so"; \
	$(CC_LINUX) $(CORE_CFLAGS) tests/sbi_v3_conformance_test.c $(CORE_LIB) -lm $(LIB_DL) -o "$$tmp/sbi_v3_test"; \
	"$$tmp/sbi_v3_test" "$$tmp/jit_ext_plugin.so"; \
	$(CC_LINUX) $(CORE_CFLAGS) tests/qemu_parity_test.c $(CORE_LIB) -lm $(LIB_DL) -o "$$tmp/qemu_parity_test"; \
	"$$tmp/qemu_parity_test"; \
	sh tests/run_core_cli_test.sh "$(AERORV_BIN)"; \
	echo "Core/CLI tests OK"

test-jit:
	@set -e; runner=$$(mktemp); trap 'rm -f "$$runner"' EXIT; \
	$(CC_LINUX) $(CFLAGS_COMMON) -DOCRISCV_NO_JNI -DOCRISCV_H264_NO_JNI -DOCRISCV_OPUS_NO_JNI \
		tests/jit_parity.c src/ocriscv_jit.c $(PLATFORM_SRC) -lm $(LIB_DL) -pthread -o "$$runner"; "$$runner"

# Optional Headless Linux Server VMM profile (-DOCRISCV_MINIMAL):
# Strips H.264/Opus codecs, OpenComputers GUI/Bridge, PCI/USB/Audio/GPU/Framebuffer
# while preserving full RV64GCV+Svadu CPU, Native Host JIT, Two-Tier Host-SBI v3.0,
# PLIC/CLINT/UART/RTC/Syscon/fw_cfg/PFlash/DMA, VirtIO Block/Net/Console/FS/9P,
# hostfwd/TAP, GDB RSP, FDT/DTB, dynamic .so/.dll plugin SDK, and VM snapshots.
MINIMAL_BUS_SRC := src/bus/ocriscv_platform.c src/bus/ocriscv_plic.c
MINIMAL_VIRTIO_SRC := src/devices/virtio/ocriscv_virtio_block.c src/devices/virtio/ocriscv_virtio_console.c \
	src/devices/virtio/ocriscv_virtio_net.c src/devices/virtio/ocriscv_multiport.c \
	src/devices/virtio/ocriscv_virtio_fs.c
MINIMAL_SOC_DEV_SRC := src/devices/soc/ocriscv_uart.c src/devices/soc/ocriscv_basic_dev.c \
	src/devices/soc/ocriscv_pflash.c src/devices/soc/ocriscv_soc_dma.c
MINIMAL_BACKEND_SRC := src/backends/ocriscv_disk_images.c src/backends/ocriscv_storage_extra.c \
	src/backends/ocriscv_iso_backend.c src/backends/ocriscv_gpt.c src/backends/ocriscv_zlib.c \
	src/backends/ocriscv_net_stack.c src/backends/ocriscv_net_posix.c
MINIMAL_PLATFORM_SRC := $(SBI_SRC) $(MINIMAL_BUS_SRC) $(BOARDS_SRC) $(MINIMAL_VIRTIO_SRC) \
	$(MINIMAL_SOC_DEV_SRC) $(MINIMAL_BACKEND_SRC)

MIN_DIR        := $(CORE_DIR)/minimal
MIN_LIB        := $(CORE_DIR)/libocriscv-minimal.a
MIN_SO         := $(CORE_DIR)/libocriscv-minimal.so
MIN_AERORV_BIN := $(CORE_DIR)/aerorv-minimal
MIN_CLI        := $(CORE_DIR)/ocriscv-cli-minimal
MIN_CORE_CFLAGS := -O3 -fomit-frame-pointer -fno-math-errno \
	-std=c11 -Wall -Wextra -pthread -DOCRISCV_NO_JNI -DOCRISCV_MINIMAL -fPIC $(INC_DIRS)
MIN_CFLAGS := $(MIN_CORE_CFLAGS) -ffunction-sections -fdata-sections
MIN_LDFLAGS := -Wl,--gc-sections

TINY_DIR        := $(CORE_DIR)/tiny
TINY_LIB        := $(CORE_DIR)/libocriscv-tiny.a
TINY_SO         := $(CORE_DIR)/libocriscv-tiny.so
TINY_AERORV_BIN := $(CORE_DIR)/aerorv-tiny
TINY_CLI        := $(CORE_DIR)/ocriscv-cli-tiny
TINY_CFLAGS := -Os -fomit-frame-pointer -fno-math-errno -ffunction-sections -fdata-sections \
	-fno-unwind-tables -fno-asynchronous-unwind-tables \
	-std=c11 -Wall -Wextra -pthread -DOCRISCV_NO_JNI -DOCRISCV_MINIMAL -fPIC $(INC_DIRS)
TINY_LDFLAGS := -Wl,--gc-sections

MIN_OBJS := $(MIN_DIR)/ocriscv_native.o $(MIN_DIR)/ocriscv_jit.o \
	$(patsubst src/%.c,$(MIN_DIR)/%.o,$(MINIMAL_PLATFORM_SRC))
TINY_OBJS := $(TINY_DIR)/ocriscv_native.o $(TINY_DIR)/ocriscv_jit.o \
	$(patsubst src/%.c,$(TINY_DIR)/%.o,$(MINIMAL_PLATFORM_SRC))

minimal: $(MIN_LIB) $(MIN_SO) $(MIN_AERORV_BIN) $(MIN_CLI)
minimal-size: $(TINY_LIB) $(TINY_SO) $(TINY_AERORV_BIN) $(TINY_CLI)

$(MIN_DIR)/ocriscv_native.o: src/ocriscv_native.c src/ocriscv_native.h src/ocriscv_jit.h include/ocriscv.h $(CORE_MOD_HDR) $(JIT_MOD_HDR) $(SUBSYS_HDR)
	@mkdir -p $(dir $@)
	$(CC_LINUX) $(MIN_CORE_CFLAGS) -c $< -o $@

$(MIN_DIR)/ocriscv_jit.o: src/ocriscv_jit.c src/ocriscv_jit.h src/ocriscv_native.h $(JIT_MOD_HDR)
	@mkdir -p $(dir $@)
	$(CC_LINUX) $(MIN_CORE_CFLAGS) $(if $(filter aarch64 arm64,$(HOST_ARCH)),-march=armv8-a,) -c $< -o $@

$(MIN_DIR)/%.o: src/%.c include/ocriscv.h $(SUBSYS_HDR)
	@mkdir -p $(dir $@)
	$(CC_LINUX) $(MIN_CFLAGS) -c $< -o $@

$(MIN_LIB): $(MIN_OBJS)
	$(AR) rcs $@ $^

$(MIN_SO): $(MIN_OBJS)
	$(CC_LINUX) -shared -pthread $(MIN_LDFLAGS) -o $@ $^ -lm $(LIB_DL)

$(MIN_AERORV_BIN): cli/ocriscv-cli.c $(MIN_LIB) include/ocriscv.h include/aerorv.h
	@mkdir -p $(CORE_DIR)
	$(CC_LINUX) $(MIN_CFLAGS) $< $(MIN_LIB) -pthread $(MIN_LDFLAGS) -lm $(LIB_DL) -o $@

$(MIN_CLI): $(MIN_AERORV_BIN)
	cp -f $< $@

$(TINY_DIR)/ocriscv_native.o: src/ocriscv_native.c src/ocriscv_native.h src/ocriscv_jit.h include/ocriscv.h $(CORE_MOD_HDR) $(JIT_MOD_HDR) $(SUBSYS_HDR)
	@mkdir -p $(dir $@)
	$(CC_LINUX) $(TINY_CFLAGS) -c $< -o $@

$(TINY_DIR)/ocriscv_jit.o: src/ocriscv_jit.c src/ocriscv_jit.h src/ocriscv_native.h $(JIT_MOD_HDR)
	@mkdir -p $(dir $@)
	$(CC_LINUX) $(TINY_CFLAGS) $(if $(filter aarch64 arm64,$(HOST_ARCH)),-march=armv8-a,) -c $< -o $@

$(TINY_DIR)/%.o: src/%.c include/ocriscv.h $(SUBSYS_HDR)
	@mkdir -p $(dir $@)
	$(CC_LINUX) $(TINY_CFLAGS) -c $< -o $@

$(TINY_LIB): $(TINY_OBJS)
	$(AR) rcs $@ $^

$(TINY_SO): $(TINY_OBJS)
	$(CC_LINUX) -shared -pthread $(TINY_LDFLAGS) -o $@ $^ -lm $(LIB_DL)

$(TINY_AERORV_BIN): cli/ocriscv-cli.c $(TINY_LIB) include/ocriscv.h include/aerorv.h
	@mkdir -p $(CORE_DIR)
	$(CC_LINUX) $(TINY_CFLAGS) $< $(TINY_LIB) -pthread $(TINY_LDFLAGS) -lm $(LIB_DL) -o $@

$(TINY_CLI): $(TINY_AERORV_BIN)
	cp -f $< $@

test-minimal: minimal minimal-size
	@set -e; tmp=$$(mktemp -d); trap 'rm -rf "$$tmp"' EXIT; \
	$(CC_LINUX) -O2 -std=c11 -Wall -Wextra -shared -fPIC -Iinclude tests/sample_acme_plugin.c -o "$$tmp/acme_plugin.so"; \
	$(CC_LINUX) -O2 -std=c11 -Wall -Wextra -shared -fPIC -Iinclude tests/sample_jit_ext_plugin.c -o "$$tmp/jit_ext_plugin.so"; \
	for pair in "$(MIN_LIB):$(MIN_AERORV_BIN)" "$(TINY_LIB):$(TINY_AERORV_BIN)"; do \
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
		OCRISCV_TEST_MINIMAL=1 sh tests/run_core_cli_test.sh "$$cli_bin"; \
	done; \
	echo "Minimal/Tiny Server VMM tests OK"

install: standalone
	install -d "$(DESTDIR)$(BINDIR)" "$(DESTDIR)$(LIBDIR)" "$(DESTDIR)$(INCDIR)"
	install -m 0755 $(AERORV_BIN) "$(DESTDIR)$(BINDIR)/aerorv"
	install -m 0644 $(AERORV_LIB) "$(DESTDIR)$(LIBDIR)/libaerorv.a"
	install -m 0755 $(AERORV_SO) "$(DESTDIR)$(LIBDIR)/libaerorv.so"
	install -m 0644 $(CORE_LIB) "$(DESTDIR)$(LIBDIR)/libocriscv.a"
	install -m 0755 $(CORE_SO) "$(DESTDIR)$(LIBDIR)/libocriscv.so"
	install -m 0644 include/aerorv.h include/ocriscv.h include/ocriscv_plugin.h "$(DESTDIR)$(INCDIR)/"
