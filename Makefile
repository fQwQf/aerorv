# OC-RISC-V Native RV64GCV JNI Engine Makefile
# Linux x86-64 / AArch64 (.so) and Windows x86-64 (.dll).

PLATFORM_SRC := src/ocriscv_snapshot_devices.c src/ocriscv_platform.c src/ocriscv_uart.c src/ocriscv_basic_dev.c src/ocriscv_framebuffer.c src/ocriscv_pflash.c src/ocriscv_virtio_block.c src/ocriscv_virtio_console.c src/ocriscv_virtio_net.c src/ocriscv_virtio_input.c src/ocriscv_virtio_gpu.c src/ocriscv_virtio_sound.c src/ocriscv_virtio_scsi.c src/ocriscv_multiport.c src/ocriscv_gfx.c src/ocriscv_oc_value.c src/ocriscv_oc_bridge.c src/ocriscv_pci.c src/ocriscv_pci_devices.c src/ocriscv_ac97.c src/ocriscv_sb16.c src/ocriscv_hda.c src/ocriscv_storage_extra.c src/ocriscv_iso_backend.c src/ocriscv_zlib.c src/ocriscv_disk_images.c src/ocriscv_net_stack.c src/ocriscv_net_posix.c src/ocriscv_uefi.c src/ocriscv_terminal.c src/ocriscv_optical_archive.c src/ocriscv_screen_stream.c src/ocriscv_gpt.c src/ocriscv_audio_channel.c src/ocriscv_usb.c src/ocriscv_xhci.c src/ocriscv_boot.c
SRC := src/ocriscv_native.c src/ocriscv_jit.c src/ocriscv_fdt.c src/ocriscv_plic.c src/ocriscv_control.c $(PLATFORM_SRC) src/ocriscv_h264.c src/ocriscv_opus.c
JNI_HDR := $(wildcard src/jni/*.h)
JIT_MOD_HDR := $(wildcard src/jit/*.h src/jit/batch/*.h src/jit/arch/*/*.h)
HDR := src/ocriscv_native.h src/ocriscv_jit.h src/ocriscv_snap_codec.h src/ocriscv_h264.h src/ocriscv_opus.h include/ocriscv.h $(JNI_HDR) $(JIT_MOD_HDR)

LINUX_OUT := ../src/main/resources/assets/ocriscv/natives/linux-x86_64/libocriscv_native.so
ARM_OUT   := ../src/main/resources/assets/ocriscv/natives/linux-aarch64/libocriscv_native.so
WIN_OUT   := ../src/main/resources/assets/ocriscv/natives/windows-x86_64/ocriscv_native.dll

JAVA_HOME_LINUX ?= $(if $(JAVA_HOME),$(JAVA_HOME),$(patsubst %/include/jni.h,%,$(firstword $(wildcard /usr/lib/jvm/*/include/jni.h) $(wildcard /usr/lib/jvm/*/*/include/jni.h))))
CC_LINUX        ?= gcc
CFLAGS_COMMON   := -O3 -fomit-frame-pointer -fno-math-errno -std=c11 -Wall -Wextra

WIN_GCC         ?= x86_64-w64-mingw32-gcc
JAVA_HOME_WIN   ?= $(JAVA_HOME)

HOST_ARCH := $(shell uname -m)
.PHONY: all linux windows verify clean

all: linux $(if $(filter aarch64 arm64,$(HOST_ARCH)),,windows)

# Never write AArch64 ELF files to the x86-64 resource directory.
CC_AARCH64 ?= $(if $(filter aarch64 arm64,$(HOST_ARCH)),$(CC_LINUX),aarch64-linux-gnu-gcc)
.PHONY: linux-aarch64
linux: $(if $(filter aarch64 arm64,$(HOST_ARCH)),$(ARM_OUT),$(LINUX_OUT))
linux-aarch64: $(ARM_OUT)
$(ARM_OUT): src/h264_neon.h $(SRC) $(HDR) Makefile
	@mkdir -p $(dir $@)
	$(CC_AARCH64) $(CFLAGS_COMMON) -pthread -march=armv8-a -fPIC -shared -Wl,-z,defs \
		-I"$(JAVA_HOME_LINUX)/include" -I"$(JAVA_HOME_LINUX)/include/linux" \
		$(SRC) -lm -o $@

$(LINUX_OUT): $(SRC) $(HDR)
	@mkdir -p $(dir $(LINUX_OUT))
	$(CC_LINUX) $(CFLAGS_COMMON) -pthread -march=x86-64 -fPIC -shared \
		-I"$(JAVA_HOME_LINUX)/include" \
		-I"$(JAVA_HOME_LINUX)/include/linux" \
		$(SRC) -lm -o $(LINUX_OUT)

windows: $(WIN_OUT)

$(WIN_OUT): $(SRC) $(HDR)
	@mkdir -p $(dir $(WIN_OUT))
	"$(WIN_GCC)" $(CFLAGS_COMMON) -march=x86-64 -shared -static -static-libgcc -Wl,--kill-at \
		-I"$(JAVA_HOME_WIN)/include" \
		-I"$(JAVA_HOME_WIN)/include/win32" \
		$(SRC) -lm -o $(WIN_OUT) </dev/null

# Compare the packaged Linux libraries without requiring a Windows toolchain.
.PHONY: verify-aarch64
verify-aarch64: $(ARM_OUT)
	@set -eu; dir=$$(mktemp -d); trap 'rm -rf "$$dir"' EXIT; \
	readelf -h $(ARM_OUT) | grep -q AArch64; \
	for arch in x86_64 aarch64; do \
		nm -D --defined-only ../src/main/resources/assets/ocriscv/natives/linux-$$arch/libocriscv_native.so | \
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
	rm -f $(LINUX_OUT) $(WIN_OUT) $(ARM_OUT)

# Pure C core library (no JNI/JVM dependency) and standalone CLI.
CORE_DIR := build
CORE_LIB := $(CORE_DIR)/libocriscv.a
CORE_SO  := $(CORE_DIR)/libocriscv.so
CLI_BIN  := $(CORE_DIR)/ocriscv-cli
CORE_CFLAGS := -O3 -fomit-frame-pointer -fno-math-errno -std=c11 -Wall -Wextra -pthread \
	-DOCRISCV_NO_JNI -DOCRISCV_H264_NO_JNI -DOCRISCV_OPUS_NO_JNI -fPIC -Iinclude

.PHONY: core cli test-core check-macos-hal
check-macos-hal:
	@sh tests/check_macos_hal.sh
core: $(CORE_LIB) $(CORE_SO)

cli: $(CLI_BIN)

$(CORE_DIR)/ocriscv_native.o: src/ocriscv_native.c src/ocriscv_native.h src/ocriscv_jit.h include/ocriscv.h $(JIT_MOD_HDR)
	@mkdir -p $(CORE_DIR)
	$(CC_LINUX) $(CORE_CFLAGS) -c $< -o $@

$(CORE_DIR)/ocriscv_jit.o: src/ocriscv_jit.c src/ocriscv_jit.h src/ocriscv_native.h $(JIT_MOD_HDR)
	@mkdir -p $(CORE_DIR)
	$(CC_LINUX) $(CORE_CFLAGS) $(if $(filter aarch64 arm64,$(HOST_ARCH)),-march=armv8-a,) -c $< -o $@

$(CORE_DIR)/ocriscv_fdt.o: src/ocriscv_fdt.c include/ocriscv.h
	@mkdir -p $(CORE_DIR)
	$(CC_LINUX) $(CORE_CFLAGS) -c $< -o $@

$(CORE_DIR)/ocriscv_plic.o: src/ocriscv_plic.c include/ocriscv.h
	@mkdir -p $(CORE_DIR)
	$(CC_LINUX) $(CORE_CFLAGS) -c $< -o $@

$(CORE_DIR)/ocriscv_control.o: src/ocriscv_control.c include/ocriscv.h
	@mkdir -p $(CORE_DIR)
	$(CC_LINUX) $(CORE_CFLAGS) -c $< -o $@

CORE_OBJS := $(CORE_DIR)/ocriscv_native.o $(CORE_DIR)/ocriscv_jit.o $(CORE_DIR)/ocriscv_fdt.o $(CORE_DIR)/ocriscv_plic.o $(CORE_DIR)/ocriscv_control.o \
	$(patsubst src/%.c,$(CORE_DIR)/%.o,$(PLATFORM_SRC)) $(CORE_DIR)/ocriscv_h264.o $(CORE_DIR)/ocriscv_opus.o

$(CORE_DIR)/%.o: src/%.c include/ocriscv.h src/ocriscv_h264.h src/ocriscv_opus.h
	@mkdir -p $(CORE_DIR)
	$(CC_LINUX) $(CORE_CFLAGS) -c $< -o $@

$(CORE_LIB): $(CORE_OBJS)
	$(AR) rcs $@ $^

$(CORE_SO): $(CORE_OBJS)
	$(CC_LINUX) -shared -pthread -o $@ $^ -lm

$(CLI_BIN): cli/ocriscv-cli.c $(CORE_LIB) include/ocriscv.h
	@mkdir -p $(CORE_DIR)
	$(CC_LINUX) $(CORE_CFLAGS) $< $(CORE_LIB) -pthread -lm -o $@

test-core: core cli
	@set -e; tmp=$$(mktemp -d); trap 'rm -rf "$$tmp"' EXIT; \
	$(CC_LINUX) $(CORE_CFLAGS) tests/core_api_test.c $(CORE_LIB) -lm -o "$$tmp/core_test"; \
	"$$tmp/core_test"; \
	$(CC_LINUX) $(CORE_CFLAGS) tests/platform_test.c $(CORE_LIB) -lm -o "$$tmp/platform_test"; \
	"$$tmp/platform_test"; \
	sh tests/run_core_cli_test.sh "$(CLI_BIN)"; \
	echo "Core/CLI tests OK"

# Linux host-side differential test. No Forge/Gradle installation required.
.PHONY: test-jit
test-jit:
	@set -e; runner=$$(mktemp); trap 'rm -f "$$runner"' EXIT; \
	$(CC_LINUX) $(CFLAGS_COMMON) -DOCRISCV_NO_JNI -DOCRISCV_H264_NO_JNI -DOCRISCV_OPUS_NO_JNI -Iinclude \
		tests/jit_parity.c src/ocriscv_jit.c src/ocriscv_fdt.c src/ocriscv_plic.c src/ocriscv_control.c $(PLATFORM_SRC) -lm -pthread -o "$$runner"; "$$runner"
