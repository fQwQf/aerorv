# OC-RISC-V Native RV64GCV JNI Engine Makefile
# Builds x86_64 and Linux AArch64 shared libraries for Linux (.so) and Windows (.dll).

SRC := src/ocriscv_native.c src/ocriscv_jit.c src/ocriscv_h264.c src/ocriscv_opus.c
HDR := src/ocriscv_native.h src/ocriscv_jit.h src/ocriscv_h264.h src/ocriscv_opus.h

LINUX_OUT := ../src/main/resources/assets/ocriscv/natives/linux-x86_64/libocriscv_native.so
ARM_OUT   := ../src/main/resources/assets/ocriscv/natives/linux-aarch64/libocriscv_native.so
WIN_OUT   := ../src/main/resources/assets/ocriscv/natives/windows-x86_64/ocriscv_native.dll

JAVA_HOME_LINUX ?= $(if $(JAVA_HOME),$(JAVA_HOME),/usr/lib/jvm/java-25-openjdk)
CC_LINUX        ?= gcc
CFLAGS_COMMON   := -O3 -fomit-frame-pointer -fno-math-errno -std=c11 -Wall -Wextra

WIN_GCC         ?= x86_64-w64-mingw32-gcc
JAVA_HOME_WIN   ?= $(JAVA_HOME)

.PHONY: all linux windows verify clean

all: linux windows

# Never write AArch64 ELF files to the x86-64 resource directory.
HOST_ARCH := $(shell uname -m)
CC_AARCH64 ?= $(if $(filter aarch64 arm64,$(HOST_ARCH)),$(CC_LINUX),aarch64-linux-gnu-gcc)
.PHONY: linux-aarch64
linux: $(if $(filter aarch64 arm64,$(HOST_ARCH)),$(ARM_OUT),$(LINUX_OUT))
linux-aarch64: $(ARM_OUT)
$(ARM_OUT): src/h264_neon.h $(wildcard src/jit_a64_*.h) $(SRC) $(HDR) Makefile
	@mkdir -p $(dir $@)
	$(CC_AARCH64) $(CFLAGS_COMMON) -march=armv8-a -fPIC -shared -Wl,-z,defs \
		-I"$(JAVA_HOME_LINUX)/include" -I"$(JAVA_HOME_LINUX)/include/linux" \
		$(SRC) -lm -o $@


$(LINUX_OUT): $(SRC) $(HDR)
	@mkdir -p $(dir $(LINUX_OUT))
	$(CC_LINUX) $(CFLAGS_COMMON) -march=x86-64 -fPIC -shared \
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

clean:
	rm -f $(LINUX_OUT) $(WIN_OUT) $(ARM_OUT)

# Linux host-side differential test. No Forge/Gradle installation required.
.PHONY: test-jit
test-jit:
	@set -e; runner=$$(mktemp); trap 'rm -f "$$runner"' EXIT; \
	$(CC_LINUX) $(CFLAGS_COMMON) -I"$(JAVA_HOME_LINUX)/include" -I"$(JAVA_HOME_LINUX)/include/linux" \
		tests/jit_parity.c src/ocriscv_jit.c -lm -o "$$runner"; "$$runner"
