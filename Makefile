# OC-RISC-V Native RV64GC JNI Engine Makefile
# Builds portable x86_64 shared libraries for Linux (.so) and Windows (.dll).

SRC := src/ocriscv_native.c src/ocriscv_jit.c src/ocriscv_h264.c src/ocriscv_opus.c
HDR := src/ocriscv_native.h src/ocriscv_jit.h src/ocriscv_h264.h src/ocriscv_opus.h

LINUX_OUT := ../src/main/resources/assets/ocriscv/natives/linux-x86_64/libocriscv_native.so
WIN_OUT   := ../src/main/resources/assets/ocriscv/natives/windows-x86_64/ocriscv_native.dll

JAVA_HOME_LINUX ?= /usr/lib/jvm/java-25-openjdk
CC_LINUX        ?= gcc
CFLAGS_COMMON   := -O3 -fomit-frame-pointer -fno-math-errno -march=x86-64 -std=c11 -Wall -Wextra

WIN_GCC         ?= /mnt/c/Users/Lecoo/scoop/apps/gcc/current/bin/gcc.exe
JAVA_HOME_WIN   ?= D:/Program Files/Eclipse Adoptium/jdk-25.0.4.101-hotspot

.PHONY: all linux windows verify clean

all: linux windows

linux: $(LINUX_OUT)

$(LINUX_OUT): $(SRC) $(HDR)
	@mkdir -p $(dir $(LINUX_OUT))
	$(CC_LINUX) $(CFLAGS_COMMON) -fPIC -shared \
		-I"$(JAVA_HOME_LINUX)/include" \
		-I"$(JAVA_HOME_LINUX)/include/linux" \
		$(SRC) -lm -o $(LINUX_OUT)

windows: $(WIN_OUT)

$(WIN_OUT): $(SRC) $(HDR)
	@mkdir -p $(dir $(WIN_OUT))
	"$(WIN_GCC)" $(CFLAGS_COMMON) -shared -static -static-libgcc -Wl,--kill-at \
		-I"$(JAVA_HOME_WIN)/include" \
		-I"$(JAVA_HOME_WIN)/include/win32" \
		$(SRC) -lm -o $(WIN_OUT) </dev/null

verify: $(LINUX_OUT) $(WIN_OUT)
	file $(LINUX_OUT) $(WIN_OUT)
	nm -D --defined-only $(LINUX_OUT) | grep Java_com_ocriscv_cpu_NativeCpuBridge_

clean:
	rm -f $(LINUX_OUT) $(WIN_OUT)
