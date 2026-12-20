# Mounting AeroRV Back into `opencomputers-riscv` via Git Submodule

`AeroRV` was extracted from `opencomputers-riscv`'s `native/` directory via `git subtree split --prefix=native`, preserving 100% of original author commits and keeping every JNI symbol (`Java_*`), header (`include/ocriscv.h`), and Mod Makefile target (`make linux`, `make linux-aarch64`, `make windows`, `make verify`, `make test-jit`) intact.

As a result, `opencomputers-riscv` can replace its `native/` directory with `AeroRV` as a **drop-in Git Submodule** without modifying a single line of Java/Scala Mod source code.

## 1. Three-Command Migration in `opencomputers-riscv`

Inside a clean checkout of `opencomputers-riscv`:

```bash
git rm -r native
git submodule add https://github.com/<OWNER>/aerorv.git native
git commit -m "chore(native): link standalone AeroRV engine via git submodule"
```

When cloning `opencomputers-riscv` thereafter:

```bash
git clone --recurse-submodules https://github.com/Lone-Air/opencomputers-riscv.git
```

## 2. CI Workflow Notes (`.github/workflows/build.yml`)

1. Enable submodules in `actions/checkout@v4`:
   ```yaml
   - uses: actions/checkout@v4
     with:
       submodules: recursive
   ```
2. **Linux x86-64 & AArch64 CI**: Existing `make -C native -B linux test-jit JAVA_HOME_LINUX="$JAVA_HOME"` works identically with zero changes.
3. **Windows MinGW-w64 CI**: Instead of listing `native/src/.../*.c` manually in `build.yml`, delegate directly to `native/Makefile` so new subsystems (`src/sbi/*.c`, `-lws2_32`) are picked up automatically:
   ```bash
   make -C native -B windows WIN_GCC="$WIN_GCC" JAVA_HOME_WIN="$JAVA_HOME_WIN"
   ```
