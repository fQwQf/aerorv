# JIT optimization scope and measurements

This change set keeps only optimizations with measured positive results on the
available Linux AArch64 host; x86-64 changes are verified under `qemu-x86_64`.

## Landed

AArch64:
- SoftMMU fast-path tag loads (`ldr` on single-hart, `ldp` tag+addend), `cbnz` guards.
- Dynamic per-loop pinning up to 14 guest GPRs, with paired `ldp/stp` context spills.
- Barrel-shifter shift+ALU fusion, 3-insn rotate fusion to `ror`, direct immediate
  shifts, LUI+ADDIW folding, AUIPC+JALR direct chaining, logical bitmask immediates/MVN,
  and backward `need_upper32` analysis to omit redundant `sxtw`.
- Persistent guest PC in host `x21` across chained/indirect TB transitions.
- Larger A64 TBs (255 insns), non-loop pinning threshold.
- Batched, minimal-range D-cache clean / I-cache invalidate per JIT entry.
- Per-call-site monomorphic inline cache for call-like JALR (returns keep L1 lookup).
- Per-TB cold sections for helper slow exits and memory miss/refill/slow stubs
  (hot memory path falls through on TLB hit).
- Native C-level SBI BASE query bypass.

Shared / x86-64:
- Backward upper-32 analysis omitting redundant `movsxd` after 32-bit ops.
- Rotate macro-op fusion to a single `ror` on x86-64.
- Native SBI BASE bypass is shared.

## Verification and measurements

- AArch64 `make -C native test-jit`: 196608 random instructions + directed fusion,
  SXTW, logical-immediate, control-flow, inline-cache and cold-memory tests pass.
- x86-64 parity + directed tests pass under `qemu-x86_64` (same sources/headers).
- JUnit suite (44 tests incl. SMP, bitmanip/vector/CPU parity): OK.
- Full A20OS guest boot + busybox sha256, python3, sqlite3 demo answers correct.
- A64 benchmark (median, baseline -> final): boot 0.413s -> 0.375s; sha10 0.418s ->
  0.354s; pybig 0.340s -> 0.303s; sqlite5 1.833s -> 1.532s.
- x86-64 runtime microbenchmarks under `qemu-x86_64` (200M guest insns):
  rotate+word 0.0492s -> 0.0332s (-32.5%); word-chain 0.2193s -> 0.2099s (-4.3%);
  mixed ALU+memory 0.1666s -> 0.1664s (-0.1%, no regression).

## Evaluated and reverted (measured regression or no gain)

- Hotness-gated Tier-0 interpreter / Tier-1 JIT: per-instruction C interpreter cost
  exceeded saved compile cost in this single-pass JIT; 1-10% slower, reverted.
- Persistent static ABI GPR pinning (4 globals and minimal sp/ra variant): displaced
  hot loop pins / added spill overhead; 1-4% slower, reverted. Per-loop dynamic
  14-register pinning is retained.
- Return-site inline cache: mostly polymorphic returns, overhead on miss; reverted
  (call-like JALR inline cache retained).
- Sv39 large-page SoftMMU prefill into the 4096-entry direct-mapped table: heavy
  collisions caused repeated 512-entry refills; 15-25% slower, reverted.
- Single-hart SBI RFNC bypass: no measurable gain and skipped Java-side TLB state;
  reverted (BASE bypass retained).

## Deferred from this change set

These larger items were not implemented because they require architectural
changes outside a safe positive-gain iteration or remain negative on this host:
- Host `mmap` Fastmem (would require replacing sparse 64 KiB RAM pages, Java-side
  sparse RAM export/import/zeroing semantics, and signal/guard-page handling).
- Full software return-address stack / hardware RSB prediction (requires maintaining
  a shadow stack across all direct and indirect calls).
- Full split-buffer code layout for all cold stubs (helper/memory slow exits are now
  out-of-line per TB; system/FP/vector stubs remain inline).
- High-frequency SBI timer/RFNC C bypass (needs Java `ClintDevice` timer state sync
  protocol changes); only pure BASE queries are handled natively.
- Zero-copy `iovec` VirtIO block I/O (requires Java backend/native RAM protocol
  integration and file descriptor ownership changes).
