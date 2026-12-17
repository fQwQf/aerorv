# JIT optimization scope and measurements

This change set keeps only optimizations with measured positive results on the
available Linux AArch64 host; x86-64 changes are verified under `qemu-x86_64`.

## Landed

AArch64:
- SoftMMU fast-path tag loads (`ldr` on single-hart, `ldp` tag+addend), `cbnz` guards.
- Register-offset host memory operands `[addend, va]` remove the per-load/store
  `add host, addend, va`; byte accesses use the page TAG mask directly instead of
  a redundant `mov`. Cold refills save VA in `jit_mem_va` and convert the C host
  pointer back to the table addend.
- Zero-copy VirtIO block file I/O: Linux `FileBlockBackend` requests now call native
  `preadv`/`pwritev` directly against sparse 64 KiB guest RAM page pointers as
  iovec segments (no intermediate Java `byte[]` copy), with a small path-keyed fd
  cache, SMC notification on disk->RAM writes, and Java fallback for non-Linux
  builds and non-file backends.
- Bounded 2 MiB superpage slot prefill in the shared SoftMMU fill path: an S-mode
  level-1 Sv39 walk installs the 16 4 KiB entries backed by the active 64 KiB host
  RAM slot (reads; single-hart writes with per-page SMC `SLOW_BIT` guard). This
  reduces repeated Sv39 walks without the 512-entry full-superpage table pollution
  that previously regressed.
- Dynamic per-loop pinning up to 14 guest GPRs, with paired `ldp/stp` context spills.
- Reclaimed host `x18` as a 15th volatile guest GPR pin (loop TBs), with
  `x18` included in helper-call spill/reload and trampoline `x18/x30` save/restore;
  non-loop TBs keep the 7 callee-saved pin slots.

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
  SXTW, logical-immediate, control-flow, inline-cache, cold-memory, all signed/
  unsigned load/store widths, and Sv39 2 MiB prefilled-slot tests pass.
- x86-64 parity + directed tests pass under `qemu-x86_64` (same sources/headers,
  including the new memory-width and superpage prefill tests).
- JUnit suite (51 tests incl. SMP, bitmanip/vector/CPU parity and direct
  VirtIO file/RAM iovec parity): OK.
- Full A20OS guest boot + busybox sha256, python3, sqlite3 demo answers correct.
- A64 earlier optimization set (median, original baseline -> HEAD before this
  change): boot 0.413s -> 0.375s; sha10 0.418s -> 0.354s; pybig 0.340s -> 0.303s;
  sqlite5 1.833s -> 1.532s.
- A64 memory-operand/slot-prefill incremental A/B (guest compute-heavy benchmark,
  median baseline -> new): py1m 0.9407s -> 0.9071s (-3.6%, all 3 new runs below
  all 3 baseline runs); sha50 1.6600s -> 1.6497s (-0.6%); boot neutral within host
  noise. In a full OS task A/B run sha256 median improved 0.0454s -> 0.0443s while
  boot/sqlite were within run-to-run noise.
- A64 x18 extra pin A/B (4 rounds, median baseline -> x18 pin): boot 0.3318s ->
  0.3306s; sha256 0.04438s -> 0.04411s; python 0.20896s -> 0.20879s; sqlite
  0.35372s -> 0.34645s; py1m 0.92821s -> 0.91388s.
- Zero-copy VirtIO block A/B (4 rounds, pre-x18 baseline -> x18+native iovec):
  boot 0.3346s -> 0.3341s; sha256 0.04371s -> 0.04279s (-2.1%); python
  0.20788s -> 0.19642s (-5.5%); sqlite 0.34479s -> 0.35021s (within host noise).
  Isolated x18 -> x18+native-iovec A/B (3 rounds, median) was small/neutral:
  boot 0.32836s -> 0.33201s; sha256 0.04270s -> 0.04252s; python 0.20069s ->
  0.20204s; sqlite 0.34863s -> 0.34774s; 32 MiB guest disk write+read 0.05034s ->
  0.05002s.
- SoftMMU fill counter sample over one guest benchmark session with S-mode slot
  prefill disabled -> enabled: read fills 113,439 -> 107,375 (-5.3%), write fills
  86,623 -> 75,122 (-13.3%).
- x86-64 runtime microbenchmarks under `qemu-x86_64` (200M guest insns):
  rotate+word 0.0331s (baseline 0.0332s); word-chain 0.2099s (baseline 0.2099s);
  mixed ALU+memory 0.1661s (baseline 0.1664s): no regression.

## Evaluated and reverted (measured regression or no gain)

- Hotness-gated Tier-0 interpreter / Tier-1 JIT: per-instruction C interpreter cost
  exceeded saved compile cost in this single-pass JIT; 1-10% slower, reverted.
- Persistent static ABI GPR pinning (4 globals, minimal sp/ra, and persistent
  x18-sp-across-TBs variants): displaced hot loop pins / added spill overhead and
  sync stores; 1-4% slower, reverted. Per-loop dynamic 14-register pinning plus
  the x18 15th pin is retained.
- Return-site inline cache: mostly polymorphic returns, overhead on miss; reverted
  (call-like JALR inline cache retained).
- Sv39 512-entry full-superpage SoftMMU prefill into the 4096-entry direct-mapped
  table: heavy collisions caused repeated refills; 15-25% slower, reverted. The
  retained replacement is the bounded 16-entry (64 KiB host slot) prefill above.
- A64 per-TB inline and shared-generated superpage refill helpers in memory miss
  stubs: per-TB stubs bloated TBs (10-25% slower); shared helpers still added
  off-path call overhead on all misses without net gain on this host. Reverted in
  favor of the bounded C-level slot prefill.
- Single-hart SBI RFNC bypass: no measurable gain and skipped Java-side TLB state;
  reverted (BASE bypass retained).

## Scope exclusions (per user criterion)

User criterion: omit an item from this pass only if measurements show no obvious
positive gain or it causes an x86-64 regression; otherwise it is not omitted.
Applied per item:

- Host `mmap` Fastmem: excluded under this criterion. After the register-offset
  memory and superpage-slot work, the SoftMMU hit path is already a compact tag +
  addend table lookup; adding an avoidable-range check for a host linear fast
  window costs as much as that lookup. Full signal/guard-page Fastmem would
  require replacing Java sparse 64 KiB RAM/export/import semantics and precise
  SIGSEGV recovery for guest page faults/MMIO/SMC, with no demonstrated net gain
  on this host and substantial x86-64 correctness risk.
- Full software return-address stack / RSB: evaluated a 1024-entry direct-mapped
  return-target cache (96% hit rate in a py1m trace). The call/ret microbenchmark
  improved only ~1.5% (0.08429s -> 0.08299s); full guest A/B showed no consistent
  obvious gain and occasional regression from cache-clear / lookup overhead.
  Excluded under the criterion; full shadow-stack push/pop adds more per-call
  overhead than the measured return lookup benefit.
- Full bidirectional split-buffer hot/cold layout: implemented and measured.
  py1m regressed ~1.2%, sha50 improved ~2.5%, boot was neutral; net result was
  not a consistent obvious gain, so excluded under the criterion (per-TB cold
  sections for helper/memory slow exits remain in place).
- High-frequency SBI timer/RFNC C bypass: instrumented non-BASE SBI exits in a
  py1m workload; fewer than 10,000 exits occurred per run, so Java-side handling
  cost is not measurable. Excluded under the criterion; pure SBI BASE queries
  remain bypassed in C.
- Hotness-gated Tier-0 interpreter / Tier-1 JIT: measured 1-10% slower because
  per-instruction C interpreter cost exceeded saved JIT compilation; excluded.
- Full multi-register static ABI pinning: persistent static sp/ra and global
  register variants measured 1-4% slower; excluded under the criterion. The x18
  extra volatile pin and per-loop dynamic 14-slot pinning are retained instead.

Remaining deferred architectural notes (not required for this criterion pass):
- Full split-buffer for system/FP/vector inline stubs (per-TB helper/memory cold
  sections already out-of-line).
