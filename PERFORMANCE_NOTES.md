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
- JUnit suite (50 tests incl. SMP, bitmanip/vector/CPU parity): OK.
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

## Deferred from this change set

No user confirmation of exclusion was obtained for the remaining items; the
large-page item was addressed by the bounded superpage slot prefill and the
register-pinning direction by the x18 extra pin above. These larger items remain
deferred because they require architectural changes outside a safe positive-gain
iteration or remain negative on this host:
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
