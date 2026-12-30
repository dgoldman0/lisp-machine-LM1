<!-- SPDX-FileCopyrightText: 2026 Daniel Goldman -->
<!-- SPDX-License-Identifier: CC-BY-4.0 -->
# LM-1 Core Microarchitecture

**Spec ID:** LM1-SPEC-03  
**Revision:** 0.2  
**Date:** 2026-12-28

---

## 1. Scope

This document specifies the microarchitecture of a single LM-1 DOP core — one implementation of the ISA contract in [02-isa.md](02-isa.md). The DOP core targets **compact tile area**, **deterministic bounded latency**, and **throughput across 4 hardware threads**, fitting 16 tiles (64 hardware threads) alongside `24.5 MiB` of on-chip SRAM inside the Leviathan chiplet budget.

## 2. Design Summary

| Parameter | Value | Rationale |
|-----------|-------|-----------|
| Pipeline order | In-order, non-speculative | Compact area; zero speculative side channels; latency hidden by FGMT |
| Reference execution model | Multi-cycle FGMT FSM (or 6-stage in-order pipeline) | Multi-cycle FSM keeps tile logic at `~153.5 kGE` while thread handover hides remote waits |
| Hardware threads | 4 per core | Hides 4–50+ cycle memory waits (`81%–92%` utilization) at low context cost |
| Register file | 32 × 64-bit per thread (`1 KiB` SRAM total) | Full ISA GPR set per hardware thread |
| Per-thread safety/raw state | `RAW_MASK` (32b), `rsp`/`rsp_base`/`rsp_limit`, `priv_mode`, cap cache | Enables required capability isolation and 64-bit wrapping integers without widening GPRs |
| Issue width | Single-issue | Keeps decode/issue compact (`~29` LUTs) |
| Instruction width | 32 bits fixed (`LI32` adds one trailing word) | Simplifies fetch and decode |
| Local SRAM | `512 KiB` tile-level SRAM ([04-soc.md](04-soc.md) § 4.2) | Single-port 64-bit SRAM for nursery, tagged/raw stacks, hot data, card table, scratch |
| Dedicated per-tile SRAM | `27 KiB` (`8 KiB` I-cache, `16 KiB` msg queues, `2 KiB` templates, `1 KiB` regfile) | Direct dedicated storage for core structures |
| D-Cache | None (SRAM-first) | Tile SRAM serves as primary store; uncached shared/LPDDR/link accesses preserve per-home sequential consistency ([05-memory-gc.md](05-memory-gc.md) § 6.1) |

## 3. Conceptual Pipeline Stages

Whether realized as a pipelined 6-stage core or as the RTL's multi-cycle state machine (`rtl/doc/03-core-pipeline.md`), every instruction passes through six logical phases:

```
┌───────┬───────┬───────┬───────┬───────┬───────┐
│ FETCH │DECODE │  TAG  │  EX   │  MEM  │  WB   │
│  (IF) │  (ID) │  (TG) │  (EX) │  (MA) │  (WB) │
└───────┴───────┴───────┴───────┴───────┴───────┘
```

### 3.1 Stage IF: Instruction Fetch

- Fetches one 32-bit instruction from the `8 KiB` direct-mapped I-cache (filling 64-byte lines from tile SRAM, cluster shared SRAM, or private LPDDR4X/5 on miss).
- **Thread selection:** Round-robin or priority selection among ready hardware threads; stalled threads are skipped immediately.
- Branch prediction: static (no dynamic branch predictor or speculative execution).

### 3.2 Stage ID: Instruction Decode

- Decodes the 6-bit opcode, format fields, and register indices.
- Reads source registers from the `1 KiB` register file and reads corresponding bits from the thread's `RAW_MASK`.
- For `CALL.IC` / `TAILCALL.IC`: starts the IC lookup keyed by `(pc, shape)`.

### 3.3 Stage TG: Tag, `RAW_MASK`, and Capability Check

This stage distinguishes the DOP core from a generic RISC core:

- **`RAW_MASK` and primary tag check:** Verifies that tagged/fixnum/ref operands have `RAW_MASK = 0` and the required primary tag; flags `TRAP_NOT_FIXNUM`, `TRAP_NOT_REF`, or `TRAP_NOT_CONS` on mismatch.
- **Privilege and capability validation:** Checks `priv_mode` for supervisor-only instructions and control registers (`TRAP_PRIVILEGE`). For memory and call targets, validates fast-path ref bits `[63:61]` (`CAP_R`, `CAP_W`, `CAP_BOUNDED`), probes the per-thread capability descriptor cache when `CAP_BOUNDED = 1`, verifies permission bits and unsealed status, and flags `TRAP_CAPABILITY_VIOLATION` on failure.
- **IC probe completion:** Resolves `CALL.IC` hit/miss by the end of TG.
- **Ref metadata extraction:** Extracts the 48-bit address `[50:3]`, shape hint `[58:51]`, and generation bits `[60:59]`.

### 3.4 Stage EX: Execute

- **ALU operations:** Tagged fixnum add/sub/mul/div (using one shared 64×64 signed multiplier, 16 DSP48E1 equivalent), raw 64-bit wrapping arithmetic/bitwise ops, `FIX.TAG`/`FIX.UNTAG`/`MOV`, and comparisons.
- **Address and bounds calculation:** Computes field addresses (accounting for `+8`-byte extended-header offset when Word 0 `hdr-sub == 11111`), checks capability `[base_offset, base_offset + length)` bounds, and checks raw-stack accesses against `[rsp_base, rsp_limit)`.
- **Nursery bump check:** For `ALLOC*`, computes `np + total_bytes` against `nl` and prepares 1-word or 2-word extended header writes.
- **Control registers & branches:** Executes `CTL.RD`/`CTL.WR` validation and branch target resolution.

### 3.5 Stage MA: Memory Access

- **Loads:** Issues reads to tile SRAM (`1` cycle), cluster shared SRAM (`4–8` cycles), private LPDDR4X/5 (via NoC EP2), or MegaPad lent memory (via NoC EP3 / Host Link). For tagged loads from MegaPad's shared heap, validates returned refs against `CTL_SHARED_BASE`/`CTL_SHARED_LIMIT` (`TRAP_SHARED_REF`) and propagates read-only status (`CAP_W = 0`) when the container capability lacks `PERM_W`.
- **Stores & write barrier:** Forbids mutator stores to `hdr-sub = 10001` capability descriptors. For stores into shared-heap addresses, verifies shared-heap closure (`TRAP_SHARED_STORE`) and zeroes bits `[63:51]`. For `ST.WB`, `ST.CAR`, `ST.CDR`, and `CAS.TAGGED`, filters non-ref and same-generation stores and emits a byte card mark on cross-generation ref stores.
- **Queue and engine ops:** Routes `SEND`/`RECV`/`TRY.RECV` to the tile's `16 KiB` hardware message queues (or over the cluster router / NoC for tiles `0..15`), and enqueues Family 7 descriptors to cluster movement engines.

### 3.6 Stage WB: Write-Back

- Writes destination registers and updates `RAW_MASK[Rd]` according to [02-isa.md](02-isa.md) § 2.5 (including user-mode immediate anti-forgery for `LI`/`LUI`/`LI32`).
- Commits `pc`, `np`, `sp`, or `rsp` updates and increments `INSTRET`.

## 4. Fine-Grained Multithreading (FGMT)

### 4.1 Thread Scheduling

Each core maintains **4 hardware thread contexts**, each containing:

- 32 GPRs (`r0`–`r31`, including aliases `nl`, `np`, `tp`, `lr`, `fp`, `sp`)
- `pc`, `RAW_MASK`, `rsp`, `rsp_base`, `rsp_limit`, `priv_mode`
- Thread state (running, parked on memory/queue wait, safepoint-paused, halted)
- Trap state (`CTL_TRAP_TABLE`, saved PC, saved privilege mode, trap cause)

At reset, Cluster 0 Tile 0 Thread 0 alone starts running (in Supervisor mode) once `lm1_link_boot` completes; all other threads and tiles start halted and are brought up via `CTL_THREAD_START` / `CTL_THREAD_ARG` (local or over NoC VC2; deprecated compatibility alias `TRAP 0x96` for local threads).

| Policy | Description | When |
|--------|-------------|------|
| **Round-robin** | Rotation among ready threads | Default |
| **Priority** | Higher-priority threads (GC coordination, link service) run first | When GC or link interrupt is active |
| **Stall-skip** | Threads parked on memory, empty `RECV`, or `AWAIT.ENGINE` are skipped | Always |

### 4.2 Latency Hiding and Thread Handover

When a thread issues a remote access — to cluster shared SRAM (`4–8` cycles), the other cluster, private LPDDR4X/5 (`~50+` cycles), or MegaPad lent memory across the host link — and another hardware thread is ready, the waiting thread parks its instruction state in `parked_ctx` and yields the core immediately (`lm1` commit `43539a1`). Once the home controller answers, the parked thread resumes from its parked state. Each thread keeps at most one remote access in flight, so a tile's four threads keep up to four remote accesses overlapped while maintaining per-home sequential consistency ([05-memory-gc.md](05-memory-gc.md) § 6.1).

Under 4–50 cycle waits, this 4-thread handover lifts core utilization from `2%` (single blocking thread at 50 cycles) to **`81%–92%`** at a synthesized cost of `+27.0 kGE` per tile (`+1,931` LUTs and `+3,219` FFs in `lm1_control`).

### 4.3 Context Size

Per-thread register storage is `32 × 8 = 256` bytes (`1 KiB` total across 4 threads in `lm1_regfile`), plus control, trap, `RAW_MASK`, `rsp` bounds, and `parked_ctx` state held in `lm1_control`.

### 4.4 Hard QoS, Single-Thread 1-IPC Rule, and Self-Test Ownership

This subsection settles the architectural policy questions raised against MegaPad's design rules (the March question and Decision 37):

1. **Hard QoS: ADOPTED.** LM-1 enforces bounded, non-starving QoS end-to-end across its cluster crossbars, 4-endpoint 3-virtual-channel NoC, LPDDR4X/5 controller ([04-soc.md](04-soc.md) § 5.4, § 6.2, § 7.1), and MegaPad's `mp64_extmem_arb` host-link path. GC traffic (VC1) and control/safepoint/doorbell traffic (VC2) receive guaranteed arbitration slots and cannot be starved by mutator traffic (VC0).
2. **Single-thread 1-IPC rule: NOT ADOPTED.** Unlike MegaPad's scalar cores, LM-1's DOP cores retain **multi-cycle FGMT** (4 hardware threads per tile). Adopting a strict single-thread 1-IPC pipeline would add full forwarding networks, multi-ported SRAMs, and deeper pipeline registers for pointer-chasing workloads that stall on cluster SRAM, LPDDR, and link latency anyway. Keeping multi-cycle FGMT preserves compact tile logic (**`~133.3 kGE`/tile** with the shared single-multiplier ALU and 64-entry 2-way SRAM IC table; `153.5 kGE` with a 16-entry CAM), achieves **`81%–92%` core utilization** across 4–50 cycle waits through `43539a1` thread handover, and maintains bounded, deterministic cycle costs per instruction class with zero speculative side channels.
3. **Self-test ownership (Decision 37):** Each chiplet tests itself. LM-1 implements its own hardware Built-In Self-Test (BIST) triggered via the MegaPad link sideband or supervisor `CTL_BIST_CMD` (`0x1C`), validating tile SRAMs, cluster SRAMs, crossbars, NoC paths, and LPDDR connectivity, and returning aggregated pass/fail status to MegaPad via sideband and `CTL_BIST_STATUS` (`0x1D`) ([04-soc.md](04-soc.md) § 9.3).

## 5. Special Functional Units

### 5.1 Tag and Capability Unit

Combinational and small-cache logic executing in TG/EX:

- Primary tag extraction (`[2:0]`) and `RAW_MASK` gating
- Ref metadata decoding (`[50:3]` address, `[58:51]` shape hint, `[60:59]` generation, `[63:61]` `CAP_R`/`CAP_W`/`CAP_BOUNDED`)
- Per-thread **capability descriptor cache** (4–8 entries holding resolved `[target_ref, base_offset, length, perms_and_seal_type]` for recently accessed `hdr-sub = 10001` objects; invalidated on GC safepoints/holds)
- Bounds comparator, 5-bit permission check, sealed-capability gate, read-only propagation, and user-mode immediate anti-forgery

### 5.2 Inline-Cache (IC) Unit

A compact associative cache shared across the core's 4 threads and probed on `CALL.IC` and `TAILCALL.IC`. Synthesis in the D8 sizing study showed that a 64-entry flip-flop CAM costs `98.4 kGE`/tile (`10,310` FFs), whereas compact sizing keeps IC logic small:

| Configuration | Area Cost | Lookup | Notes |
|---------------|-----------|--------|-------|
| **64-entry 2-way set-associative SRAM table** (implemented in `rtl/core/lm1_ic_table.sv`) | `4.0 kGE` (`263` FFs) + `1.25 KiB` SRAM | 1 cycle (sync read) | Preserves 64-entry capacity with 2-cycle probe+write install and per-set LRU |
| **16-entry fully associative CAM** (D8 alternative) | `24.1 kGE` (`2,580` FFs) | 1 cycle | `4×` smaller than 64-entry FF CAM |

Each entry stores `call site` (up to 64b; 48b architectural), `shape` (32b), `code_entry` (up to 64b; 48b architectural), and `valid` (1b in resettable FF mask). Replacement uses per-set 1-bit LRU. An implementation MAY support megamorphic callsite-only entries pointing to a runtime dispatch stub.

### 5.3 Nursery Allocator

Integrated into EX and MA using each thread's `np` and `nl` registers plus a comparator. For `ALLOC`, `ALLOC.CONS`, `ALLOC.CLOSURE`, and `ALLOCV` with `size ≤ 65,535`, writes the 1-word header from the `2 KiB` fast header-template table (`256 × 64b`, `lm1_tmpl_table`), zeroes payload words, and advances `np`. For `ALLOCV` with `size > 65,535`, prepares the 2-word extended header (trapping `TRAP_NURSERY_OVERFLOW` whenever the allocation exceeds `nl - np` so the runtime places it in cluster SRAM, LPDDR, or the shared heap).

### 5.4 Write-Barrier and Shared-Heap Guard Logic

Integrated into MA's store and load paths:

1. **Shared-heap range check:** Compares effective addresses against `CTL_SHARED_BASE`/`CTL_SHARED_LIMIT` slots. Loads from shared heap yielding out-of-range refs trap `TRAP_SHARED_REF`; stores into shared objects reject non-shared refs (`TRAP_SHARED_STORE`) and clear ref bits `[63:51]`.
2. **Barrier filtering:** Skips non-refs and same-generation stores; computes `(addr - CTL_CARD_BASE) >> CTL_CARD_SHIFT` on old→young stores and issues a byte card mark (`0xFF`).

### 5.5 Stack Cache *(OPTIONAL)*

An optional 8–16 entry per-thread hardware cache (`1–2 KiB` per core) for tagged-stack (`sp`) pushes/pops and call frames. Untraced raw-stack (`rsp`) instructions check `[rsp_base, rsp_limit)` directly against tile local SRAM.

### 5.6 Hardware Control Register File

Implements `CTL.RD` and `CTL.WR` (`0x00`–`0x1D`; [02-isa.md](02-isa.md) § 11.6), enforcing privilege levels, routing local controls to tile structures (`lm1_tmpl_table`, `lm1_lsu`, thread FSM) and cluster/chiplet controls (`CTL_THREAD_START`, `CTL_THREAD_CTRL`, `CTL_LEND_*`, `CTL_LINK_STATUS`, `CTL_BIST_*`) over the cluster control bus and NoC VC2.

## 6. Exceptions and Traps

### 6.1 Trap Entry

When a trap triggers in TG, EX, or MA:

1. The faulting instruction and any younger in-flight operations for that thread are squashed (no architectural state modified).
2. The thread saves its PC (faulting PC for faults; next PC for explicit `TRAP`), trap cause, and current `priv_mode`.
3. `priv_mode` switches to `0` (Supervisor).
4. The core loads the handler address from `CTL_TRAP_TABLE + cause × 8` and branches to it.

If `CTL_TRAP_TABLE` is zero or the selected table entry is zero, the faulting thread halts with `trap_pc` and `trap_cause` recorded. If a second trap occurs while the thread is already inside a trap handler (`in_trap = 1`), the core halts only the faulting thread fail-closed without re-entering trap dispatch and without overwriting the original `trap_pc`, `trap_cause`, or `saved_priv_mode`.

### 6.2 Trap Latency

From trap detection to first handler instruction: **3 cycles** (pipeline squash + vector fetch) in the architectural timing model.

### 6.3 Return from Trap

`ERET` restores `pc` to the saved PC and restores the saved `priv_mode`. A fault saves the faulting instruction's PC so `ERET` retries it once the handler resolves the condition (for example, refilling the nursery or installing an IC entry). An explicit `TRAP` saves the next instruction's PC.

`ERET.NEXT` resumes at saved PC + 4 and restores the saved `priv_mode`, used when a handler emulates the faulting instruction itself (such as generic arithmetic on non-fixnums, bignum promotion, or out-of-nursery extended-header allocation) and writes the result directly into `Rd`. Executing `ERET` or `ERET.NEXT` outside a trap handler traps `TRAP_UNIMPLEMENTED`. A supervisor handler that aborts and unwinds a trapped task rather than returning to `trap_pc` clears `in_trap` cleanly by writing `CTL_PRIV_MODE` (`0x09`, `0` to continue in Supervisor or `1` to enter User mode).

## 7. Core Area Budget (D8 RTL-Synthesized)

Area figures come from Yosys 0.33 / `sv2v` ASIC NAND2 and Xilinx 7-series RTL synthesis of LM-1's checked-in portable RTL (`fantasy-engine/dev/d8-sizing-study.md` § 2.2), incorporating both Part 8e cleanups landed in `rtl/core/`: sharing one signed 64×64→128 multiplier in `lm1_alu.sv` (`46`→`16` DSP48E1, saving `61.2 kGE`/tile) and replacing the 64-entry flip-flop CAM in `lm1_ic_table.sv` with a 64-entry 2-way set-associative `lm1_sram_sp` table (`98.4`→`4.0 kGE` logic + `1.25 KiB` SRAM, saving `94.4 kGE`/tile).

| Tile Logic Block | Est. Logic (kGE) | Dedicated SRAM | Notes |
|------------------|---:|---:|-------|
| `lm1_control` (with 4-thread `parked_ctx` handover) | `69.1` | — | Includes `+27.0 kGE` handover delta (`43539a1`) |
| `lm1_alu` (shared 64×64 signed multiplier) | `43.2` | — | Single multiplier (`16` DSP48E1 eq.) |
| `lm1_ic_table` (64-entry 2-way `lm1_sram_sp` table) | `4.0` | `1.25 KiB` | Direct NAND2 (`2,452` comb GE + `263` DFF); down from `98.4 kGE` FF CAM |
| `lm1_lsu` (direct NAND2 + DFF) | `8.2` | — | Barrier, shared-heap & cap checks |
| `lm1_perf_counters` | `4.3` | — | 9–10 × 64-bit counters |
| `lm1_msg_queue` | `2.1` | `16 KiB` | 4 queues × 512 × 64-bit |
| `lm1_icache` | `1.3` | `8 KiB` | Direct-mapped I-cache |
| `lm1_regfile`, `lm1_branch`, `lm1_tmpl_table`, `lm1_decoder` | `1.2` | `3 KiB` | `1 KiB` regfile + `2 KiB` 256-entry templates |
| **Single DOP tile total (cleaned)** | **`133.3`** | **`28.25 KiB`** | **`-53.9%` logic vs. `288.9 kGE` uncleaned baseline** |

Placed logic area per tile (`133.3 kGE` at `1.5` / `6.5` / `28.0 MGE/mm²` placed density) is `~0.089 mm²` at 28 nm, `~0.021 mm²` at 12 nm, and `~0.0048 mm²` at 5 nm — core logic is a small fraction of chiplet area, which is governed by the `24.5 MiB` on-chip SRAM and the LPDDR4X/5 and UCIe PHYs. Full Leviathan chiplet die area (`2` clusters × `8` tiles) is `~12.5 mm²` at 5 nm, `~33.5 mm²` at 12 nm, and `~83.1 mm²` at 28 nm (`2.41×–2.71×` MegaPad; [04-soc.md](04-soc.md) § 12.2).

Longest pre-techmap combinational paths (`lm1_lsu` 30 LUT6 levels, `lm1_crossbar` 32 levels) match MegaPad's `mp64_bus` (34 levels), enabling LM-1 to clock at or well above MegaPad's `100 MHz` system clock (`100–300 MHz` at 28 nm, `0.5–1.0 GHz` at 12 nm / 5 nm).

## 8. Power Considerations

- **Clock gating:** Halted or idle thread contexts and idle tiles are clock-gated.
- **No speculative execution:** The in-order, non-speculative core avoids the dynamic power of reorder buffers, speculative wakeups, and squash recovery.
- **Frequency matching:** Running LM-1 at 2×–5× MegaPad's `100 MHz` clock hides multi-cycle instruction latency within modest chiplet power envelopes.

## 9. Core-Tile Interface

The DOP core connects to its tile and cluster via:

| Interface | Width | Description |
|-----------|:-----:|-------------|
| Local SRAM port | 64-bit (+ 8-bit BE) | Single-cycle access to `512 KiB` tile local SRAM |
| Cluster crossbar port | 64-bit (+ 8-bit BE) | Access to `8 MiB` cluster shared SRAM, NoC (remote cluster, LPDDR, MegaPad link), and per-home atomics |
| I-Cache fill port | 64-bit / 64-byte burst | Line fills from tile SRAM, cluster shared SRAM, or private LPDDR4X/5 |
| Queue port | 64-bit | Local and routed `SEND`/`RECV`/`TRY.RECV` across tiles `0..15` |
| Movement-engine / DMA command port | Command | Supervisor `ENQ.*` and tile DMA requests |
| Control / interrupt interface | Control bus | `CTL.RD`/`CTL.WR` cluster/NoC VC2 control, BIST, doorbells, timers |

Tile and cluster integration are detailed in [04-soc.md](04-soc.md).
