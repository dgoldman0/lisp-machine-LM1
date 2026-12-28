<!-- SPDX-FileCopyrightText: 2026 Daniel Goldman -->
<!-- SPDX-License-Identifier: CC-BY-4.0 -->
# LM-1 Runtime Strategy and Programming Model

**Spec ID:** LM1-SPEC-06  
**Revision:** 0.2  
**Date:** 2026-12-28

---

## 1. Scope

This document specifies the resident runtime strategy for the LM-1 Leviathan chiplet: how tasks, Desk sandbox jobs, Uroko computations, and managed-data garbage collection are scheduled across 2 clusters (16 tiles / 64 hardware threads), how capability enforcement and 64-bit wrapping integers integrate into compilation and execution, how private LPDDR4X/5 and MegaPad's shared heap are managed, and how the runtime boots and serves requests over the MegaPad host link.

## 2. Design Philosophy

The runtime runs in **Supervisor mode (`CTL_PRIV_MODE = 0`)** between dynamic languages (Lisp, Uroko, and sandboxed bytecode/compiled jobs) and the LM-1 ISA. Its responsibilities are:

1. **Map dynamic tasks onto 16 tiles / 64 hardware threads** without requiring application code to manage tiles, NoC endpoints, or memory homes explicitly.
2. **Keep fast paths in hardware** — the supervisor trap layer runs only on slow paths (IC misses, nursery chunk refills, extended-header out-of-nursery allocations, bignum promotion, capability faults).
3. **Enforce hardware isolation** — user tasks and sandbox jobs execute in **User/Capability mode (`CTL_PRIV_MODE = 1`)** using required Family 8 capabilities, hardware-checked `RAW_MASK` tracking, and bounded untraced raw stacks (`rsp`).
4. **Serve MegaPad reliably** — manage the shared heap (`MANAGED`), sandbox jobs, and borrowed tile work over the `CHIPCTRL` queues while keeping LM-1's private heaps isolated in `24.5 MiB` on-chip SRAM and `512 MiB` private LPDDR4X/5.

The runtime is written in a mixture of LM-1 assembly (bootstrap, trap vectors, `CTL.*` setup, GC hot paths) and Lisp/Uroko (scheduler policy, method lookup, shape interning, compiler).

## 3. Task Model: Actors, Sandbox Jobs, and Uroko Tasks

### 3.1 The Task

The fundamental unit of schedulable work is a **task**:

```
task = {
    closure: ref        ; entry closure (or sealed entry capability)
    args: ref           ; argument vector / read-only capability tuple
    continuation: ref   ; result mailbox or MegaPad reply descriptor
    priority: fixnum    ; scheduling priority
    affinity: fixnum    ; preferred tile/cluster (Cluster 0, Cluster 1, or -1 for any)
}
```

Tasks occupy 5 tagged words (40 bytes) in cluster shared SRAM work queues (`256 KiB` per cluster) and dispatch to tiles via hardware message queues (`Q0`–`Q3`).

### 3.2 Task Lifecycle

```
┌──────────┐   enqueue    ┌──────────┐   dispatch   ┌──────────┐
│ CREATED  │ ──────────►  │ QUEUED   │ ──────────►  │ RUNNING  │
└──────────┘              └──────────┘              └────┬─────┘
                                                        │
                               ┌────────────────────────┤
                               │                        │
                          result/error             suspend (link,
                               │                    GC, wait)
                               ▼                        │
                         ┌──────────┐              ┌────▼─────┐
                         │COMPLETED │              │SUSPENDED │
                         └──────────┘              └──────────┘
```

### 3.3 Task Creation

```lisp
;; Spawn a concurrent task
(spawn (lambda () (compute-something x y)))

;; Spawn with explicit tile/cluster affinity
(spawn-on tile-id (lambda () (local-work)))

;; Future: spawn and return a promise
(let ((f (future (expensive-computation))))
  ;; ... concurrent work ...
  (force f))
```

### 3.4 Actor Model Integration

```lisp
(defactor counter ((count 0))
  (:increment ()
    (setf count (+ count 1)))
  (:get-count ()
    count))

(let ((c (make-actor 'counter)))
  (send c :increment)
  (send c :increment)
  (ask c :get-count))  ; => 2
```

Actors map directly to hardware threads and their dedicated `16 KiB` hardware message queues (`4 × 512 × 64-bit`), guaranteeing sequential processing of actor-local state with FIFO message delivery across all 16 tiles (`0..15`).

### 3.5 Capability-Enforced Sandbox Jobs and Uroko Tasks

Desk sandbox jobs (`4` concurrent jobs × `~1.40 MiB` worst-case footprint = `~5.6 MiB`, fitting inside Cluster 0's `8 MiB` shared SRAM) and Uroko tasks (release plan decisions 27, 31, and 32) run in **User/Capability mode (`CTL_PRIV_MODE = 1`)** under hardware-enforced isolation:

1. **Lent, read-only inputs:** MegaPad passes shared inputs by handle, keeping those handles live until reply. Supervisor startup wraps each input in a read-only capability (`MKCAP` without `PERM_W`/`PERM_STORE_REF`; `NARROW` for sub-slices). Hardware read-only propagation ([05-memory-gc.md](05-memory-gc.md) § 12.8) guarantees the task cannot mutate any transitively reachable input object.
2. **Private bounded workspace:** Each job receives bounded capabilities for its own nursery/heap slices and hardware bounds (`CTL_RSP_BASE`/`CTL_RSP_LIMIT`) for its `8 KiB` untraced raw stack (`rsp`), enabling full 64-bit wrapping integer arithmetic without boxing or risking GC root corruption.
3. **No object escape:** Any store attempting to place a private reference into a shared object traps `TRAP_SHARED_STORE` ([05-memory-gc.md](05-memory-gc.md) § 4.5); the runtime refuses the store and terminates the task with an error. Any privileged instruction, out-of-bounds access, forged immediate ref, or write to a capability descriptor (`hdr-sub = 10001`) traps `TRAP_PRIVILEGE`, `TRAP_CAPABILITY_VIOLATION`, or `TRAP_NOT_REF`.
4. **Result publication:** On normal completion, the supervisor runtime copies the task's result subgraph into the shared heap (or output arena), writes the result reference into the handle slot MegaPad lent for it, and replies over the work queue. All private task objects then become garbage in LM-1's private heap.

---

## 4. Scheduler (2-Cluster Affinity and Work Stealing)

### 4.1 Two-Cluster Scheduling Topology

```
┌────────────────────────────────────────────────────────────────┐
│                  Chiplet Scheduler & Load Balancer             │
│         (Cluster 0 / Cluster 1 affinity, VC2 control)          │
├──────────────────────────────┬─────────────────────────────────┤
│     Cluster 0 (Tiles 0–7)    │      Cluster 1 (Tiles 8–15)     │
│  · Tile 0 Q0/Q1: MegaPad DBs │  · Overflow sandbox & search    │
│  · Managed-data GC service   │  · Private Lisp / Uroko jobs    │
│  · Desk sandbox & search     │  · Secondary consumers          │
│  · 256 KiB lent TACC area    │  · 256 KiB lent TACC area       │
└──────────────────────────────┴─────────────────────────────────┘
```

- **Cluster 0 (Tiles `0..7`, `32` hardware threads):** Primary host-facing cluster. Tile `0` handles MegaPad link doorbells on `Q0`/`Q1` and hosts the `CHIPCTRL` control loop. By default, Desk sandbox jobs, managed-data service/GC coordination, and interactive scored search run with **Cluster 0 affinity**, keeping their `TACC.STORE` score images 4–8 cycles away in Cluster 0's `256 KiB` lent tile-work partition and keeping all 4 concurrent maximum-size Desk sandbox jobs (`~5.6 MiB`) inside Cluster 0's `8 MiB` shared SRAM.
- **Cluster 1 (Tiles `8..15`, `32` hardware threads):** Absorbs overflow concurrency from heavy sandbox/search bursts, runs long-lived private symbolic/Uroko computations without contending on Cluster 0's crossbar, and provides ready headroom for additional downstream Leviathan consumers without fabric redesign. When idle, Cluster 1 can be clock- or power-gated ([04-soc.md](04-soc.md) § 11.1).

### 4.2 Work Stealing

When a tile's local queue empties:
1. **Intra-cluster steal:** Dequeue from the cluster's `256 KiB` shared-SRAM work queue.
2. **Inter-cluster steal:** Request work from the peer cluster across NoC VC0 (respecting affinity constraints so managed-data and `TACC.STORE`-bound tasks stay near their lent result ranges).
3. **Idle:** Park hardware threads and clock-gate the tile.

### 4.3 Affinity and Locality

The scheduler tracks tile affinity (objects hot in a tile's `96 KiB` hot-data SRAM), cluster affinity (Cluster 0 for MegaPad-bound managed-data/search/sandbox tasks; Cluster 1 for isolated symbolic/overflow tasks), and location directory entries in cluster shared SRAM.

### 4.4 Preemption and Safepoint Control

Tasks yield cooperatively at safepoints (`CALL*`, `RET`, `SEND`, `RECV`, backward branches, `TRAP_NURSERY_OVERFLOW`) when a per-thread reschedule flag or `nl = 0` is set. For uncooperative or runaway user tasks (such as sandbox jobs reaching instruction/wall-time caps), the supervisor forces a pause or halt on any local or remote thread (`0..63`) via `CTL_THREAD_CTRL` (`0x08`) over NoC VC2.

---

## 5. Method Dispatch

### 5.1 Overview

LM-1 supports generic function dispatch (CLOS-style) backed by hardware inline caches:

```
CALL.IC ──► IC hit? ──yes──► direct call to cached method
            │
            no (TRAP_IC_MISS)
            │
            ▼
    Supervisor method lookup (cluster 512 KiB method cache → CPL walk)
            │
            ▼
    IC.INSTALL (Supervisor only)
            │
            ▼
    ERET retries CALL.IC (now hits)
```

### 5.2 Shape System

Every object carries a 32-bit `shape_id` in its header. Shape descriptors (`hdr-sub = 01111`) live in cluster shared SRAM (`256 KiB` symbol/shape partition) and describe class, slot count, slot names, field types, and parent transitions. Shared record shapes registered by MegaPad via `SHAPE` are interned under persistent IDs inside `SHAPE_RANGE` ([05-memory-gc.md](05-memory-gc.md) § 12.6).

### 5.3 Dispatch Optimization Tiers

| Tier | Mechanism | Typical Latency | When |
|:----:|-----------|:---------------:|------|
| 1 | Per-core hardware IC (16-entry CAM or 64-entry 2-way SRAM) | `1–2` cycles (+ header on hint miss) | Monomorphic / low-polymorphic sites |
| 2 | Cluster shared-SRAM method cache (`512 KiB`) | `10–20` cycles | Moderate polymorphism, cold IC |
| 3 | Full CPL walk / megamorphic dispatch stub | `100–1000` cycles | First call, megamorphic sites, class redefinition |

Standard CLOS method combination (`:before`, `:after`, `:around`) compiles to an effective-method closure cached in Tiers 1–2.

---

## 6. Distributed Heap Management

### 6.1 Object Placement Policy

| Object Category | Placement | Rationale |
|-----------------|-----------|-----------|
| Short-lived temporaries, small cons/closures | Tile nursery (`256 KiB`, Gen 0) | 1-cycle bump allocation, tile-local collection |
| Surviving objects, active sandbox workspaces | Cluster shared SRAM (`6.25 MiB` old-gen/cluster, Gen 1) | Fast 4–8 cycle access, movement-engine collection |
| Long-lived private heaps, compiled code, persistent tables | Private LPDDR4X/5 (`512 MiB`, Gen 2) | Isolated `~6.4 GB/s` cold storage (`0x0004_0000_0000`+) |
| Large extended-header objects (`> 65,535` payload words) | Direct to Cluster SRAM, Private LPDDR, or Shared Heap | `ALLOCV` traps `TRAP_NURSERY_OVERFLOW`; runtime emits 2-word extended header in target memory |
| Shared managed data (`MANAGED`) | MegaPad lent external memory (`0x0000_0000_0000`+) | Readable by MegaPad cores; collected under holds (§ 12) |

### 6.2 Object Migration and Remote Access

Remote loads, narrow stores, and single-request atomics (`CAS.TAGGED`, `FAA`) across Cluster 0, Cluster 1, private LPDDR, and MegaPad lent memory operate transparently under per-home sequential consistency ([05-memory-gc.md](05-memory-gc.md) § 6), with 4-thread handover hiding NoC and DRAM latency. Frequently accessed remote objects may be migrated between clusters via 64-byte burst DMA and forwarding fixup as a runtime policy.

---

## 7. Compilation Strategy

### 7.1 Compiler Pipeline

Source (Lisp or Uroko) passes through reader → macro expansion → type/shape & raw-integer inference → CPS/ANF transform → LM-1 instruction selection (emitting tagged ops, `RAW_MASK`-tracked 64-bit wrapping ops, `PUSH.RAW`/`LDR.RAW`/`STR.RAW` spills, safepoints, and `ST` vs. `ST.WB`) → register allocation → 32-bit binary encoding ([07-encoding.md](07-encoding.md)).

### 7.2 Calling Convention

| Register / State | Usage |
|------------------|-------|
| `r0` | Return value (tagged with `RAW_MASK[0] = 0` for Lisp/Uroko calls; may hold raw 64-bit values with `RAW_MASK[0] = 1` in internal raw leaf helpers) |
| `r1`–`r6` | Argument registers (first 6 arguments; may carry tagged refs/fixnums or raw values with `RAW_MASK`) |
| `r7`–`r15` | Caller-saved temporaries (tagged or raw via `RAW_MASK`) |
| `r16`–`r24` | Callee-saved registers (saved onto `sp` or `rsp` according to `RAW_MASK`) |
| `r25` (`nl`) | Nursery chunk limit |
| `r26` (`np`) | Nursery bump pointer |
| `r27` (`tp`) | Thread/tile state pointer |
| `r28` (`lr`) | Link register |
| `r29` (`fp`) | Frame pointer (tagged stack) |
| `r30` (`sp`) | GC-traced tagged stack pointer |
| `r31` | Reserved / runtime scratch |
| `rsp` (`CTL_RSP`) | Untraced raw stack pointer (`8 KiB` default, hardware-bounded by `[rsp_base, rsp_limit)`) |

**Barrier rule:** Freshly allocated objects not yet published into reachable memory may be initialized with `ST`; all subsequent reference mutations use `ST.WB`, `ST.CAR`, or `ST.CDR`.

### 7.3 Optimization Opportunities

| Optimization | Mechanism | ISA Support |
|--------------|-----------|-------------|
| **Unboxed 64-bit wrapping integers** | Keep sandbox/numeric loop variables as full 64-bit raw values across GC safepoints without heap allocation | `RAW_MASK`, `ADD`–`MOD`, `AND`–`NOT`, `FIX.TAG`/`FIX.UNTAG`/`MOV`, `PUSH.RAW`/`POP.RAW`/`LDR.RAW`/`STR.RAW`/`ADJ.RSP` |
| **Inline dispatch** | Speculate monomorphic shape before direct call | `TST.SHAPE` + `CALL.DIRECT` |
| **Tail call elimination** | Reuse caller frame without stack growth | `TAILCALL.IC`, `TAILCALL.DIRECT` |
| **List traversal prefetch** | Hide cluster/LPDDR latency during pointer chasing | `PREFETCH.CDR`, `PREFETCH.REF` |

---

## 8. Debugging, Introspection, and Profiling

### 8.1 Introspection with `RAW_MASK` and `rsp`

All tagged memory, tagged stack frames (`sp`), and registers with `RAW_MASK[i] = 0` are directly introspectable as self-describing dynamic objects. The debugger reads `CTL_RAW_MASK` (`0x0A`) and `CTL_RSP` (`0x0B`) to display raw 64-bit registers and raw stack slots separately without misinterpreting them as heap pointers.

### 8.2 Interactive Evaluation and Host Console

Interactive REPL sessions (such as the Workshop Forth/Uroko console on Desk) send source expressions over MegaPad's `CHIPCTRL` queues; LM-1 compiles code into private LPDDR4X/5 or cluster SRAM, runs it inside capability-bounded tasks, and returns results to MegaPad for rendering in Desk.

### 8.3 Profiler

Hardware performance counters (`SYS_INFO 10`, counters `0..9` including `PERF_EXTMEM` shared-heap word traffic; [02-isa.md](02-isa.md) § 11.6) give cycle-accurate visibility into allocation rates, IC hit ratios, barrier filtering, movement-engine duty cycle, core memory stalls, and MegaPad link traffic.

---

## 9. Boot and Image Loading Over the MegaPad Link

LM-1 boots directly from MegaPad over the host link ([04-soc.md](04-soc.md) § 10):

1. **System image (`.lm1` / `LM1I`):** Contains compiled runtime code, built-in shape definitions (with fixed built-in shape IDs and `SHAPE_RANGE`), interned symbols, header templates, and relocation tables.
2. **Fetch:** MegaPad stages the image in read-only lent external memory (`BOOT_ADDR`, `BOOT_LEN`) alongside the `CHIPCTRL` control block (`BOOT_ARG`) and releases `RESET_HOLD`. `lm1_link_boot` bursts the image into Cluster 0 shared SRAM (`0x0002_1000_0000`) and/or private LPDDR4X/5 (`0x0004_0000_0000`).
3. **Hardware control initialization:** Cluster 0 Tile 0 Thread 0 executes in Supervisor mode, configuring hardware controls via `CTL.WR` (replacing legacy `TRAP 0x90..0x96` setup traps):
   - `CTL_TRAP_TABLE` (`0x00`), `CTL_TEMPLATE` (`0x01`), `CTL_CARD_BASE`/`CTL_CARD_SHIFT`/`CTL_GEN_BOUNDARY` (`0x02`–`0x04`), `CTL_QUEUE_BASE` (`0x05`)
   - `CTL_RSP_BASE`/`CTL_RSP_LIMIT` (`0x0C`–`0x0D`) for each thread's `8 KiB` untraced raw stack
   - `CTL_SHARED_BASE`/`CTL_SHARED_LIMIT` (`0x10`–`0x11`) as shared-heap blocks are granted
   - `CTL_LEND_BASE`/`CTL_LEND_LIMIT`/`CTL_LEND_COMMIT` (`0x12`–`0x14`) for lent `TACC.STORE` result areas
4. **Bringup & service offers:** Starts tiles `1..15` across Cluster 0 and Cluster 1 via `CTL_THREAD_ARG` (`0x07`) and `CTL_THREAD_START` (`0x06`), asserts `runtime_ready` in `CTL_LINK_STATUS` (`0x1B`), and posts `OFFER` and `LEND` entries on the `CHIPCTRL` control queue.

---

## 10. Host Interoperation and Foreign Pointers

MegaPad provides all host I/O, filesystems, networking, display updates, and SIMD/FP kernels through the host link ([04-soc.md](04-soc.md) § 8–§ 9):

- **Queue-based services:** The runtime exchanges 64-byte `CHIPCTRL` and function-pair queue entries with MegaPad (backed by lent external memory and coalescing doorbells on Cluster 0 Tile 0 `Q0`/`Q1`).
- **Foreign pointers (`hdr-sub = 01110`):** Hold opaque non-GC-traced identifiers (such as MegaPad lent-buffer addresses or registered tile-engine kernel handles) used by supervisor service code. User/capability code accesses host services only through sealed capabilities or supervisor runtime calls.

---

## 11. Chiplet Packaging and Multi-Chiplet Expansion

MegaPad's chiplet-port register window (`PORT_COUNT`; MegaPad's `docs/chiplet-link.md` § 1) supports attaching multiple chiplets on future boards, and LM-1's unified 48-bit address map reserves a `4 GiB` LPDDR aperture (`0x0004_0000_0000`–`0x0004_FFFF_FFFF`) above the standard `512 MiB` channel. Additional chiplets expose independent `OFFER` classes and disjoint MegaPad port windows without modifying the LM-1 ISA, host-link contract v1, or 2-cluster runtime architecture.

---

## 12. The Managed-Data Service

The runtime serves managed data for MegaPad ([05-memory-gc.md](05-memory-gc.md) § 12) as function class `MANAGED` (class `1`, specified in MegaPad's `docs/managed-data.md` § 9–§ 10):

1. **Starting:** After asserting `runtime_ready` via `CTL_LINK_STATUS`, the runtime sends `OFFER` for class `MANAGED` requesting the initial shared-heap block. Upon `ATTACH`, it installs the block in `CTL_SHARED_BASE`/`CTL_SHARED_LIMIT`, validates MegaPad's records, writes its reply block (hold word clear, time bounds, built-in shape IDs, `MOVE = NONE`, `SHAPE_RANGE`), and replies `OK`.
2. **Requests:** Serves `REGION`, `SHAPE`, and `COLLECT` on each core's queue pair, answering every `REGION` without a hold (including while awaiting window close). Issues `GROW` before free space runs dry, `RETURN` for emptied blocks, and `NOTICE` for overdue windows, corrupt data, or broken logs.
3. **Holds & burst engines:** Takes holds per [05-memory-gc.md](05-memory-gc.md) § 12.3 within `HOLD_LIMIT` and `HOLD_GAP`, driving cluster movement engines' 64-byte burst path across EP3 with mark bitmaps held in Cluster 0 SRAM / private LPDDR.
4. **Logs:** Drains MegaPad's store logs between holds and drains every log completely inside each hold before deciding liveness or moving objects.
5. **Shapes:** Interns each registered record kind (§ 5.2), enforces declared field kinds on LM-1 stores, and exposes records to Lisp and Uroko by kind.
6. **Capability-enforced tasks:** Wraps lent input handles as read-only capabilities via `MKCAP`/`NARROW`, runs Uroko/sandbox tasks in User/Capability mode (`CTL_PRIV_MODE = 1`), and publishes results into the shared heap and lent result handle slot (§ 3.5).
7. **Failure & orderly stop:** Reports corrupt data via `NOTICE` and `FAILED` while continuing private work; responds to `STOP_REQ` (`CTL_LINK_STATUS`) only between moves (`MOVE = FIXED`) before asserting `runtime_stopped`.
8. **Resume (stage 2/3):** On `ATTACH` with the resume flag, validates and adopts the stand-in's heap, installs its blocks in `CTL_SHARED_*`, takes the initial retirement hold, and rebuilds free space via background 64-byte burst marking into LM-1's on-chip / LPDDR mark bitmaps ([05-memory-gc.md](05-memory-gc.md) § 12.11).
