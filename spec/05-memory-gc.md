<!-- SPDX-FileCopyrightText: 2026 Daniel Goldman -->
<!-- SPDX-License-Identifier: CC-BY-4.0 -->
# LM-1 Memory Model, GC Invariants, and Barrier Protocol

**Spec ID:** LM1-SPEC-05  
**Revision:** 0.2  
**Date:** 2026-12-28

---

## 1. Scope

This document specifies the memory model, garbage collection invariants, write-barrier protocol, and GC algorithmic framework for the LM-1 chiplet. These are ISA-level contracts that every conforming implementation MUST uphold regardless of the specific GC policy selected by the runtime.

## 2. Memory Hierarchy from the GC Perspective

```
┌──────────────────────────────────────────────────────────────────────┐
│                         GC View of Memory                            │
│                                                                      │
│  ┌──────────────┐  ┌──────────────┐  ┌──────────────┐ ┌───────────┐  │
│  │   Nursery    │  │   Old-Gen    │  │  Cold Heap   │ │  Shared   │  │
│  │  (per-tile)  │  │ (per-cluster)│  │   (LPDDR)    │ │   Heap    │  │
│  │              │  │              │  │              │ │ (MegaPad) │  │
│  │ Gen 0        │  │ Gen 1        │  │ Gen 2        │ │ Managed   │  │
│  │ Bump alloc   │  │ Copy-compact │  │ Mark-compact │ │ Young/Old │  │
│  │ Copy-collect │  │              │  │              │ │ Hold GC   │  │
│  └──────┬───────┘  └──────┬───────┘  └──────┬───────┘ └─────┬─────┘  │
│         │                 │                 │               │        │
│    Tile SRAM        Cluster SRAM     Private LPDDR    MegaPad Lent   │
│  (512 KiB × 16)    (8 MiB DP × 2)   (512 MiB, EP2)   (0x0..0xFFFF…)  │
└──────────────────────────────────────────────────────────────────────┘
```

### 2.1 Generation Boundaries

| Generation | Location | Size (Production Chiplet) | Collection Strategy |
|:----------:|----------|:-------------------------:|---------------------|
| **Gen 0** (Nursery) | Tile local SRAM (`512 KiB`/tile) | `256 KiB` / tile (`64 KiB`/thread avg) | Copying (stop-the-tile evacuate to Gen 1) |
| **Gen 1** (Old-Gen) | Cluster shared SRAM (`8 MiB` DP/cluster) | `6.25 MiB` / cluster (`12.5 MiB` across 2 clusters) | Concurrent mark-copy via movement engines, or promote to Gen 2 |
| **Gen 2** (Cold Heap) | Private LPDDR4X/5 (`0x0004_0000_0000`+) | `512 MiB` standard (up to `4 GiB` aperture) | Incremental mark-compact / sweep |
| **Shared Heap** (§ 12) | MegaPad lent external memory (`0x0000_0000_0000`+) | Dynamic blocks granted via `GROW` | Independent young/old hold-coordinated collector; mark bitmaps stored inside LM-1 cluster SRAM / LPDDR |

## 3. Fundamental GC Invariants

These are the rules the **hardware** enforces and the **runtime** relies upon.

### Invariant 1: Precise Pointer Identification

> **Every traced word in the heap, every word on the tagged stack (`sp`), and every register with `RAW_MASK[i] = 0` is classified directly as a pointer or non-pointer by inspecting its primary tag bits.**

The collector never performs conservative scanning. Untyped 64-bit bit patterns are kept explicitly outside the traced domain:

- **Registers:** `r[i]` is skipped during root scanning whenever `RAW_MASK[i] = 1` ([01-object-model.md](01-object-model.md) § 3.7).
- **Raw stack:** The hardware-bounded untraced raw stack (`[rsp_base, rsp_limit)`) is never scanned; the tagged stack (`sp`) contains 100% tagged words.
- **Raw heap words:** Scanning, copying, and fixup walk objects by their headers (1-word or 2-word extended) and never interpret raw words as references: bytes of bytevectors/strings after length, bignum limbs, double-float bits, foreign pointers, record raw tail words after `t` tagged fields, and capability descriptor words 1–3 (`hdr-sub = 10001`, where word 0 `target_ref` is traced and words 1–3 are raw).

### Invariant 2: Object Header Integrity

> **Every live heap object starts with a valid 1-word header (`tag = 111`, `size ≤ 65,535`), a valid 2-word extended header (`hdr-sub = 11111`, `size = 0xFFFF`, Word 1 `tag = 111` holding actual subtype and 48-bit `extended_size`), or a forwarding pointer (`GC bits = 0xFF`) during GC.**

This allows both software collectors and hardware movement engines to walk every heap region linearly and determine object sizes and pointer layouts.

### Invariant 3: Write Barrier Coverage

> **Every store of a ref into a heap object field that is already reachable MUST use `ST.WB` (or `ST.CAR`, `ST.CDR`, or `CAS.TAGGED`).**

Unbarriered `ST` is permitted only for initializing a freshly allocated, not-yet-reachable object, storing non-ref values, or writing to stack locations (scanned as roots). All mutator stores (`ST`, `ST.WB`, `ST.CAR`, `ST.CDR`, `CAS.TAGGED`) also enforce capability write/store-ref permissions and forbid writes to `hdr-sub = 10001` capability descriptors. MegaPad logs its reference stores into shared objects, and LM-1's collector replays those logs through the barrier (§ 12.4).

### Invariant 4: Nursery Isolation

> **A nursery object is reachable only from nursery-local refs, stack roots, register roots, or recorded cross-generation cards / remembered sets.**

The shared heap's young objects (§ 12) obey the same rule: an old shared object refers to a young one only where a card, remembered-set entry, or MegaPad store-log entry records it, and the collector replays every logged entry before collecting.

### Invariant 5: Forwarding Pointer Protocol

> **When GC moves an object, a forwarding pointer (`GC bits = 0xFF`) MUST be installed at Word 0 of the old location, and all references to it resolved before mutators resume.**

MegaPad's code never follows forwarding pointers: LM-1 moves shared objects only inside a hold while MegaPad cores are excluded, and resolves every handle slot and shared reference before ending the hold (§ 12.3).

### Invariant 6: GC-Safe Points

> **All trap entries (except `TRAP_NURSERY_OVERFLOW` before chunk refill) are GC-safe points where the runtime may run collection before returning.**

All live heap references must reside in registers with `RAW_MASK = 0` or on `sp` at safepoints; compilers MUST NOT hold untagged derived heap pointers across safepoints.

### Invariant 7: Shared Closure

> **No object in the shared heap refers to an object outside it.**

Because MegaPad cores cannot read LM-1's tile SRAM, cluster SRAM, or private LPDDR, every object reachable from MegaPad MUST lie inside the shared-heap ranges (`CTL_SHARED_BASE`/`CTL_SHARED_LIMIT`). Hardware store checks (§ 4.5) enforce this invariant.

---

## 4. Write Barrier Protocol

### 4.1 Barrier Semantics

When `ST.WB Rs, #field, Rt` executes:

```
store(payload_base(Rs) + field * 8, Rt)

if is_ref(Rt):
    src_gen = generation(Rs)    // from ref metadata or CTL_GEN_BOUNDARY
    dst_gen = generation(Rt)
    if dst_gen < src_gen:       // old-to-young cross-generation pointer
        card_mark(effective_addr(Rs))
```

### 4.2 Card Table Structure

Hardware computes card indices using `CTL_CARD_BASE` (`0x02`) and `CTL_CARD_SHIFT` (`0x03`, reset `6` = 64-byte cards):

```
card_index = (store_address - CTL_CARD_BASE) >> CTL_CARD_SHIFT
card_table[card_index] = 0xFF
```

| Region | Card Size (`CTL_CARD_SHIFT`) | Entries | Table Size | Storage |
|--------|:----------------------------:|--------:|:----------:|---------|
| **Tile local SRAM (`512 KiB`)** | `64 B` (`shift = 6`) | `8,192` | `8 KiB` | Inside tile's `16 KiB` card-table partition (leaving `8 KiB` for remembered-set logs / headroom) |
| **Cluster shared SRAM (`8 MiB`)** | `256 B` (`shift = 8`) or `64 B` (`shift = 6`) | `32,768` or `131,072` | `32 KiB` or `128 KiB` | `32 KiB` dedicated per-cluster card-table SRAM (at `256 B`/card), or `128 KiB` in cluster's `512 KiB` GC metadata partition (at `64 B`/card) |
| **Private LPDDR4X/5 (`512 MiB`)** | `256 B`–`512 B` | `1M`–`2M` | `1–2 MiB` | Private LPDDR GC metadata region (`0x0004_0000_0000`+) |
| **MegaPad Shared Heap** | `256 B` (or mark bitmap `1 b/8 B`) | Scales with heap | `512 KiB` covers `32 MiB` mark bitmap | Cluster SRAM `512 KiB` GC metadata partition (spilling to private LPDDR for heaps `> 32 MiB`) |

### 4.3 Remembered Sets (Optional Enhancement)

Implementations MAY maintain per-object remembered-set log buffers alongside card tables, trapping `TRAP_BARRIER_OVERFLOW` when a local buffer fills so the runtime compacts it.

### 4.4 Barrier Filtering

Hardware applies two fast filters before marking:
1. **Non-ref filter:** Skip if `Rt` is not a ref.
2. **Same-generation filter:** Skip if `Rs` and `Rt` share the same generation.

### 4.5 Stores into Shared Objects

A tagged store (`ST`, `ST.WB`, `ST.CAR`, `ST.CDR`, or `CAS.TAGGED`) targeting an address inside any installed shared-heap range (`CTL_SHARED_BASE`/`CTL_SHARED_LIMIT`) checks `Rt` before writing:

1. A ref pointing outside the shared-heap ranges traps `TRAP_SHARED_STORE` without writing. The runtime's handler publishes the reachable subgraph into the shared heap for Lisp code, or refuses the store and aborts the task for Uroko/sandbox code ([06-runtime.md](06-runtime.md) § 3.5).
2. A ref inside the shared-heap ranges is written with metadata bits `[63:51]` cleared to zero.
3. Otherwise the store proceeds with the barrier of § 4.1.

---

## 5. GC Algorithmic Framework

### 5.1 Nursery Collection (Gen 0 → Gen 1)

Triggered by `TRAP_NURSERY_OVERFLOW` when a tile's `256 KiB` nursery has no free chunks left:

1. Pause only the collecting tile's 4 hardware threads (the other 15 tiles keep running).
2. Enumerate roots (§ 8): registers with `RAW_MASK = 0`, tagged stacks (`sp`), tile card table, and remembered-set log.
3. Copy surviving nursery objects into the tile's cluster `6.25 MiB` old-gen region, install forwarding pointers, and scan copied objects (skipping raw words).
4. Reset nursery free space, clear the tile card table, and resume the tile's threads.

### 5.2 Old-Gen Collection (Gen 1)

Triggered when a cluster's `6.25 MiB` old-gen heap crosses its threshold:

1. **Mark (concurrent):** Enqueue `ENQ.SCAN` on the cluster's movement engine (VC1) while mutator barriers record new cross-gen refs.
2. **Copy (mostly concurrent):** Issue `FENCE.GC` across the cluster's tiles (coordinated via `CTL_THREAD_CTRL` / Q2 on VC1/VC2), then `ENQ.COPY` to evacuate survivors (promoting long-lived objects to private LPDDR4X/5 Gen 2 via 64-byte NoC bursts).
3. **Fixup (concurrent):** Run `ENQ.FIXUP` and rescan dirty cards.
4. **Reclaim:** Free the evacuated old-gen region.

### 5.3 Full-Heap Collection (Gen 2 — Private LPDDR4X/5)

Triggered when private LPDDR cold-heap usage crosses its threshold. Runs incremental mark-sweep or mark-compact using movement-engine 64-byte bursts over NoC EP2 with SATB barriers and mark bitmaps stored in LPDDR (`8 MiB` covers the full `512 MiB` private LPDDR at 1 bit per 8-byte word).

### 5.4 Cross-Tile and Cross-Cluster Pointer Handling

Cross-tile and cross-cluster nursery pointers fire write barriers; during minor GC, the collecting tile sends pointer-update messages over Q2 (local router or NoC VC1) to owning tiles. Short-lived objects are biased toward tile-local and cluster-local allocation to minimize cross-cluster pointer churn.

---

## 6. Memory Ordering: Per-Home Sequential Consistency

A hardware thread accesses five memory domains across the unified 48-bit address map ([04-soc.md](04-soc.md) § 7.3):

1. Its own tile's local SRAM (`0x0001_0000_0000`–`0x0001_0007_FFFF`)
2. Cluster 0 shared SRAM (`0x0002_1000_0000`–`0x0002_107F_FFFF`, or cluster alias)
3. Cluster 1 shared SRAM (`0x0002_1080_0000`–`0x0002_10FF_FFFF`, or cluster alias)
4. Private LPDDR4X/5 (`0x0004_0000_0000`–`0x0004_1FFF_FFFF`, NoC EP2)
5. MegaPad lent external memory (`0x0000_0000_0000`–`0x0000_FFFF_FFFF`, NoC EP3 / Host Link)

### 6.1 Per-Home Sequentially Consistent Model

LM-1 provides **per-home sequential consistency** across both clusters, private LPDDR, and MegaPad lent memory:

- **One home per address:** Every address in the 48-bit map belongs to exactly one home (one tile's local SRAM, Cluster 0 SRAM crossbar, Cluster 1 SRAM crossbar, the LPDDR4X/5 controller, or MegaPad's external-memory controller reached via EP3).
- **Serialization at the home:** Each home serializes all accesses directed to it — reads, narrow stores, full stores, and single-request atomics — into a single total order. Once a thread receives the answer to its store, every later access by any tile (or MegaPad, for EP3) sees that store.
- **One remote access in flight per thread:** Each hardware thread keeps at most one remote access in flight at a time, issuing its next memory operation only after the home acknowledges the previous one. While a thread waits on its home response, it parks its context and hands the DOP core to ready peer threads ([03-core.md](03-core.md) § 4.2, commit `43539a1`), hiding 4–50+ cycle latencies without relaxing ordering.
- **No data caching of shared/remote homes:** Cores do not cache cluster SRAM, remote cluster SRAM, private LPDDR, or MegaPad lent memory, so no stale copies exist. (The read-only `8 KiB` I-cache holds immutable code segments; after writing or patching instructions, supervisor software executes `CTL.WR CTL_ICACHE_FLUSH` (`0x0E`) on each tile to invalidate stale cached lines before execution.)
- **Card-mark exception:** Hardware MAY buffer write-barrier card marks locally until `FENCE.GC`, which drains all buffered marks across homes before the collector reads them (§ 6.5).

### 6.2 Narrow Stores and Per-Home Atomics

Byte (`STB`), halfword (`STH`), and 32-bit (`STW`) stores carry byte enables all the way to the target home (tile SRAM, Cluster 0/1 crossbar, LPDDR controller, or MegaPad's external-memory controller), modifying only their addressed bytes and preserving sibling bytes within the same 64-bit word regardless of concurrent accesses from other tiles across either cluster.

`CAS.TAGGED` and `FAA` travel over the cluster crossbar and NoC as **single atomic requests** to the target word's home controller. That home executes the read, compare/add, and conditional write atomically before granting any other access to the word. A failing `CAS.TAGGED` or trapping `FAA` writes nothing.

### 6.3 Implications for Lisp and Uroko

- Single-threaded tasks observe sequential consistency.
- Actor messaging (`SEND`/`RECV`) across any of the 16 tiles carries happens-before ordering because each thread waits for prior memory answers before issuing `SEND`.
- Shared mutable words guarded by `CAS.TAGGED` or `FAA` require no additional fence within their home.

### 6.4 Ordering with MegaPad (EP3)

MegaPad's host-memory port completes each admitted access at MegaPad's external-memory controller (`mp64_extmem_arb`) before answering LM-1 (MegaPad's `docs/chiplet-link.md` § 4–§ 5). Because each LM-1 thread waits for its answer before issuing the next request, LM-1's accesses to lent memory and MegaPad's own accesses fall in one order at MegaPad's controller. The managed-data hold handshake and stage-0 copy-then-flip write order (§ 12.3) rely directly on this guarantee.

### 6.5 Messages, DMA, Movement Engines, and `FENCE.GC`

- **Messages:** Per-queue FIFO ordering across all 16 tiles (`0..15`); prior memory operations complete before `SEND` issues.
- **DMA and movement engines:** Completion (`POLL.ENGINE`/`AWAIT.ENGINE` or DMA completion message) fires only after the final write has been acknowledged by its home controller (Cluster SRAM, LPDDR controller, or MegaPad host-link response).
- **`FENCE.GC`:** Drains the cluster's movement engines until idle (all home writes acknowledged) and flushes all buffered card marks across homes before the collector starts the next GC phase.

---

## 7. Safepoint Protocol

### 7.1 Definition

A **safepoint** is a program point where all live heap refs reside in registers with `RAW_MASK = 0` or on `sp`, no partial allocation is in progress, and the collector can pause the thread safely.

### 7.2 Automatic Safepoints

Trap entries, `CALL.IC`, `CALL.DIRECT`, `CALL.CLOSURE`, `CALL.REG`, `RET`, `SEND`, `RECV`, and backward branches are automatic safepoints.

### 7.3 Safepoint Polling and Remote Pause

Long scalar loops SHOULD poll a per-thread GC request flag, or the runtime may set `nl = 0` (trapping the next allocation) or assert safepoint-pause via `CTL_THREAD_CTRL` over NoC VC2 (`0x08`).

---

## 8. Root Enumeration

At a safepoint, the collector enumerates four root sets:

### 8.1 Register Roots (`RAW_MASK`-Filtered)

For each hardware thread, the collector reads `CTL_RAW_MASK` (`0x0A`) and inspects `r0`–`r31`:
- **If `RAW_MASK[i] == 1`:** Skip `r[i]` completely — it holds an untagged 64-bit wrapping integer or raw value, never a heap reference.
- **If `RAW_MASK[i] == 0`:** Inspect the primary tag; if `ref` (`001` or `011`), trace and update it (preserving capability bits `[63:61]` and clearing/updating descriptor caches on move).

### 8.2 Stack Roots (`sp` Traced, `rsp` Untraced)

- **Tagged stack (`sp`):** Walked frame-by-frame via the `fp` chain. Every word on `sp` is a valid tagged word; no compiler stack maps are required.
- **Untraced raw stack (`[rsp_base, rsp_limit)`):** **Never scanned by the collector.** It holds raw 64-bit values exclusively.

### 8.3 Global Roots, Capability Descriptors, and Extended Headers

- Cluster symbol tables, method caches, finalization queues, and active capability descriptors (`hdr-sub = 10001`: trace word 0 `target_ref` and skip raw words 1–3).
- Objects with Word 0 `hdr-sub = 11111` (`size = 0xFFFF`) are walked using Word 1's actual subtype and 48-bit `extended_size`, starting payload word 0 at offset `16`.

### 8.4 MegaPad's Handles

The slots of MegaPad's handle table are roots of the shared heap, rewritten during holds (§ 12.2).

---

## 9. Finalization and Weak References

### 9.1 Weak References

Objects with `hdr-sub = 01010` hold non-retaining references: live referents remain (updated if moved), dead referents become `nil`.

### 9.2 Finalizers

Two-phase reclamation: unreachable finalizable objects are kept alive for one cycle while enqueued onto a finalizer thread, then reclaimed once finalization completes.

---

## 10. GC Metrics and Monitoring

Hardware performance counters are read via `SYS_INFO 10` ([02-isa.md](02-isa.md) § 11.6): `alloc_count` (0), `alloc_bytes` (1), `barrier_fires` (2), `barrier_filtered` (3), `ic_hits` (4), `ic_misses` (5), `engine_active_cycles` (6), `nursery_collections` (7), `mem_stall_cycles` (8), and `shared_extmem_words` (`PERF_EXTMEM`, 9). Additional software counters (`nursery_survivors`, `gc_pause_cycles`) are maintained by the runtime.

---

## 11. Memory Lent to MegaPad

LM-1 lends MegaPad plain-data ranges inside Cluster 0 or Cluster 1's global shared SRAM (`0x0002_1000_0000`–`0x0002_10FF_FFFF`, specifically each cluster's `256 KiB` lent tile-work result partition) for MegaPad's `TACC.STORE` accumulator writes ([04-soc.md](04-soc.md) § 8). Lent ranges obey seven rules:

1. **Plain data only.** Ranges hold numeric results and never traced words, lying outside the collected heap so MegaPad writes never forge references and require no barriers.
2. **Placement.** Placed in the cluster shared SRAM (`4–8` cycles from tiles) whose affinity hosts the requesting search tasks (`Cluster 0` primary; `Cluster 1` overflow).
3. **Alignment and size.** Base and exclusive limit are 64-byte aligned, sized to in-flight 256-byte `TACC.STORE` images (up to `1,024` simultaneous images inside the `256 KiB` default partition).
4. **Hardware installation via `CTL_LEND_*`.** The runtime programs `CTL_LEND_BASE` (`0x12`), `CTL_LEND_LIMIT` (`0x13`), and commits via `CTL_LEND_COMMIT` (`0x14`, `lend_write = 1`) before announcing the range to MegaPad in a `LEND` control-queue entry. To grow or swap, it installs a replacement in a second slot, sends `LEND` with rights `0` for the old range, awaits MegaPad's reply, and then withdraws the old slot (`lend_write = 0`).
5. **Allotting.** Slots are freed only after the request's reply (including cancelled replies) is read.
6. **Answering.** `lm1_link` answers every MegaPad write (cancelled writes included) within MegaPad's 255-cycle phase bound.
7. **Reset.** Reset clears all hardware lend ranges until the restarted runtime installs them again.

---

## 12. Managed Data: Objects MegaPad Holds

MegaPad's Forth code allocates and reads LM-1 objects directly in the **shared heap** (MegaPad's `docs/managed-data.md`, release plan Part 9d), writing through its managed-data library and retaining handles across windows while LM-1 collects unreachable objects. Recovery stages 0 and 1 are implemented and verified in `chiplet/src/managed.cpp`; stages 2 and 3 govern restart/resume.

### 12.1 The Shared Heap

The shared heap resides in blocks MegaPad lends LM-1 inside `0x0000_0000_0000`–`0x0000_FFFF_FFFF` (granted initially with `MANAGED` and expanded with `GROW`). LM-1's private heap resides separately in LM-1's `24.5 MiB` on-chip SRAM and `512 MiB` private LPDDR4X/5 (`0x0004_0000_0000`–`0x0004_1FFF_FFFF`), collected independently of MegaPad.

1. **Shared closure:** Every object reachable from MegaPad lies in the shared heap; no shared object refers outside it (Invariant 7).
2. **Publishing:** Objects become shared when allocated by MegaPad in an allocation region (§ 12.5) or copied out by LM-1's runtime (e.g., task result publication). Stores of non-shared refs into shared objects trap `TRAP_SHARED_STORE` (§ 4.5).
3. **Headers:** Every shared object carries a header (1-word or 2-word extended; no headerless cons in shared memory).
4. **Zero metadata:** References in shared objects and MegaPad handle slots carry zero in bits `[63:51]`.
5. **Fixed headers:** Subtype, size, and shape change only during a hold (§ 12.3); GC bits stay untouched by MegaPad, and LM-1 keeps shared-heap marks outside headers entirely (§ 12.3 item 12).
6. **Hardware ranges:** The runtime installs each shared-heap block into `CTL_SHARED_BASE` (`0x10`) and `CTL_SHARED_LIMIT` (`0x11`) so hardware enforces § 4.5 and § 12.8 automatically.

### 12.2 MegaPad's Handles Are Roots

MegaPad's handle table (8-byte slots in lent memory listed by its handle directory) supplies MegaPad's roots:
1. Every slot holding a ref is traced as a shared-heap root during holds.
2. When moving a shared object, LM-1 rewrites every referencing handle slot during the same hold, preserving its ref tag and keeping `[63:51] = 0`.
3. Outside holds, LM-1 writes only the lent result handle slot assigned to a completing task ([06-runtime.md](06-runtime.md) § 3.5).

### 12.3 Holds: Waiting for Windows

MegaPad dereferences shared objects only inside per-core **windows**; LM-1 moves or frees shared objects only inside a **hold**:

1. **Moving and freeing:** Shared objects move only inside a hold, with every handle slot and shared reference rewritten and no forwarding pointer left reachable before the hold closes. Freeing applies only to objects proved unreachable during a hold; marking and sweeping may run between holds.
2. **Taking a hold:** Store `HELD` in the hold word, wait for completion, read all core window words until none reads `OPEN` (re-checking on doorbells), set `ACTIVE`, perform hold work, clear `HELD`/`ACTIVE` while incrementing `EPOCH`, then ring waiting cores.
3. **Order:** Guaranteed by per-home sequential consistency at MegaPad's external-memory controller (§ 6.4).
4. **Answering `REGION` while waiting:** The collector keeps serving `REGION` requests without a hold while awaiting window close.
5. **Bounds:** Holds remain `ACTIVE` at most `HOLD_LIMIT`, spaced by at least `HOLD_GAP`, with `ACTIVE` set promptly once no window is `OPEN`.
6. **Overdue windows:** Reported via `NOTICE` while request deadlines restart for MegaPad-caused waits.
7. **LM-1 safepoints:** All LM-1 threads holding refs into evacuated shared regions pause at safepoints (§ 7 / `CTL_THREAD_CTRL`).
8. **Movement engines (64-byte burst NoC & host-link path):** Each cluster's scanner, copier, and fixup engines ([04-soc.md](04-soc.md) § 5.3) access MegaPad's shared heap (EP3), private LPDDR4X/5 (EP2), and Cluster 0/1 SRAM (EP0/EP1) over a **64-byte (8-word) burst path** on NoC VC1, cutting full-mark latency roughly `5.7×` alongside 64-byte bursts on `mp64_extmem` while `mp64_extmem_arb`'s QoS budget protects Desk frames. All engine operations enforce four mandatory rules:
   - **Rule 1 (External mark bitmaps):** Marks stay outside shared objects' headers, stored inside LM-1's cluster SRAM (`512 KiB` default GC metadata partition) or private LPDDR4X/5, avoiding external-memory mark-write traffic.
   - **Rule 2 (Layout-aware raw skipping):** Raw words are skipped strictly by object header layout — covering bytevectors/strings, bignums, double-floats, foreign pointers, records (`t` tagged fields then `r` raw words), capability descriptors' raw fields, and 2-word extended headers (`hdr-sub = 11111`).
   - **Rule 3 (Zero metadata in shared stores):** References stored into shared objects carry zero in bits `[63:51]`.
   - **Rule 4 (Home-acknowledged completion):** `POLL.ENGINE` and `AWAIT.ENGINE` report completion only after the engine's final write is acknowledged by its home controller (Cluster SRAM, LPDDR controller, or MegaPad's host-link response).
9. **Writes land whole:** Every write to MegaPad lent memory completes word-atomically at MegaPad's external-memory controller (a cancelled or reset burst stops on a word boundary).
10. **Copy, then flip (stage 0):** Every evacuated object's copy is written whole into previously free space before its old header is overwritten with a forwarding pointer, and references are rewritten only after that flip. Flipping occurs at most once per hold.
11. **The move word (stage 0):** Write move set → `MOVE_SET` → `MOVE = FLIPPING` (with epoch) before the first forwarding pointer; write `MOVE = FIXED` (with epoch) after the last rewrite and handle-slot update, before closing the hold.
12. **Clean headers across restarts (stage 0):** Marks stay outside shared object headers; a restarted LM-1 interprets only `GC bits = 0xFF` (forwarding pointer) from prior headers.

### 12.4 MegaPad's Stores Reach the Collector's Records

Each MegaPad core records reference stores (into shared object fields or handle slots outside its active allocation region) in a per-core **store log** ring (`TAIL` owned by MegaPad, `LOG_HEAD` written by LM-1). LM-1 replays logged stores through § 4's barrier between holds and drains all logs completely during each hold before moving, freeing, or completing a mark. Full logs are drained promptly without a hold.

### 12.5 Objects MegaPad Makes

MegaPad allocates cons cells, vectors, bytevectors, strings, and registered records sequentially in per-core **allocation regions** (`NEXT`, published via `FILL` at window close). LM-1 grants regions on `REGION` requests without collecting, retires all active regions at hold end, validates walked headers/sizes/shapes/shared-closure, and traces retired regions whenever a mark is active.

### 12.6 Shapes MegaPad Registers

MegaPad registers record kinds once via `SHAPE`; LM-1 interns them with persistent IDs across restarts (stage 0):
1. Built-in shapes (cons, vector, bytevector, string, boxed numbers) carry fixed image-defined IDs.
2. `SHAPE_RANGE` reserves a dedicated ID band (lower part assigned by LM-1, upper part by MegaPad's stand-in).
3. MegaPad persists IDs and descriptions in its shape registry for re-interning on resume.
4. Kinds introduced by LM-1 (stage 2) are entered via `KIND` before their first object reaches the shared heap so MegaPad remains the registry's single writer.

### 12.7 The Memory That Holds References

Shared-heap blocks are the sole lent memory holding references (MegaPad lends them; LM-1 lends none of its own memory for references). Both chips write references there, LM-1 collects them during holds, and LM-1 validates every reference loaded from them (§ 12.8) and every walked object (§ 12.5).

### 12.8 Loading References From Shared Memory

A tagged load (`LD`, `LD.CAR`, `LD.CDR`, or `CAS.TAGGED` old value) from a shared-heap address returning a reference outside `CTL_SHARED_BASE`/`CTL_SHARED_LIMIT` traps `TRAP_SHARED_REF` without modifying `Rd`. The collector applies the same check when walking the shared heap or handle slots, flagging corrupt data on failure. Under LM-1's **required capability mode** ([02-isa.md](02-isa.md) § 10), loading a reference through any capability lacking `PERM_W` automatically clears `CAP_W`, `PERM_W`, and `PERM_STORE_REF` on the loaded reference, ensuring tasks given read-only inputs cannot mutate anything transitively reachable through them.

### 12.9 Failure

Corrupt shared-heap data triggers a `NOTICE`, sets `FAILED` in the hold word, and stops shared-heap collection while LM-1's private work continues. On a planned stop (`STOP_REQ` via `CTL_LINK_STATUS`), LM-1 finishes any in-progress flip (`MOVE = FIXED`) before asserting `runtime_stopped` (`STOPPED`, stage 1), allowing MegaPad's never-free stand-in to adopt a sound heap without loss.

### 12.10 Conformance

MegaPad's `docs/managed-data.md` § 15 specifies the shared-heap link conformance suite tested against `chiplet/src/managed.cpp` and RTL.

### 12.11 Resume

**Status:** stage 2, with resolving traversal in stage 3.

A restarted LM-1 reclaims a shared heap served by MegaPad's stand-in without blocking on a full mark upfront:

1. **Request & checks:** On `ATTACH` with the resume flag, LM-1 validates MegaPad's records (`STATE = STAND-IN`, non-overlapping blocks, sound shape registry within `SHAPE_RANGE`, `HELD`/`ACTIVE` clear, `MOVE` in `{NONE, FIXED}` in stage 2, active regions inside listed blocks). Corrupt records reply `BAD_RECORD`; incompatible images, exceeded `CTL_SHARED_*` range counts, or unadoptable kinds reply `NO_RESUME`.
2. **Installing & first hold:** Installs all shared-heap ranges in `CTL_SHARED_*`, re-interns shapes, takes one hold to advance `LOG_HEAD = TAIL`, retire old regions, grant fresh regions in a new `GROW` block, and bump `EPOCH`.
3. **Background full mark (on-chip / LPDDR bitmaps, 64-byte bursts):** LM-1 keeps the shared-heap mark bitmap (`1 bit / 8-byte word = 1/64` of heap size) inside **LM-1's own cluster shared SRAM (`512 KiB` default GC metadata partition, covering up to `32 MiB` directly) and `512 MiB` private LPDDR4X/5** (for heaps `> 32 MiB`, e.g., `732 KiB` for a `46 MiB` / 1M-object graph). Keeping mark bitmaps inside LM-1 avoids external-memory bitmap traffic completely (zero `2×` external-memory traffic penalty). Combined with 64-byte burst movement-engine scans across the host link and `mp64_extmem` (`~35` MegaPad clocks per 8-word burst at `100 MHz`), background full-mark latency scales as follows (`fantasy-engine/dev/d8-sizing-study.md` § 4.3):

| Shared Heap Scale | Approx. Size | Mark Bitmap (in LM-1) | Full Mark (64B Burst @ 100 MHz) | Avg. MegaPad ExtMem Share |
|---|---:|---:|---:|---:|
| Study alpha (`~5k` objects) | `0.2 MiB` | `4 KiB` (cluster SRAM) | `~1.4 ms` | `~0.1%` |
| Study large (`~50k` objects) | `2.3 MiB` | `37 KiB` (cluster SRAM) | `~13.7 ms` | `~0.3%` |
| Investigation (`200k` objects) | `9.2 MiB` | `146 KiB` (cluster SRAM) | `~54.7 ms` | `~1.0%` |
| Large Investigation (`1M` objects) | `45.8 MiB` | `732 KiB` (cluster/LPDDR) | `~273 ms` | `~2.6%` |

MegaPad never waits on this background mark; unmarked space in reclaimed blocks becomes reusable once the mark completes. In stage 3, an interrupted `FLIPPING` hold is resolved inside that hold via the resolving traversal before resuming normal holds.
