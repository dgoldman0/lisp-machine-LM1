<!-- SPDX-FileCopyrightText: 2026 Daniel Goldman -->
<!-- SPDX-License-Identifier: CC-BY-4.0 -->
# LM-1 Architecture Overview

**Spec ID:** LM1-SPEC-00  
**Revision:** 0.2  
**Date:** 2026-12-28

---

## 1. Scope

This document defines the architectural overview and design rationale for the LM-1 many-tile dynamic-object processor chiplet. LM-1 operates beside MegaPad inside the Leviathan system, serving sandboxed execution, managed-data garbage collection, and symbolic workloads while MegaPad handles host I/O, storage, display, and SIMD/floating-point tile compute. This specification establishes the vocabulary, design constraints, and system-level structure referenced by [01-object-model.md](01-object-model.md) through [07-encoding.md](07-encoding.md).

## 2. Motivation

### 2.1 The Problem with General-Purpose Hardware for Dynamic Languages

Modern general-purpose CPUs are designed around assumptions that poorly match dynamic-language workloads:

- **Static typing at the hardware level.** ALU operands have no type metadata; every dynamic type check becomes a multi-instruction software sequence.
- **Allocation is a library concern.** `malloc` takes hundreds of instructions, whereas Lisp and Uroko tasks allocate on nearly every function call.
- **GC is invisible to the ISA.** Write barriers, remembered sets, and object scanning become pure software overhead.
- **Dispatch is a branch.** Dynamic method lookup goes through software hash tables, IC stubs, and branch mispredictions.
- **Pointer chasing dominates.** Cons cells, closures, and environments follow pointers across memory, defeating spatial prefetchers.

Dynamic languages on commodity hardware therefore spend most of their cycles on *language overhead* rather than *user computation*.

### 2.2 Why Not One Big Core?

A single large core with Lisp-aware extensions (the classic Lisp machine approach) faces diminishing returns:

- Die area spent on OoO windows, deep branch predictors, and wide decoders does not proportionally benefit pointer-chasing, allocation-heavy workloads.
- Memory latency dominates; a single core can keep only so many misses outstanding.
- GC pauses scale with heap size; a single mutator thread stops entirely during collection.

### 2.3 The Tile Approach

LM-1 distributes work across **compact tiles** grouped into clusters. The production Leviathan chiplet integrates **2 clusters × 8 tiles = 16 tiles (64 hardware threads)** with **`24.5 MiB`** of on-chip SRAM (`512 KiB` local SRAM plus `27 KiB` dedicated structures per tile, and `8 MiB` dual-port shared SRAM plus `34.25 KiB` dedicated structures per cluster), **`512 MiB`** of private LPDDR4X/5 main memory, and a die-to-die host link to MegaPad.

Each tile provides:

- Four fine-grained hardware threads sharing an in-order dynamic-object processor (DOP) core
- `512 KiB` of local SRAM for a nursery, tagged and raw stacks, hot working set, and card table, plus `16 KiB` of dedicated hardware message queues
- A low-latency path to its cluster's `8 MiB` shared SRAM and the 4-endpoint, 3-virtual-channel NoC

This mirrors tile-oriented architectures such as Graphcore GC200, Tenstorrent Wormhole/Blackhole, and Cerebras WSE, applied to dynamic-object processing rather than tensor math.

## 3. Architectural Layers

The LM-1 architecture is specified in four layers:

```
┌──────────────────────────────────────────────────────────┐
│                Runtime / Language Layer                  │
│  (scheduler, method lookup, GC policy, sandbox runner,   │
│   managed-data service, Uroko / Lisp runtime)            │
├──────────────────────────────────────────────────────────┤
│                    ISA Contract Layer                    │
│  (tagged word model, RAW_MASK & raw stack, 8 required    │
│   instruction families, hardware CTL regs, GC invariants)│
├──────────────────────────────────────────────────────────┤
│              Core Microarchitecture Layer                │
│  (FGMT DOP core, tag & capability unit, IC unit,         │
│   nursery allocator, write-barrier logic, 4 contexts)    │
├──────────────────────────────────────────────────────────┤
│                   SoC / Fabric Layer                     │
│  (2 clusters × 8 tiles, 4-endpoint 3-VC NoC, movement    │
│   engines, LPDDR4X/5 controller, MegaPad host link/BIST) │
└──────────────────────────────────────────────────────────┘
```

Each layer defines a *contract* with the layer above:

- The **ISA contract** is what compilers and runtimes target.
- The **core microarchitecture** is one *implementation* of that ISA contract.
- The **SoC fabric** is one *arrangement* of those cores, SRAMs, memory controllers, and host-link endpoints.

## 4. Key Architectural Decisions

### 4.1 64-Bit Tagged Words with Hardware-Tracked Raw Integers

Every machine word is 64 bits. The low bits carry a primary type tag so hardware knows directly whether a traced word is a fixnum, heap reference, character, special constant, or memory header. Objects exceeding `65,535` payload words use a 2-word extended header. For full 64-bit wrapping integer arithmetic (needed by sandboxed code and system routines), each hardware thread maintains a 32-bit `RAW_MASK` register and a bounds-checked untraced raw stack (`rsp`), keeping untagged 64-bit values separate from GC-traced pointers. Details in [01-object-model.md](01-object-model.md).

### 4.2 Eight Required Semantic Instruction Families

The ISA is organized into **8 required semantic families** mapping directly to dynamic-language operations, supplemented by scalar arithmetic, raw-stack operations, and hardware control registers (`CTL.RD`/`CTL.WR`). A `CALL.IC` executes inline-cached dynamic dispatch in one instruction rather than a multi-instruction probe sequence. Details in [02-isa.md](02-isa.md).

### 4.3 Allocation as a Primitive

`ALLOC`, `ALLOC.CONS`, `ALLOCV`, and `ALLOC.CLOSURE` are instructions rather than library calls. Hardware maintains per-thread bump-pointer nursery bounds (`np`, `nl`) inside tile local SRAM and traps `TRAP_NURSERY_OVERFLOW` when a chunk fills or a large extended-header allocation must be placed in cluster SRAM, private LPDDR, or the shared heap. Details in [02-isa.md](02-isa.md) § 4.

### 4.4 Write Barriers in the Store Pipeline

`ST.WB`, `ST.CAR`, and `ST.CDR` execute write-barrier filtering and card marking directly in the store pipeline. Stores into MegaPad's shared heap also enforce shared-heap closure and strip metadata bits `[63:51]` in hardware. Details in [05-memory-gc.md](05-memory-gc.md) § 4.

### 4.5 Inline Caches as Architectural State

Each `CALL.IC` or `TAILCALL.IC` site probes a per-core hardware inline-cache table keyed by `(callsite_pc, receiver_shape)`. Hits jump directly; misses trap `TRAP_IC_MISS` to the runtime, which resolves the method, installs the cache entry with supervisor-only `IC.INSTALL`, and retries. Details in [02-isa.md](02-isa.md) § 6.

### 4.6 Multi-Cycle FGMT Cores and Hard Fabric QoS

Cores are in-order and non-speculative with 4-way fine-grained multithreading (FGMT). Stalls on cluster SRAM, inter-cluster NoC, LPDDR, or host-link accesses park the waiting thread context and hand the core to ready peer threads. LM-1 adopts **hard QoS** across its NoC, crossbars, LPDDR controller, and host-link path so GC and control traffic cannot be starved by mutators, while keeping multi-cycle FGMT rather than a single-thread 1-IPC rule to preserve compact tile area (`~153.5 kGE`/tile). Details in [03-core.md](03-core.md) § 4.4.

### 4.7 Unified Disjoint 48-Bit Address Space and Per-Home Sequential Consistency

MegaPad's lent external memory, tile local SRAM, cluster shared SRAM, and LM-1's private LPDDR4X/5 occupy disjoint regions of a single 48-bit address space (`[50:3]` in refs, preserving all 13 ref metadata bits `[63:51]`). Each address belongs to one home (tile SRAM, Cluster 0 SRAM, Cluster 1 SRAM, LPDDR controller, or MegaPad lent memory) that serializes all reads, narrow stores, and single-request atomics (`CAS.TAGGED`, `FAA`). There is no global hardware cache-coherence directory; explicit queues and 64-byte burst DMA move bulk data. Details in [04-soc.md](04-soc.md) § 7.3 and [05-memory-gc.md](05-memory-gc.md) § 6.

### 4.8 Burst-Capable Movement Engines for GC

Each cluster carries three dedicated finite-state movement engines (scanner, copier, fixup) with a **64-byte (8-word) burst path** across the NoC and host link. They walk objects by their 1-word or 2-word headers, skip raw words by layout, keep shared-heap mark bitmaps inside LM-1's own memory, write shared references without metadata bits, and report completion only after the final write is acknowledged by its home controller. Details in [04-soc.md](04-soc.md) § 5.3 and [05-memory-gc.md](05-memory-gc.md) § 12.3.

### 4.9 Required Hardware Capabilities and Privilege Split

Family 8 capability instructions (`MKCAP`, `CHKCAP`, `NARROW`, `SEAL`, `UNSEAL`) are **REQUIRED** on every Leviathan chiplet. Hardware enforces two per-thread privilege levels — Supervisor mode for runtime, boot, and GC code, and User/Capability mode for sandboxed jobs and Uroko tasks — together with anti-forgery, bounded/sealed capability descriptors (`hdr-sub = 10001`), and read-only permission propagation. Details in [02-isa.md](02-isa.md) § 10.

## 5. Glossary

| Term | Definition |
|------|------------|
| **DOP** | Dynamic-Object Processor. An in-order core designed for dynamic-language workloads. |
| **Tile** | The smallest autonomous compute unit: one DOP core, `512 KiB` local SRAM, `27 KiB` dedicated structures, and cluster crossbar port. |
| **Cluster** | Eight tiles sharing `8 MiB` of dual-port SRAM, three movement engines, a cluster DMA engine, and a NoC endpoint. |
| **Nursery** | Per-tile young-generation heap region (`256 KiB` default) for bump-pointer allocation. |
| **Tag** | Low 3 bits of a traced machine word encoding its primary dynamic type. |
| **RAW_MASK** | Per-thread 32-bit hardware bitmask whose set bits mark registers holding untagged 64-bit wrapping integers rather than tagged words. |
| **Raw Stack (`rsp`)** | Per-thread bounds-checked stack (`8 KiB` default in tile SRAM) for untagged 64-bit values, never scanned by the collector. |
| **Shape** | A descriptor for an object's layout (field count, types, class). Used as the IC key and shared-record schema. |
| **IC** | Inline Cache. Hardware-accelerated dispatch cache keyed by `(callsite_pc, shape)`. |
| **Capability** | A permission-bearing, optionally bounded or sealed reference enforced by Family 8 and the load/store/call pipelines. |
| **Write Barrier** | A store-time hardware check that marks dirty cards and enforces shared-heap closure. |
| **Movement Engine** | Dedicated finite-state hardware for bulk GC operations: scan, copy, and fixup across cluster SRAM, private LPDDR, and MegaPad lent memory. |
| **NoC** | Network-on-Chip. The 4-endpoint, 3-virtual-channel interconnect joining Cluster 0, Cluster 1, the LPDDR4X/5 controller, and the MegaPad host link. |
| **LPDDR4X/5** | LM-1's private off-chip DRAM channel (`512 MiB` standard, up to `4 GiB` aperture) used for code segments, cold heap, large extended-header objects, and GC metadata, isolated from MegaPad's external memory. |
| **Host Link** | The 8-to-16 lane UCIe-class die-to-die link connecting LM-1 to MegaPad for lent external memory, `TACC.STORE` writes into LM-1's lent SRAM, doorbells, boot fetch, and sideband control/BIST. |
| **FGMT** | Fine-Grained Multithreading. Hardware interleaving of 4 thread contexts per tile to hide memory latency. |
| **Ref** | A tagged pointer to a heap-allocated object (bits 1:0 = `01`, 48-bit aligned address in `[50:3]`). |
| **Fixnum** | An immediate 63-bit signed integer encoded with bit 0 = `0` (no heap allocation). |
| **Forwarding Pointer** | A header marker (`GC bits = 0xFF`) placed in a moved object's old location pointing to its new location. |
| **Remembered Set** | A set of old→young pointers tracked by the GC to avoid full-heap scanning. |
| **Card Table** | A coarse-grained byte map marking memory regions containing modified old→young pointers. |
| **BIST** | Built-In Self-Test executed by LM-1 via sideband or `CTL_BIST_CMD`, reporting pass/fail status to MegaPad. |

## 6. Conformance Levels

An LM-1 implementation conforms at one of three levels:

| Level | Requirements |
|-------|-------------|
| **LM-1 Minimal** | Full ISA (all 8 families, **including required Family 8 capabilities**, `RAW_MASK`/raw stack, extended 2-word headers, and `CTL.RD`/`CTL.WR`), ≥1 tile, nursery allocation, software GC, software IC |
| **LM-1 Standard (Leviathan Chiplet)** | + hardware IC unit, + hardware write barriers, + cluster movement engines with 64-byte burst NoC/host-link path, + 4-endpoint 3-VC hard-QoS NoC, + UCIe-class MegaPad host link & BIST, **2 clusters × 8 tiles (16 tiles / 64 hardware threads)**, **`24.5 MiB`** on-chip SRAM, **`512 MiB`** private LPDDR4X/5 |
| **LM-1 Scaled** | + expanded private LPDDR capacity (up to the `4 GiB` LPDDR aperture) or multi-chiplet attachment across MegaPad's `PORT_COUNT` ports, + optional `GATHER.PREFETCH` and stack cache |

No level includes numeric units beyond each core's scalar ALU. Numeric work runs on the tile engines of MegaPad, the chip LM-1 works beside, and its results arrive in cluster shared SRAM ranges LM-1 lends ([04-soc.md](04-soc.md) § 8).

## 7. Document Conventions

- **MUST**, **SHALL**, **REQUIRED**: absolute requirements
- **SHOULD**, **RECOMMENDED**: strong preference; deviation requires justification
- **MAY**, **OPTIONAL**: truly optional
- Bit numbering: bit 0 is the least significant bit (LSB)
- Address space: 48-bit unified disjoint address map (`0x0000_0000_0000`–`0x0007_FFFF_FFFF` populated across MegaPad lent memory, tile/cluster SRAM, and private LPDDR4X/5; carried in ref bits `[50:3]`, preserving 13 metadata bits `[63:51]`; see [04-soc.md](04-soc.md) § 7.3)
- Canonical binary encodings are specified in [07-encoding.md](07-encoding.md)

## 8. References

1. Graphcore GC200 IPU architecture. https://docs.graphcore.ai
2. Arm Memory Tagging Extension (MTE). https://source.android.com/docs/security/test/memory-safety/arm-mte
3. CHERI: Capability Hardware Enhanced RISC Instructions. https://www.cl.cam.ac.uk/research/security/ctsrd/cheri/
4. Tenstorrent TT-Metal. https://docs.tenstorrent.com
5. Symbolics 3600 Technical Summary (historical reference)
6. Deutsch & Schiffman, "Efficient Implementation of the Smalltalk-80 System," POPL 1984 (inline caches)
7. Ungar, "Generation Scavenging," SOSP 1984 (generational GC)
8. MegaPad `docs/chiplet-link.md` (contract version 1) and `docs/managed-data.md`
