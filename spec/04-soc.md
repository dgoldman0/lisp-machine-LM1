<!-- SPDX-FileCopyrightText: 2026 Daniel Goldman -->
<!-- SPDX-License-Identifier: CC-BY-4.0 -->
# LM-1 SoC Architecture: Tiles, Clusters, and Fabric

**Spec ID:** LM1-SPEC-04  
**Revision:** 0.2  
**Date:** 2026-12-28

---

## 1. Scope

This document specifies the system-on-chip (SoC) organization of the production LM-1 Leviathan chiplet (Decision 45 / D8, `T3 + M2`): how 16 tiles are arranged into 2 clusters, how the 4-endpoint, 3-virtual-channel NoC joins both clusters with LM-1's private LPDDR4X/5 main memory and the UCIe-class host link to MegaPad, the unified disjoint 48-bit address map, chiplet boot and sideband BIST, and the RTL-synthesized physical area budget.

## 2. Hierarchical Structure

```
┌─────────────────────────────────────────────────────────────────────────┐
│                       LM-1 Leviathan Chiplet (T3 + M2)                  │
│                                                                         │
│  ┌───────────────────────────────┐  ┌───────────────────────────────┐   │
│  │       Cluster 0 (EP0)         │  │       Cluster 1 (EP1)         │   │
│  │  ┌──────┐ ┌──────┐ ┌──────┐   │  │  ┌──────┐ ┌──────┐ ┌──────┐   │   │
│  │  │Tile 0│ │Tile 1│ │Tile 2│   │  │  │Tile 8│ │Tile 9│ │Tile10│   │   │
│  │  └──────┘ └──────┘ └──────┘   │  │  └──────┘ └──────┘ └──────┘   │   │
│  │  ┌──────┐ ┌──────┐ ┌──────┐   │  │  ┌──────┐ ┌──────┐ ┌──────┐   │   │
│  │  │Tile 3│ │Tile 4│ │Tile 5│   │  │  │Tile11│ │Tile12│ │Tile13│   │   │
│  │  └──────┘ └──────┘ └──────┘   │  │  └──────┘ └──────┘ └──────┘   │   │
│  │  ┌──────┐ ┌──────┐            │  │  ┌──────┐ ┌──────┐            │   │
│  │  │Tile 6│ │Tile 7│ (512 KiB/T)│  │  │Tile14│ │Tile15│ (512 KiB/T)│   │
│  │  └──────┘ └──────┘            │  │  └──────┘ └──────┘            │   │
│  │  ┌─────────────────────────┐  │  │  ┌─────────────────────────┐  │   │
│  │  │ 8-Port Cluster Crossbar │  │  │  │ 8-Port Cluster Crossbar │  │   │
│  │  └─────────────────────────┘  │  │  └─────────────────────────┘  │   │
│  │  ┌─────────────┐ ┌─────────┐  │  │  ┌─────────────┐ ┌─────────┐  │   │
│  │  │ Cluster SRAM│ │Movement │  │  │  │ Cluster SRAM│ │Movement │  │   │
│  │  │  (8 MiB DP) │ │Engines  │  │  │  │  (8 MiB DP) │ │Engines  │  │   │
│  │  │ +34.25 KiB  │ │(64B NoC)│  │  │  │ +34.25 KiB  │ │(64B NoC)│  │   │
│  │  └─────────────┘ └─────────┘  │  │  └─────────────┘ └─────────┘  │   │
│  └───────────────┬───────────────┘  └───────────────┬───────────────┘   │
│                  │                                  │                   │
│  ┌───────────────▼──────────────────────────────────▼───────────────┐   │
│  │         4-Endpoint, 3-VC Inter-Cluster NoC (Hard QoS)            │   │
│  │   64-bit flits · 64-byte bursts · VC0 Mutator / VC1 GC / VC2 Ctl │   │
│  └──────────────────────┬────────────────────┬──────────────────────┘   │
│                         │                    │                          │
│  ┌──────────────────────▼───────┐  ┌─────────▼──────────────────────┐   │
│  │   EP2: Private LPDDR4X/5     │  │   EP3: MegaPad Host Link       │   │
│  │   1× 32-bit Channel          │  │   8–16 Lane UCIe-Class PHY     │   │
│  │   512 MiB (up to 4 GiB ap.)  │  │   lm1_link + lm1_link_boot     │   │
│  │   ~6.4 GB/s usable           │  │   Sideband · BIST · JTAG/Trace │   │
│  └──────────────────────────────┘  └────────────────────────────────┘   │
└─────────────────────────────────────────────────────────────────────────┘
```

## 3. System Parameters

### 3.1 Production Configuration: Leviathan Chiplet (`T3 + M2`)

| Parameter | Value | Notes |
|-----------|-------|-------|
| Tiles per cluster | `8` | Connected via 8-port non-blocking cluster crossbar |
| Clusters | `2` | Cluster 0 (tiles `0..7`) and Cluster 1 (tiles `8..15`) |
| Total tiles | `16` | |
| HW threads per tile | `4` | FGMT with 4-thread parked-context handover |
| Total HW threads | `64` | |
| Tile local SRAM | `512 KiB` / tile | `16 × 512 KiB = 8.0 MiB` (nursery, tagged & raw stacks, hot data, card table, scratch) |
| Tile dedicated SRAM | `27 KiB` / tile | `8 KiB` I-cache, `16 KiB` 4×512×64b message queues, `2 KiB` 256-entry templates, `1 KiB` regfile (`16 × 27 KiB = 432 KiB`) |
| Cluster shared SRAM | `8 MiB` DP / cluster | `2 × 8 MiB = 16.0 MiB` dual-port SRAM |
| Cluster dedicated SRAM | `34.25 KiB` / cluster | `32 KiB` card table + `2.25 KiB` 128-entry scanner FIFO (`2 × 34.25 KiB = 68.5 KiB`) |
| **Total on-chip SRAM** | **`24.5 MiB`** | `8.0 MiB` tile local + `16.0 MiB` cluster shared + `500.5 KiB` (`≈0.49 MiB`) dedicated = `24.49 MiB` |
| Private main memory | **`512 MiB`** | Dedicated 1× 32-bit LPDDR4X/5 (`4 Gb` single-die; `~6.4 GB/s` usable; up to `4 GiB` aperture), isolated from MegaPad's `384 MiB` external memory |
| Inter-cluster NoC | 4 endpoints, 3 VCs | EP0 Cluster 0, EP1 Cluster 1, EP2 LPDDR4X/5, EP3 MegaPad host link; 64-bit flits, 64-byte bursts, hard QoS |
| Host link to MegaPad | 8–16 lane UCIe-class | `16` lanes @ `4 GT/s` standard (`~6.4 GB/s` effective/dir); contract v1 |
| Die area (D8 RTL synth) | `~12.5` / `~33.5` / `~83.1 mm²` | At 5 nm / 12 nm / 28 nm (`2.41×–2.71×` MegaPad; § 12.2) |

### 3.2 Scaling Variants

| Variant | Topology | On-Chip SRAM | Private DRAM | Target |
|---------|:--------:|:------------:|:------------:|--------|
| LM-1 Minimal (dev/bringup) | 1 cluster × 4–8 tiles (`16–32` threads) | `6.1–12.2 MiB` | Optional (`0` or `512 MiB`) | Single-cluster RTL bringup and emulation |
| **LM-1 Standard (Leviathan Chiplet)** | **2 clusters × 8 tiles (`64` threads)** | **`24.5 MiB`** | **`512 MiB` LPDDR4X/5** | **Production Leviathan chiplet (`T3 + M2`)** |
| LM-1 Scaled | 2 clusters × 8 tiles (or multi-chiplet via `PORT_COUNT`) | `24.5 MiB` / die | Up to `4 GiB` LPDDR4X/5 aperture | Large post-alpha symbolic and multi-consumer systems |

---

## 4. Tile Architecture

### 4.1 Tile Block Diagram

```
┌──────────────────────────────────────────────────────────┐
│                          Tile                            │
│                                                          │
│  ┌─────────────────────────────────────────────┐         │
│  │                 DOP Core                    │         │
│  │  (4 HW threads, FGMT handover, tag & cap    │         │
│  │   unit, IC unit, allocator, CTL regs)       │         │
│  └──────┬────────────────┬──────────────┬──────┘         │
│         │                │              │                │
│  ┌──────▼──────────┐ ┌───▼─────────┐ ┌──▼────────────┐   │
│  │ Dedicated SRAM  │ │ Local SRAM  │ │ Crossbar Port │   │
│  │    (27 KiB)     │ │  (512 KiB)  │ │ (64b + BE)    │   │
│  │ · I-Cache  8K   │ │ · Nursery   │ └───────────────┘   │
│  │ · Msg Qs  16K   │ │    256 KiB  │                     │
│  │ · Tmpls    2K   │ │ · Stacks    │                     │
│  │ · Regfile  1K   │ │    128 KiB  │                     │
│  └─────────────────┘ │ · Hot Data  │                     │
│                      │     96 KiB  │                     │
│                      │ · Card Tbl  │                     │
│                      │     16 KiB  │                     │
│                      │ · Scratch   │                     │
│                      │     16 KiB  │                     │
│                      └─────────────┘                     │
└──────────────────────────────────────────────────────────┘
```

### 4.2 Tile SRAM Regions (`512 KiB` Local + `27 KiB` Dedicated)

The `512 KiB` tile local SRAM is **software-partitioned** at tile initialization (private fast alias at `0x0001_0000_0000`–`0x0001_0007_FFFF`, 1-cycle latency):

| Region | Size | Purpose |
|--------|:----:|---------|
| **Nursery** | `256 KiB` | Bump-pointer young-generation heap (`64 KiB` average per thread across 4 threads). Bounded per thread by `np` and `nl`. |
| **Stacks** | `128 KiB` | `32 KiB` per hardware thread: **`24 KiB` GC-traced tagged stack (`sp`) + `8 KiB` hardware-bounded untraced raw stack (`rsp`, `[rsp_base, rsp_limit)`)**. |
| **Hot data** | `96 KiB` | Frequently accessed tile-local objects, closures, and capability descriptors. |
| **Card table** | `16 KiB` | Write-barrier card table (1 byte per 64-byte card = `8 KiB` for `512 KiB` tile SRAM, plus remembered-set logs / expansion headroom). |
| **Scratch** | `16 KiB` | Runtime metadata, trap vector tables (`CTL_TRAP_TABLE`), tile-local state, and extended header-template overflow. |

Dedicated per-tile SRAM (`27 KiB`, outside the `512 KiB` local SRAM):
- **`8 KiB` I-Cache** (`lm1_icache`, direct-mapped)
- **`16 KiB` Hardware Message Queues** (`lm1_msg_queue`, `4` queues × `512` entries × 64 bits)
- **`2 KiB` Fast Hardware Header-Template Table** (`lm1_tmpl_table`, `256` × 64-bit entries configured via `CTL_TEMPLATE`)
- **`1 KiB` Register File** (`lm1_regfile`, `4` hardware threads × `32` × 64-bit GPRs)

### 4.3 Nursery Lifecycle

The `256 KiB` nursery belongs to the tile and is shared across its four hardware threads. Each thread holds its own `np` and `nl` registers; an allocation exceeding `nl` traps `TRAP_NURSERY_OVERFLOW` ([02-isa.md](02-isa.md) § 4):

1. **Chunks:** The runtime assigns each thread a chunk of the nursery via `np` and `nl`. `ALLOC` bumps `np` linearly.
2. **Refill:** When a thread's chunk fills, `TRAP_NURSERY_OVERFLOW` lets the runtime issue a fresh chunk and return with `ERET`. Large `ALLOCV` allocations (including 2-word extended-header objects exceeding `65,535` payload words) trap here and are placed in cluster shared SRAM, private LPDDR4X/5, or the shared heap.
3. **Minor GC:** When free nursery space is exhausted, the runtime stops only that tile's threads, copies survivors into its cluster's `8 MiB` shared SRAM old-gen region, resets the nursery, clears the tile's card table, and resumes execution.

### 4.4 Message Queue Hardware

Each tile carries **4 dedicated hardware FIFO message queues** (`16 KiB` dedicated SRAM: `4 × 512 × 64-bit`, 4 KiB per queue):

| Queue | Default Role |
|:-----:|-------------|
| Q0 | **Work queue in** (and inbound MegaPad doorbells on Cluster 0 Tile 0) |
| Q1 | **Work queue out** (and outbound MegaPad doorbells on Cluster 0 Tile 0) |
| Q2 | **GC coordination** (phase transitions, safepoint notices; routed on NoC VC1) |
| Q3 | **General / user** (actor and inter-tile application messaging) |

`SEND`, `RECV`, and `TRY.RECV` address any tile `0..15` across both clusters (`tile × 4 + queue`); descriptors with `tile < 0` or `tile ≥ 16` trap `TRAP_NO_ROUTE`. Intra-cluster sends traverse the cluster message router; inter-cluster sends traverse the 4-endpoint NoC.

**MegaPad doorbells:** The host link (`lm1_link`, § 9.2) attaches directly to **Cluster 0, Tile 0** Q0 and Q1. An inbound doorbell from MegaPad arrives on Q0 as the fixnum of the signalling participant ID (back-pressured at MegaPad while Q0 is full, so no doorbell is lost). Sending fixnum `N` (`0..255`) to Cluster 0 Tile 0 Q1 rings MegaPad participant `N`; non-fixnum or out-of-range words sent there are dropped.

### 4.5 Tile DMA Access

Tiles enqueue 64-byte burst DMA transfers through their cluster DMA engine across four paths:

- **Tile SRAM ↔ Cluster Shared SRAM:** nursery promotion, hot-data staging
- **Cluster 0 SRAM ↔ Cluster 1 SRAM:** cross-cluster object migration and task handoff
- **Cluster / Tile SRAM ↔ Private LPDDR4X/5 (EP2):** cold-heap spilling, code loading, large extended-header object transfers, GC metadata
- **Cluster / Tile SRAM ↔ MegaPad Lent External Memory (EP3):** shared-heap staging, sandbox job I/O, and tile-work feature rows

---

## 5. Cluster Architecture

### 5.1 Cluster Block Diagram

```
┌───────────────────────────────────────────────────────────────────┐
│                      Cluster (EP0 or EP1)                         │
│                                                                   │
│  ┌────┐ ┌────┐ ┌────┐ ┌────┐ ┌────┐ ┌────┐ ┌────┐ ┌────┐          │
│  │ T0 │ │ T1 │ │ T2 │ │ T3 │ │ T4 │ │ T5 │ │ T6 │ │ T7 │          │
│  └──┬─┘ └──┬─┘ └──┬─┘ └──┬─┘ └──┬─┘ └──┬─┘ └──┬─┘ └──┬─┘          │
│     │      │      │      │      │      │      │      │            │
│  ┌──▼──────▼──────▼──────▼──────▼──────▼──────▼──────▼──┐         │
│  │       Cluster Crossbar (8-port SC + Hard QoS)        │         │
│  └──┬──────────────┬─────────────────┬──────────────┬───┘         │
│     │              │                 │              │             │
│  ┌──▼───────────┐ ┌▼───────────────┐ │ ┌────────────▼──────────┐  │
│  │Cluster Shared│ │Movement Engines│ │ │  Cluster DMA & NoC    │  │
│  │ SRAM (8 MiB  │ │(Scan/Copy/Fixup│◄┼─┤  Uplink (3 VCs,       │  │
│  │  Dual-Port)  │ │ 64B Burst Path)│ │ │  64-byte Bursts)      │  │
│  │ +32K CardTbl │ └────────────────┘ │ └───────────────────────┘  │
│  │ +2.25K FIFO  │                    │                            │
│  └──────────────┘                    └── (Port B: Engines &       │
│                                           lm1_link TACC.STORE)    │
└───────────────────────────────────────────────────────────────────┘
```

### 5.2 Cluster Shared SRAM (`8 MiB` Dual-Port + `34.25 KiB` Dedicated)

Each cluster provides `8 MiB` of dual-port shared SRAM (cluster-local alias `0x0001_0080_0000`–`0x0001_00FF_FFFF`, 4–8 cycle latency; global addresses `0x0002_1000_0000`–`0x0002_107F_FFFF` for Cluster 0 and `0x0002_1080_0000`–`0x0002_10FF_FFFF` for Cluster 1):

| Region | Size | Purpose |
|--------|:----:|---------|
| **Old-gen heap** | `6.25 MiB` | Private objects promoted from tile nurseries and concurrent sandbox footprints |
| **Method / dispatch cache** | `512 KiB` | Software method-lookup cache shared across the cluster's 8 tiles |
| **Symbol table** | `256 KiB` | Interned symbols, shape descriptors, and package tables |
| **Work queues** | `256 KiB` | Cluster scheduler pending-task queues and location directory |
| **Lent tile-work result images** | `256 KiB` | Non-GC plain-data partition lent to MegaPad (`TACC.STORE` writes up to `1,024` simultaneous 256-byte score images; § 8) |
| **GC mark bitmaps & forwarding metadata** | `512 KiB` | Shared-heap mark bitmaps (1 bit / 8-byte word covers `32 MiB` of shared heap directly; overflows into old-gen or private LPDDR for larger heaps) and forwarding tables |

Dedicated per-cluster SRAM (`34.25 KiB`, outside the `8 MiB` dual-port array):
- **`32 KiB` Card Table SRAM:** Dedicated cluster card table (`8 MiB / 256 B = 32,768` entries at `CTL_CARD_SHIFT = 8`; software may alternatively place a `128 KiB` 64-byte card table inside the `512 KiB` GC metadata partition at `CTL_CARD_SHIFT = 6`)
- **`2.25 KiB` Scanner Result FIFO:** `128` entries × `144` bits (`obj[64] + field[16] + ref[64]`), read via `SYS_INFO` sub-codes `11..14`

### 5.3 Movement Engines (64-Byte Burst NoC & Host-Link Path)

Each cluster includes **3 non-programmable finite-state movement engines** — **Scanner**, **Copier**, and **Fixup** — sharing Port B of the cluster's `8 MiB` dual-port SRAM and a **64-byte (8-word) burst master interface** into the 4-endpoint NoC (VC1). Through the NoC, all three engines reach Cluster 0 shared SRAM, Cluster 1 shared SRAM, private LPDDR4X/5 (EP2), and MegaPad's shared heap across the host link (EP3).

- **Scanner Engine (`ENQ.SCAN`):** Walks objects linearly by their 1-word (`size ≤ 65,535`) or 2-word extended (`hdr-sub = 11111`) headers, skips raw words by header layout, and emits `(object, field, target_ref)` tuples to the scanner FIFO or target buffer.
- **Copier Engine (`ENQ.COPY`):** Copies live objects in 64-byte bursts to destination free space and installs forwarding pointers (`GC bits = 0xFF`).
- **Fixup Engine (`ENQ.FIXUP`):** Walks pointer lists in 64-byte bursts and rewrites forwarded references from the forwarding table.

All movement engines enforce **four mandatory architectural rules** whenever operating across cluster SRAM, private LPDDR, or MegaPad's shared heap ([05-memory-gc.md](05-memory-gc.md) § 12.3):

1. **Marks stay outside shared objects' headers:** Mark bits for shared-heap objects reside exclusively in LM-1's cluster SRAM or private LPDDR mark bitmaps, avoiding external-memory bitmap read-modify-write traffic and leaving shared object headers clean across restarts.
2. **Raw words are skipped by object header layout:** The engines inspect each object's 1-word or 2-word extended header subtype and skip raw payloads (bytevectors/strings after length, bignum limbs, double-float bits, foreign pointers, record raw tail words after the `t` tagged fields, and capability descriptor words 1–3).
3. **Zero metadata bits in shared references:** Every reference written by the copier or fixup engine into a shared-heap address has bits `[63:51]` cleared to zero so MegaPad sees canonical equal words.
4. **Home-acknowledged completion:** `POLL.ENGINE` reports complete (`t`), `AWAIT.ENGINE` wakes, and `FENCE.GC` drains only after the engine's final write has been acknowledged by its home controller (Cluster SRAM, LPDDR controller, or MegaPad's host-link response).

### 5.4 Cluster Crossbar

An **8-port non-blocking crossbar** connecting the cluster's 8 tiles to:

| Port | Connected To |
|:----:|-------------|
| `0–7` | Tile 0–7 memory ports |
| `S` | Cluster shared SRAM Port A (`8 MiB` DP) |
| `N` | NoC endpoint (remote cluster, private LPDDR EP2, MegaPad host link EP3) |
| `C` | Cluster control / message router |

**Ordering and Hard QoS:** The crossbar grants one request per cycle into Port A of the cluster's `8 MiB` shared SRAM, establishing the single sequential order for that home ([05-memory-gc.md](05-memory-gc.md) § 6.1). Stores carry 8-bit byte enables so narrow stores preserve sibling bytes. `CAS.TAGGED` and `FAA` execute as single uninterruptible requests inside the crossbar. Arbitration applies bounded non-starving priority for GC (VC1) and control (VC2) traffic ([03-core.md](03-core.md) § 4.4).

---

## 6. Network-on-Chip (NoC)

### 6.1 Topology: 4-Endpoint, 3-VC Inter-Cluster Fabric

Rather than a large 2D mesh, the Leviathan chiplet uses a compact **4-endpoint, 3-virtual-channel crossbar/ring fabric** connecting the four chiplet homes directly:

| Endpoint | Subsystem | Address Ownership |
|:--------:|-----------|-------------------|
| **EP0** | Cluster 0 (Tiles `0..7`, `8 MiB` SRAM, engines, DMA) | Global tiles `0..7`, Cluster 0 shared SRAM (`0x0002_1000_0000`–`0x0002_107F_FFFF`) |
| **EP1** | Cluster 1 (Tiles `8..15`, `8 MiB` SRAM, engines, DMA) | Global tiles `8..15`, Cluster 1 shared SRAM (`0x0002_1080_0000`–`0x0002_10FF_FFFF`) |
| **EP2** | Private LPDDR4X/5 Controller (`512 MiB`) | `0x0004_0000_0000`–`0x0004_1FFF_FFFF` (within `4 GiB` aperture) |
| **EP3** | MegaPad Host Link Endpoint (`lm1_link` / `lm1_link_boot`) | MegaPad lent memory (`0x0000_0000_0000`–`0x0000_FFFF_FFFF`) + inbound `TACC.STORE` into EP0/EP1 |

### 6.2 Virtual Channels and Hard QoS

The NoC implements **3 credit-based virtual channels** with **hard QoS** (adopted per [03-core.md](03-core.md) § 4.4):

| VC | Traffic Class | Priority | Description |
|:--:|:-------------:|:--------:|-------------|
| **VC0** | **Mutator** | Normal | Application loads/stores, inter-cluster queue messages (Q0/Q1/Q3), user DMA |
| **VC1** | **GC** | High (bounded non-starving) | Movement-engine 64-byte bursts, card marks, GC queue Q2; cannot be starved by VC0 |
| **VC2** | **Control** | Highest | Boot fetch, `CTL_THREAD_START`/`CTL_THREAD_CTRL`, safepoint pauses, doorbells, BIST/debug control |

### 6.3 Flit Format and 64-Byte Bursts

- **Flit width:** 64 bits (one machine word per cycle per link).
- **Packet structure:** 1 header flit (`VC[1:0]`, `SrcEP[1:0]`, `DstEP[1:0]`, opcode/atomic/BE/burst-len, target address/tile-queue) followed by `1` to `8` body flits (**64-byte / 8-word burst support**) with tail EOM indicator.
- **Flow control:** Per-VC credit-based flow control guaranteeing protocol deadlock freedom between requests and responses.

### 6.4 Release Scope: Cross-Cluster Features Built and Tested

The production release implements and verifies four cross-cluster fabric features across Cluster 0 and Cluster 1:

1. **Cross-cluster hardware message queues:** `SEND`, `RECV`, and `TRY.RECV` route across all 16 tiles (`0..15`); `TRAP_NO_ROUTE` triggers only for negative tile IDs or tile IDs `≥ 16`.
2. **Cross-cluster, LPDDR, and host-link DMA:** 64-byte burst DMA transfers between Cluster 0 shared SRAM, Cluster 1 shared SRAM, private LPDDR4X/5, and MegaPad lent external memory.
3. **Cross-cluster shared memory and per-home atomics:** Remote loads, narrow stores with byte enables preserving sibling bytes, and single-request atomic `CAS.TAGGED` and `FAA` serialized at the target home.
4. **Cross-cluster runtime control:** VC2 delivery of remote `CTL_THREAD_START`, `CTL_THREAD_ARG`, `CTL_THREAD_CTRL` (halt, safepoint-pause, resume), and doorbell notifications across clusters.

### 6.5 Interconnect Latency

| Path | Typical Latency (LM-1 cycles) |
|------|:-----------------------------:|
| Tile → own local SRAM (alias) | `1` |
| Tile → own cluster shared SRAM (crossbar) | `4–8` |
| Cluster 0 ↔ Cluster 1 (1 NoC hop) | `10–16` |
| Tile → Private LPDDR4X/5 (EP2) | `40–70` |
| Tile → MegaPad Lent External Memory (EP3 + `mp64_extmem`) | `30–60` (at matched clock; 64B burst amortizes 8 words) |

---

## 7. Private Main Memory (LPDDR4X/5) and Unified 48-Bit Address Map

### 7.1 Private LPDDR4X/5 Controller (EP2)

LM-1 owns one dedicated **1× 32-bit LPDDR4X/5 channel** completely isolated from MegaPad's `384 MiB` external memory:

| Parameter | Value |
|-----------|-------|
| Channel width | 1× 32-bit LPDDR4X/5 |
| Standard populated capacity | **`512 MiB`** (`4 Gb` single-die density) |
| Architectural aperture | Up to **`4 GiB`** (`0x0004_0000_0000`–`0x0004_FFFF_FFFF`) |
| Usable bandwidth | **`~6.4 GB/s`** (e.g., LPDDR4X-3200 at ~50% efficiency) |
| Burst size | 64-byte (8-word) native bursts |
| Arbitration | Hard QoS honoring VC2 > VC1 > VC0 |

### 7.2 Private LPDDR4X/5 Usage

| Usage | Description |
|-------|-------------|
| **Code segments** | Compiled Lisp/Uroko/runtime code loaded into tile I-caches on demand |
| **Cold heap (Gen 2)** | Long-lived private objects promoted out of Cluster 0/1 `8 MiB` shared SRAMs |
| **Large extended-header objects** | Vectors, strings, bytevectors, and records exceeding `65,535` payload words (`> 512 KiB`) |
| **GC metadata & overflow bitmaps** | Full-heap mark bitmaps, forwarding tables, and large shared-heap mark bitmaps exceeding cluster SRAM's `512 KiB` default partition |

### 7.3 Unified Disjoint 48-Bit Address Map

Every address on LM-1 sits in a single **disjoint 48-bit address map** carried in ref bits `[50:3]`, avoiding any overlap with MegaPad's `0x0010_0000`–`0xFEFF_FFFF` external memory while preserving all 13 ref metadata bits `[63:51]` ([01-object-model.md](01-object-model.md) § 3.3):

| Address Range | Size | Region | Home / Routing |
|---------------|:----:|--------|----------------|
| `0x0000_0000_0000`–`0x0000_FFFF_FFFF` | `4 GiB` | **MegaPad Lent External Memory** (1:1 MegaPad physical addresses: shared heap, work queues, boot image, `CHIPCTRL` control block) | NoC EP3 / Host Link (MegaPad bridge enforces lent ranges) |
| `0x0001_0000_0000`–`0x0001_0007_FFFF` | `512 KiB` | **Calling Tile's Local SRAM** (private fast alias) | Local tile SRAM (`1` cycle, no crossbar/NoC) |
| `0x0001_0080_0000`–`0x0001_00FF_FFFF` | `8 MiB` | **Calling Tile's Own Cluster Shared SRAM** (cluster-local alias) | Own cluster crossbar (`4–8` cycles, no NoC) |
| `0x0002_0000_0000`–`0x0002_00FF_FFFF` | `16 MiB` ap. (`1 MiB` stride × `16` tiles; low `512 KiB` populated/tile) | **Global Tile SRAM Aperture** (explicit addressing of tiles `0..15` for DMA, movement engines, and cross-tile runtime access) | EP0 (tiles `0..7`) / EP1 (tiles `8..15`) |
| `0x0002_1000_0000`–`0x0002_107F_FFFF` | `8 MiB` | **Cluster 0 Shared SRAM (Global Address)** — valid `lm1_link` lend target (`TACC.STORE` via MegaPad window `0x0100_0000_0000_0000 + addr`) | NoC EP0 |
| `0x0002_1080_0000`–`0x0002_10FF_FFFF` | `8 MiB` | **Cluster 1 Shared SRAM (Global Address)** — valid `lm1_link` lend target | NoC EP1 |
| `0x0004_0000_0000`–`0x0004_1FFF_FFFF` | `512 MiB` (in `0x0004_0000_0000`–`0x0004_FFFF_FFFF` `4 GiB` ap.) | **LM-1 Private LPDDR4X/5** (code segments, cold heap, extended-header objects, GC bitmaps/metadata) | NoC EP2 / LPDDR controller |
| `0x0008_0000_0000`–`0xFFFF_FFFF_FFFF` | — | **Unmapped / Reserved** | Traps `TRAP_MEM_FAULT` |

Accessing unpopulated offsets inside an aperture (for example, offsets `≥ 512 KiB` within a tile's `1 MiB` stride, or addresses `≥ 0x0004_2000_0000` on a `512 MiB` LPDDR build) traps `TRAP_MEM_FAULT`.

### 7.4 Address Consistency Across MegaPad and LM-1

Each address names one unique memory location across both chips:

- **Shared heap & queues:** Live in MegaPad external memory inside `0x0000_0000_0000`–`0x0000_FFFF_FFFF`, accessed by LM-1 at MegaPad's exact physical addresses through EP3. Shared-heap ranges are installed in `CTL_SHARED_BASE`/`CTL_SHARED_LIMIT`.
- **LM-1 private memory:** Tile SRAM, Cluster 0/1 SRAM, and private LPDDR lie at `0x0001_0000_0000` and above, completely disjoint from MegaPad's external memory.
- **LM-1 lent memory for `TACC.STORE`:** Lent ranges target Cluster 0 or Cluster 1 global shared SRAM (`0x0002_1000_0000`–`0x0002_10FF_FFFF`), appearing in MegaPad's port window at `0x0100_0000_0000_0000 + addr` (MegaPad's `docs/chiplet-link.md` § 3).

---

## 8. Numeric Work on MegaPad's Tile Engines

LM-1 carries no numeric units beyond each core's scalar ALU (Decision 38). Numeric work — such as scoring search candidates with a small network or weighted feature sum — executes on MegaPad's seven 64-byte SIMD/FP/integer tile engines with 2,048-bit accumulators (`TACC`), and results land in LM-1's cluster shared SRAM. Per Decision 45, feature operands continue to pass through MegaPad's external memory (accelerated by 64-byte bursts on `mp64_extmem`) rather than adding direct MegaPad tile-operand reads from LM-1 memory.

The protocol is specified in MegaPad's `docs/chiplet-interconnect-plan.md` § 7 and `docs/chiplet-link.md`. On LM-1's side:

### 8.1 A Tile-Work Request

1. **Asking:** The runtime requests the tile-work function class on its `CHIPCTRL` control queue; MegaPad grants a queue pair and working memory in MegaPad external memory (`0x0000_0000_0000`–`0x0000_FFFF_FFFF`).
2. **Lending:** The runtime installs a plain-data range inside Cluster 0 or Cluster 1's `256 KiB` lent tile-work partition (`0x0002_1000_0000`–`0x0002_10FF_FFFF`) via `CTL_LEND_BASE`, `CTL_LEND_LIMIT`, and `CTL_LEND_COMMIT` ([02-isa.md](02-isa.md) § 11.6; [05-memory-gc.md](05-memory-gc.md) § 11), then announces it in a `LEND` entry on the control queue.
3. **Requesting:** A task writes candidates into MegaPad working memory (64-byte feature rows or 8-byte indices into a MegaPad-resident table), posts a `RUN` entry naming the kernel ID, candidates, count, and LM-1 result address, and rings the MegaPad core via Cluster 0 Tile 0 Q1.
4. **Scoring:** A MegaPad core executes the kernel and issues `TACC.STORE` to write each 256-byte accumulator image across the link into LM-1's lent cluster SRAM (`lm1_link` admits writes strictly inside installed lend ranges), then posts a reply and rings LM-1.
5. **Waking:** LM-1's runtime wakes the waiting task, which reads scores locally at 4–8 cycles from cluster shared SRAM.

### 8.2 Results

Each 256-byte image carries little-endian lanes matching MegaPad's `docs/tile-engine.md`:

| Kernel input format | Candidates per image | Result lane |
|---------------------|:--------------------:|-------------|
| 8-bit integers | 64 | 32-bit integer |
| 16-bit integers | 32 | 64-bit integer |
| FP16, BF16 | 32 | binary32 |
| FP32 | 16 | binary64 |

LM-1 reads lanes with `LDW`/`LDR` ([02-isa.md](02-isa.md) § 11.3), converts integers with `FIX.TAG` or compares raw 64-bit keys directly (converting binary32 to order-preserving integer keys in three bitwise operations).

### 8.3 Waiting and Cost

Waiting tasks block in `RECV` while the core runs other ready hardware threads ([03-core.md](03-core.md) § 4.2). A 256-byte `TACC.STORE` completes in `39` cycles on the joined RTL bench (at matched clock); with 64-byte bursts on `mp64_extmem`, a 64-candidate × 64-byte feature batch takes `~4,046` MegaPad controller cycles (`0.4%` of bandwidth at 100 batches/s).

### 8.4 One Engine Contract

Uroko programs name no chip: on a single-chip MegaPad machine, scoring calls the identical MegaPad kernels with bit-identical results.

---

## 9. Host Link to MegaPad & Sideband

MegaPad owns all host I/O, storage, networking, and Desk display output. Every external communication on LM-1 travels through the **Host Link to MegaPad** (NoC EP3).

### 9.1 Physical and Link Layer

- **Interface:** **8-to-16 lane UCIe-class die-to-die link**. The standard Leviathan chiplet provisions **`16` lanes at `4 GT/s`** (`8.0 GB/s` raw, `~6.4 GB/s` effective per direction); a compact `8`-lane option provides `~3.2 GB/s` effective per direction.
- **Logical independence:** The logical channels below are framed over whichever lane width the package implements, preserving per-channel in-order valid/ready delivery and end-of-message framing.

### 9.2 Logical Contract (`lm1_link`, Contract Version 1)

LM-1's endpoint (`lm1_link` in `rtl/link/lm1_link.sv`) implements contract version 1 of MegaPad's `docs/chiplet-link.md` across four channel groups:

| Channel Group | Direction | Width / Units | Behavior |
|---------------|-----------|---------------|----------|
| **Host-memory request / response** | LM-1 ↔ MegaPad | 64-bit words, **64-byte (8-word) bursts** (`len = 0..255`), `cancel` | Accesses `0x0000_0000_0000`–`0x0000_FFFF_FFFF`; MegaPad's port bridge enforces lent ranges and answers `OK`, `REFUSED`, `MEM_ERROR`, or `CANCELLED`. |
| **Write to lent memory / answer** | MegaPad → LM-1 | **64-byte units** (`512` bits) + trailing `zeros`, `cancel` | Used by MegaPad `TACC.STORE`. Admitted strictly inside hardware lend ranges programmed via `CTL_LEND_BASE`/`CTL_LEND_LIMIT`/`CTL_LEND_COMMIT` targeting Cluster 0/1 global SRAM (`0x0002_1000_0000`–`0x0002_10FF_FFFF`); refused writes leave memory untouched. |
| **Bidirectional doorbells** | Both | 8-bit participant ID (`src`/`dst`), coalescing | Inbound doorbells enqueue onto Cluster 0 Tile 0 Q0 (back-pressured if full); outbound fixnums on Cluster 0 Tile 0 Q1 ring MegaPad participant `0..255`. |
| **Sideband** | Both (active in reset on `por_n`) | Dedicated control wires | `present`, `rst_n`, `stop_req`, `stopped`, `ready`, identity record (`id_req`/`id_index`/`id_ack`/`id_data`: word 0 = `0x4348_4950_0000_0001` [`"CHIP"` + v1], word 1 = `"LM1"`), `boot_addr`, `boot_len`, `boot_arg` (`CHIPCTRL`). |

### 9.3 Sideband Self-Test (BIST) and Debug

- **Built-In Self-Test (BIST, Decision 37):** MegaPad triggers LM-1's hardware BIST through the sideband (while cores are held in reset or on command) or supervisor software invokes it via `CTL_BIST_CMD` (`0x1C`). BIST verifies tile local SRAMs, dedicated tile SRAMs, Cluster 0/1 `8 MiB` shared SRAMs, crossbars, the 4-endpoint NoC, and private LPDDR4X/5 connectivity, reporting an aggregated pass/fail bitmask via sideband and `CTL_BIST_STATUS` (`0x1D`) ([03-core.md](03-core.md) § 4.4).
- **Debug sideband:** Hardware bringup and silicon characterization use a dedicated **JTAG and trace sideband port** only.

---

## 10. Boot Over the MegaPad Link

MegaPad boots LM-1 directly over the host link in seven stages:

1. **Power-on reset:** MegaPad holds `RESET_HOLD` (`rst_n` low). `lm1_link`'s sideband and identity ROM remain live on `por_n`; all lend ranges and shared-heap ranges reset clear.
2. **Identity & optional BIST:** MegaPad reads sideband identity words 0 (`"CHIP"` + v1) and 1 (`"LM1"`), confirms compatibility, and optionally triggers sideband BIST, checking for aggregated pass status before releasing reset.
3. **Host staging:** MegaPad loads the LM-1 runtime image into a read-only lent range of MegaPad external memory, writes the `CHIPCTRL` control block (Magic `"CHIPCTRL"`, version `1`, control queue pair) into read-only lent memory, writes `BOOT_ADDR`, `BOOT_LEN`, and `BOOT_ARG`, installs the lent ranges on its port bridge, and clears `RESET_HOLD` with `ENABLE` set.
4. **Hardware boot fetch (`lm1_link_boot`):** Upon reset release, `lm1_link_boot` fetches the runtime image across the host link in 64-byte (8-word) bursts into Cluster 0 shared SRAM (`0x0002_1000_0000`) and/or private LPDDR4X/5 (`0x0004_0000_0000`), then raises `boot_done` and hands the host-memory port to the runtime and the memory-write port to `lm1_link`. (A `REFUSED`/`MEM_ERROR` response raises `boot_failed` and leaves both ports closed until MegaPad resets LM-1.)
5. **Supervisor bootstrap (Cluster 0, Tile 0, Thread 0):** Starts in Supervisor mode (`CTL_PRIV_MODE = 0`), reads `CTL_BOOT_ADDR`, `CTL_BOOT_LEN`, and `CTL_BOOT_ARG`, initializes `CTL_TRAP_TABLE`, fast header templates (`CTL_TEMPLATE`), write-barrier registers (`CTL_CARD_BASE`, `CTL_CARD_SHIFT`, `CTL_GEN_BOUNDARY`), raw stack bounds (`CTL_RSP_BASE`, `CTL_RSP_LIMIT`), shared-heap ranges (`CTL_SHARED_BASE`, `CTL_SHARED_LIMIT`), lent tile-work ranges (`CTL_LEND_BASE`, `CTL_LEND_LIMIT`, `CTL_LEND_COMMIT`), and work queues.
6. **Multi-tile & dual-cluster bringup:** Bootstrap brings up remaining hardware threads on Tile 0 and tiles `1..15` across Cluster 0 and Cluster 1 via `CTL_THREAD_ARG` and `CTL_THREAD_START` (local and over NoC VC2). Each tile initializes its local nursery (`np`/`nl`), tagged/raw stacks, trap table, and templates, then enters its scheduler/work-queue loop.
7. **Service readiness:** The runtime asserts `runtime_ready` via `CTL_LINK_STATUS` (`0x1B`), then posts `OFFER` entries (for managed data, sandbox execution, and tile-work consumers) and `LEND` entries over the `CHIPCTRL` control queue.

---

## 11. Power Management

### 11.1 Power Domains

| Domain | Granularity | Description |
|--------|:-----------:|-------------|
| Tile | Per-tile | Clock gating when all 4 hardware threads are halted or parked idle |
| Cluster | Per-cluster | Clock/power gating of Cluster 1 when active workload fits inside Cluster 0 |
| LPDDR4X/5 | Channel | Self-refresh / deep power-down when active working sets stay inside the `24.5 MiB` on-chip SRAM |
| NoC & Link | Per-endpoint / PHY | Link low-power idle states when queues are quiet |

### 11.2 Operating Frequency

D8 pre-techmap timing analysis places LM-1's longest paths (`30–32` LUT6 levels) slightly below MegaPad's `mp64_bus` (`34` levels), supporting operation at or above MegaPad's `100 MHz` system clock across process nodes (`100–300 MHz` at 28 nm, `0.5–1.0 GHz` at 12 nm / 5 nm). Running LM-1 at 2×–5× MegaPad's clock hides LM-1's multi-cycle instruction latency within compact chiplet power budgets.

---

## 12. Physical Design Considerations

### 12.1 Floorplan

```
┌─────────────────────────────────────────────────────────────────────────┐
│             1× 32-bit LPDDR4X/5 PHY & Controller (EP2)                  │
├─────────────────────────────────┬───────────────────────────────────────┤
│         Cluster 0 (EP0)         │            Cluster 1 (EP1)            │
│   Tiles 0–7 (8 × 512 KiB SRAM)  │      Tiles 8–15 (8 × 512 KiB SRAM)    │
│   8-Port Crossbar               │      8-Port Crossbar                  │
│   8 MiB Dual-Port Shared SRAM   │      8 MiB Dual-Port Shared SRAM      │
│   + 34.25 KiB Ded. · 3 Engines  │      + 34.25 KiB Ded. · 3 Engines     │
├─────────────────────────────────┴───────────────────────────────────────┤
│           4-Endpoint, 3-VC NoC Spine (VC0 / VC1 / VC2, Hard QoS)        │
├─────────────────────────────────────────────────┬───────────────────────┤
│  16-Lane UCIe-Class Host Link PHY & lm1_link    │  Sideband · BIST ·    │
│           (EP3 — MegaPad-Facing Edge)           │  JTAG / Trace         │
└─────────────────────────────────────────────────┴───────────────────────┘
```

Cluster 0 and Cluster 1 sit symmetrically across the central 4-endpoint NoC spine, minimizing hop distance to both the LPDDR4X/5 PHY on the north edge and the MegaPad-facing UCIe host-link PHY on the south edge.

### 12.2 Die Area Budget (D8 RTL-Synthesized)

Area figures come directly from Yosys 0.33 / `sv2v` synthesis of LM-1 and MegaPad RTL (`fantasy-engine/dev/d8-sizing-study.md` § 2–§ 3), using placed logic densities of `1.5` / `6.5` / `28.0 MGE/mm²`, single-port 6T SRAM at `1.85` / `0.72` / `0.24 mm²/MiB`, dual-port 8T SRAM at `2.60` / `1.00` / `0.34 mm²/MiB`, and `+25%` chip-level clocking, power-grid, and pad overhead:

| Component | Budget | 5 nm (`mm²`) | 12 nm (`mm²`) | 28 nm (`mm²`) |
|-----------|--------|---:|---:|---:|
| 16 DOP tiles logic (`16 × 153.5 kGE`) + 2 clusters (`71.2 kGE`) + link/NoC/LPDDR ctrl | `~2.57 MGE` | `0.09` | `0.40` | `1.71` |
| Tile local SRAM (`16 × 512 KiB`) + dedicated tile/cluster SRAM (`500.5 KiB`) | `8.49 MiB` SP | `2.04` | `6.11` | `15.71` |
| Cluster shared SRAM (`2 × 8 MiB`) | `16.00 MiB` DP | `5.44` | `16.00` | `41.60` |
| 1× 16-lane UCIe-class Host Link PHY | 1 PHY | `0.40` | `0.80` | `1.50` |
| 1× 32-bit LPDDR4X/5 PHY | 1 PHY | `2.00` | `3.50` | `6.00` |
| **Subtotal before chip-level overhead** | **`24.5 MiB` SRAM** | **`9.97`** | **`26.81`** | **`66.52`** |
| **Total LM-1 chiplet die area (+25% overhead)** | **`T3 + M2`** | **`~12.5`** | **`~33.5`** | **`~83.1`** |
| **Ratio to MegaPad-64 die (`5.2` / `12.4` / `30.9 mm²`)** | — | **`2.41×`** | **`2.71×`** | **`2.69×`** |

Core logic accounts for under `3%` of LM-1's die area across all three process nodes; die area is governed by the `24.5 MiB` on-chip SRAM and the two external PHYs.
