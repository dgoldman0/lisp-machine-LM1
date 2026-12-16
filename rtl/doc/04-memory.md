<!-- SPDX-FileCopyrightText: 2026 Daniel Goldman -->
<!-- SPDX-License-Identifier: CC-BY-4.0 -->
# LM-1 Memory Subsystem

## Memory Hierarchy Overview

```
┌────────────────────────────────────────────────────────┐
│                       Cluster                          │
│                                                        │
│  ┌──────────┐  ┌──────────┐       ┌──────────┐        │
│  │  Tile 0  │  │  Tile 1  │  ...  │  Tile 7  │        │
│  │          │  │          │       │          │        │
│  │ ┌──────┐ │  │ ┌──────┐ │       │ ┌──────┐ │        │
│  │ │ICache│ │  │ │ICache│ │       │ │ICache│ │        │
│  │ │ 8KiB │ │  │ │ 8KiB │ │       │ │ 8KiB │ │        │
│  │ └──────┘ │  │ └──────┘ │       │ └──────┘ │        │
│  │ ┌──────┐ │  │ ┌──────┐ │       │ ┌──────┐ │        │
│  │ │ SRAM │ │  │ │ SRAM │ │       │ │ SRAM │ │        │
│  │ │256KiB│ │  │ │256KiB│ │       │ │256KiB│ │        │
│  │ └──┬───┘ │  │ └──┬───┘ │       │ └──┬───┘ │        │
│  └────┼─────┘  └────┼─────┘       └────┼─────┘        │
│       │              │                  │              │
│  ─────┴──────────────┴──────────────────┴───────       │
│                    Crossbar                            │
│  ──────────────────────┬───────────────────────        │
│                        │                               │
│                   ┌────┴─────┐                         │
│                   │  Shared  │                         │
│                   │  SRAM    │   ← dual-port           │
│                   │  2 MiB   │   (port A: crossbar     │
│                   │          │    port B: GC engines)   │
│                   └──────────┘                         │
│                                                        │
│  ┌──────────────────────────────────────────────┐      │
│  │            GC Engines                        │      │
│  │  Scanner  │  Copier  │  Fixup                │      │
│  └──────────────────────────────────────────────┘      │
└────────────────────────────────────────────────────────┘
```

---

## Tile-Local SRAM

Each tile contains a single-port SRAM (`lm1_sram_sp`) that serves as the
primary memory for the CPU core.

### Parameters

| Parameter | Default | Description |
|-----------|---------|-------------|
| `DEPTH` | 2^16 = 65,536 words | 65K × 64-bit = 512 KiB |
| `XLEN` | 64 | Word width |
| `MEM_DEPTH_LOG2` | 16 | Address bits for local SRAM |

Note: The tile parameter `MEM_DEPTH_LOG2` defaults to 15 (32K words = 256 KiB)
in the tile wrapper, but the CPU module defaults to 16 (64K words = 512 KiB).
The actual deployed size depends on synthesis parameters.

### SRAM Interface

```systemverilog
module lm1_sram_sp #(
    parameter DEPTH = 65536,
    parameter WIDTH = 64
) (
    input  logic                     clk,
    input  logic                     en,        // chip enable
    input  logic                     we,        // write enable
    input  logic [$clog2(DEPTH)-1:0] addr,      // word address
    input  logic [WIDTH-1:0]         wdata,     // write data
    input  logic [WIDTH/8-1:0]       be,        // byte enables
    output logic [WIDTH-1:0]         rdata      // read data (1-cycle latency)
);
```

- **Read latency**: 1 clock cycle (synchronous read)
- **Write latency**: 0 cycles (combinational write, data available next cycle)
- **Byte enables**: 8-bit `be` vector, one per byte of the 64-bit word
- **Technology**: Synthesizes to block RAM on FPGA, SRAM macros on ASIC

### Byte-Enable Semantics

The `be` vector gates individual byte writes within a 64-bit word. For each bit:
- `be[i] = 1`: byte `i` of `wdata` is written to memory
- `be[i] = 0`: byte `i` of memory is preserved

This enables sub-word stores (byte, halfword, word) without read-modify-write
cycles.

---

## Address Decode

### Local vs Cluster Address

The LSU decides from an access's address which memory it reaches:

```systemverilog
assign is_cluster = |req_addr[XLEN-1:MEM_DEPTH_LOG2+3];
```

If **any** address bit above the local SRAM depth is set, the access goes to
the cluster crossbar; otherwise it reaches the tile's own SRAM. The crossbar
takes the word address's low `CLUSTER_MEM_LOG2` bits as the shared SRAM's
index, so every tile reaches the shared SRAM at the same addresses.

For `MEM_DEPTH_LOG2 = 15` (256 KiB):
- Addresses `0x00000` – `0x3FFFF` → local SRAM (32K words)
- Addresses `0x40000` and above → cluster crossbar

The control unit issues the same request either way, and the LSU answers it
from either memory (see Load/Store Unit in `03-core-pipeline.md`).

### Memory Map (Tile-Centric View)

```
0x0000_0000_0000_0000 ┬───────────────┐
                      │  Local SRAM   │ 256 KiB (32K × 64-bit words)
0x0000_0000_0003_FFFF ┤               │
                      ├───────────────┤
0x0000_0000_0004_0000 │  Cluster SRAM │ Via crossbar
                      │  region       │ 2 MiB (256K × 64-bit words)
                      │               │
                      ├───────────────┤
                      │  Other tiles  │ Via crossbar + NoC (future)
                      │               │
                      └───────────────┘
```

---

## Cluster-Shared SRAM

The cluster contains a **dual-port** SRAM (`lm1_sram_dp`) shared by all
tiles and the GC engines.

### Parameters

| Parameter | Default | Description |
|-----------|---------|-------------|
| `DEPTH` | 2^18 = 262,144 words | 262K × 64-bit = 2 MiB |
| `WIDTH` | 64 | Word width |

### Dual-Port Interface

```systemverilog
module lm1_sram_dp #(
    parameter DEPTH = 262144,
    parameter WIDTH = 64
) (
    input  logic clk,
    // Port A (Crossbar / CPU access)
    input  logic                     a_en,
    input  logic                     a_we,
    input  logic [$clog2(DEPTH)-1:0] a_addr,
    input  logic [WIDTH-1:0]         a_wdata,
    input  logic [WIDTH/8-1:0]       a_be,
    output logic [WIDTH-1:0]         a_rdata,
    // Port B (GC engine access)
    input  logic                     b_en,
    input  logic                     b_we,
    input  logic [$clog2(DEPTH)-1:0] b_addr,
    input  logic [WIDTH-1:0]         b_wdata,
    input  logic [WIDTH/8-1:0]       b_be,
    output logic [WIDTH-1:0]         b_rdata
);
```

**Port A** is connected to the cluster crossbar, serving CPU memory requests.
**Port B** is connected to the GC engine top, allowing concurrent GC operations
without stalling CPU accesses.

### Why Dual-Port?

The GC engines need to read and write memory independently of CPU activity.
With a single-port SRAM, GC operations would either stall CPU cores or require
time-multiplexing (halving effective bandwidth). The dual-port design allows
GC engines to scan, copy, and fixup objects in the background while all 8
tile CPUs continue executing at full speed.

This is one of the most important hardware design decisions in the LM-1 —
it directly enables concurrent, low-pause garbage collection.

---

## Crossbar

`lm1_crossbar.sv` — the cluster's single point of order for its shared SRAM.

### Architecture

```
        Tile 0    Tile 1    Tile 2   ...   Tile 7
          │         │         │               │
          ▼         ▼         ▼               ▼
    ┌─────────────────────────────────────────────┐
    │   Round-robin grant, one request a cycle    │
    │   (none in an atomic's write-back cycle)    │
    └──────────────────┬──────────────────────────┘
                       ▼
                ┌──────────────┐      read, write with byte enables,
                │ Shared SRAM  │      CAS and FAA (read, then write
                │  Port A      │      back in the next cycle)
                └──────┬───────┘
                       ▼
        answer pipeline, LATENCY cycles from the grant
                       │
          ▼            ▼            ▼
    resp_valid[port], resp_tag (the thread), resp_data
```

### Parameters

| Parameter | Default | Description |
|-----------|---------|-------------|
| `NUM_PORTS` | 8 | Tiles served (`TILES_PER_CLUSTER`) |
| `LATENCY` | 4 | Cycles from a grant to its answer, at least 1; the cluster's `XBAR_LATENCY` |

The cluster's default latency, 4 cycles, is the low end of the 4 to 8 cycles
`spec/04-soc.md` § 5.2 gives a tile's access to cluster SRAM, and the
models' `MEMORY_LATENCY`. At 1 the answer comes from the SRAM's output in the
cycle after the grant; each cycle more adds a register stage after it.

### Protocol

A port carries one request at a time:

| Signal | Meaning |
|--------|---------|
| `req_valid` | A request waits at the port |
| `req_op` | `MEM_READ`, `MEM_WRITE`, `MEM_CAS` or `MEM_FAA` (`lm1_pkg::mem_op_t`) |
| `req_addr` | Word address; the low `CLUSTER_MEM_LOG2` bits index the SRAM |
| `req_wdata` | A write's lanes, CAS's new value, FAA's delta |
| `req_cmp` | CAS's expected value |
| `req_be` | A write's byte enables |
| `req_tag` | The thread that made the request |
| `req_ready` | The request is granted this cycle |
| `resp_valid`, `resp_tag`, `resp_data` | An answer for this port: the tag its request carried, and the word as it stood before the request (zero for a write) |

1. A request waits at its port, with `req_valid` high, until the crossbar
   grants it (`req_ready`); the core holds it in its request register
   meanwhile, so no request is lost.
2. The crossbar grants one port a cycle, in round-robin order from the port
   after the last granted. The granted request drives SRAM port A at once: a
   read latches its word, a write writes the bytes its enables select.
3. A CAS or FAA reads its word at its grant. In the next cycle the crossbar
   compares or adds by `lm1_pkg::atomic_stores` and `atomic_value`, writes the
   result back through port A when the rule says so, and grants nothing, so no
   access comes between the read and the write.
4. Every request is answered `LATENCY` cycles after its grant, at its own
   port, with its own tag. Answers leave in grant order, so several are in
   flight at once, for one port as for several, and each returns to the
   thread that made its request.

### Arbitration Logic

```systemverilog
// Round-robin scan from rr_ptr; nothing in an atomic's write-back cycle
for (int i = 0; i < NUM_PORTS; i++) begin
    automatic int idx = (int'(rr_ptr) + i) % NUM_PORTS;
    if (!s1_atomic && req_valid[idx] && !grant_valid) begin
        grant_valid = 1'b1;
        grant_idx   = idx;
    end
end
```

### The Order It Keeps

The grants are the points at which the tiles' accesses to the shared SRAM
take their places in the cluster's one order (`spec/05-memory-gc.md` § 6.1):
port A serves the tiles one request a cycle, and a write's bytes and an
atomic's write-back reach the SRAM before the next grant. A core keeps one
access in flight for each of its threads, so each thread's accesses are
granted in its program order. The movement engines and the host link's write
port use port B, outside that order, under the collector's and the lending
rules (`spec/05-memory-gc.md` § 6.1).

### Limitations

- **One port for the tiles**: the tiles share 64 bits a cycle of the shared
  SRAM, and an atomic takes two cycles of it.
- **One request register per core**: a core's threads hand the crossbar one
  request at a time, so a thread whose request finds the register full waits
  until the crossbar grants the one in it; answers return in any number.

---

## Memory Port Priority in the CPU

The tile SRAM has a single port shared by three consumers. The CPU's memory
port mux resolves contention with a fixed priority scheme:

```
Priority 1 (highest): External memory port
    Used for: program loading, debug reads/writes
    Signals:  ext_mem_en, ext_mem_we, ext_mem_addr, ext_mem_wdata
    BE:       0xFF (always full-word)

Priority 2: I-Cache fill sequencer
    Used for: filling cache lines on miss
    Signals:  icfill_sram_en, icfill_sram_addr
    Access:   Read-only (loads 8 words × 64-bit per fill)

Priority 3 (lowest): LSU (local access only)
    Used for: CPU load/store instructions, and the write-back of a
              local CAS.TAGGED or FAA
    Signals:  mem_en, mem_we, mem_be, mem_addr_lsu, mem_wdata_lsu
    Access:   Read/write with byte enables

Not routed to local SRAM: cluster addresses
    Cluster-bound accesses bypass local SRAM entirely
    and route through the crossbar interface.
```

### Contention Behavior

A fill runs only while the control unit waits in `S_FETCH` for the missed
instruction, so the LSU issues nothing to the local SRAM during one; a
cache-miss fill (16 cycles for 8 words) delays the instruction it fetches.
Cluster-bound accesses use the crossbar, a separate path.

External memory access (program loading) has highest priority and can preempt
both I-Cache fills and LSU operations. In practice, external access only
happens before program execution begins.

---

## Sub-Word Memory Access

The LM-1 supports byte (8-bit), halfword (16-bit), and word (32-bit) loads
and stores in addition to the native 64-bit word operations.

### Store Path

Sub-word stores use byte enables to write a subset of the 64-bit word:

```
STORE_BYTE (at addr):
  be    = 8'h01 << addr[2:0]          (1 byte at offset 0-7)
  wdata = {8{value[7:0]}}             (byte replicated 8x)

STORE_HALF (at addr):
  be    = 8'h03 << {addr[2:1], 1'b0}  (2 bytes, aligned to halfword)
  wdata = {4{value[15:0]}}            (halfword replicated 4x)

STORE_WORD (at addr):
  be    = addr[2] ? 8'hF0 : 8'h0F     (upper or lower 4 bytes)
  wdata = {2{value[31:0]}}            (word replicated 2x)
```

The replication strategy means the correct data is always present in the
lane that the byte enable selects. This avoids a barrel shifter on the
write path. The same lanes and enables travel through the crossbar to the
cluster's shared SRAM, so a narrow store there writes only its own bytes as
well, and narrow stores of different bytes of one word, from any tiles at
once, all keep their bytes (`spec/05-memory-gc.md` § 6.2).

### Load Path

Sub-word loads extract the requested bytes from the full 64-bit read:

```
LOAD_BYTE:
  result = {56'b0, rdata[addr[2:0]*8 +: 8]}     (select 1 byte, zero-extend)

LOAD_HALF:
  offset = {addr[2:1], 1'b0}
  result = {48'b0, rdata[offset*8 +: 16]}        (select 2 bytes, zero-extend)

LOAD_WORD:
  result = addr[2] ? {32'b0, rdata[63:32]}       (upper word)
                   : {32'b0, rdata[31:0]}         (lower word)
```

All sub-word loads are **zero-extended** (not sign-extended). The compiler
must add explicit sign extension if needed.

### Instruction Fetch

Instruction fetch (`LSU_OP_IFETCH`) uses the same word-select logic as
`LOAD_WORD` — it extracts a 32-bit instruction from either the upper or
lower half of the 64-bit SRAM word, based on `addr[2]`:

```
inst = addr[2] ? rdata[63:32] : rdata[31:0]
```

This is because instructions are 32 bits but SRAM words are 64 bits, so
each SRAM word holds 2 instructions.

---

## I-Cache Organization

### Structure

```
┌─────────────────────────────────────────────────────────────┐
│                     I-Cache (8 KiB)                         │
│                                                             │
│  ┌───────────────────────────────────────────────────────┐  │
│  │ Line 0:  Tag  V  │ Word0 │ Word1 │...│ Word7 │       │  │
│  │ Line 1:  Tag  V  │ Word0 │ Word1 │...│ Word7 │       │  │
│  │ Line 2:  Tag  V  │ Word0 │ Word1 │...│ Word7 │       │  │
│  │  ...                                                  │  │
│  │ Line 15: Tag  V  │ Word0 │ Word1 │...│ Word7 │       │  │
│  └───────────────────────────────────────────────────────┘  │
│                                                             │
│  16 lines × 8 words × 64 bits = 8192 bytes                 │
│  Line select: addr[9:6]   (4 bits for 16 lines)            │
│  Word select: addr[5:3]   (3 bits for 8 words)             │
│  Byte select: addr[2:0]   (3 bits, instruction alignment)  │
│  Tag:         addr[XLEN-1:10]                               │
└─────────────────────────────────────────────────────────────┘
```

### Hit Logic

```systemverilog
line_idx   = fetch_addr[9:6];
word_idx   = fetch_addr[5:3];
tag_match  = (tag_store[line_idx] == fetch_addr[XLEN-1:10]);
cache_hit  = tag_match && valid[line_idx];
fetch_data = data_store[line_idx][word_idx];  // 64-bit word
```

The fetched 64-bit word contains two 32-bit instructions. The CPU selects
the correct instruction using `addr[2]` (see instruction fetch above).

### Fill Protocol

On a miss:
1. I-Cache asserts `fill_req` with `fill_addr` = missed address
2. Fill sequencer reads 8 consecutive words from tile SRAM
3. Each word is written to the cache via `fill_valid` + `fill_data`
4. On the 8th word, `fill_done` asserts
5. I-Cache marks the line valid and retries the fetch

### Coherence

There is no cache coherence protocol. The I-Cache must be explicitly
invalidated (flushed) when code is modified in memory. This is acceptable
because the LM-1 targets GC'd language runtimes where code is typically
immutable after loading.

---

## Memory Consistency Model

`spec/05-memory-gc.md` § 6 states the model: every access of every thread of
a cluster takes effect at one instant between its issue and its answer, in
one order for the whole cluster that keeps each thread's program order, so the
cluster's memory is sequentially consistent. The RTL keeps it at three points:

1. **One order at the crossbar.** Port A of the shared SRAM serves the tiles
   one granted request a cycle (see Crossbar above), and a tile's own SRAM has
   one port for its core.
2. **One access in flight per thread.** Every access is answered, a store's
   included: a local one in the cycle after the LSU takes it, a cluster one
   `LATENCY` cycles after its grant. The control unit issues a thread's next
   access only after it has taken the answer to the last, and the LSU holds an
   ungranted request in its register, so no access is lost or overtaken. A
   thread waiting on the cluster parks while another runs
   (`03-core-pipeline.md`, FGMT Threading), so the core's threads keep up to
   four accesses in flight, one each.
3. **Nothing between.** No data cache and no store buffer: a store's bytes are
   in the SRAM when it is granted.

### Atomics

`CAS.TAGGED` and `FAA` each go to the memory that holds their word as one
request, which reads the word, decides by `lm1_pkg::atomic_stores`, writes
`lm1_pkg::atomic_value` back when it stores, and answers with the word as it
stood:

```
CAS (expected, new):  stores new        when word == expected
FAA (delta):          stores word+delta when word and delta are fixnums
```

- **Cluster SRAM:** the crossbar reads at the grant and writes back in the next
  cycle, granting nothing in that cycle.
- **The tile's own SRAM:** the LSU reads, and writes back in the answering
  cycle, before it takes another access.

The control unit issues the request from `S_MEM` and finishes in
`S_MEM_WAIT`: `CAS.TAGGED` writes `t` or `nil` from the comparison of the old
word with the expected value, and sends a stored reference through the write
barrier (`S_BARRIER_CHECK`), as `ST.WB` does; `FAA` writes the old word, or
traps `TRAP_NOT_FIXNUM` when the word or the delta is not a fixnum, in which
case the memory stored nothing. Both are atomic across every tile of the
cluster.
