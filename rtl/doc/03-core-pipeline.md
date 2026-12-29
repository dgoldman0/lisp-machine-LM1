<!-- SPDX-FileCopyrightText: 2026 Daniel Goldman -->
<!-- SPDX-License-Identifier: CC-BY-4.0 -->
# LM-1 Core Pipeline

## Overview

The LM-1 core is a **multi-cycle FSM processor**, not a pipelined one. Each instruction
passes through a variable-length sequence of states depending on its complexity.
There is no pipeline hazard logic, no bypass network, no branch predictor, and no
speculation. Instead, the core uses **fine-grained multithreading (FGMT)** to hide
latency — 4 hardware threads share the datapath, switching every instruction boundary.

```
  ┌──────────┐   ┌──────────┐   ┌──────────┐   ┌──────────┐
  │ Thread 0 │──▶│ Thread 1 │──▶│ Thread 2 │──▶│ Thread 3 │──▶ (wrap)
  └──────────┘   └──────────┘   └──────────┘   └──────────┘
  Each completes its full instruction before the next runs.
```

## Datapath Block Diagram

```
                    ┌─────────────────────────────────────────┐
                    │              lm1_cpu                     │
                    │                                         │
  inst from         │   ┌──────────┐      ┌───────────┐      │
  I-Cache ─────────▶│──▶│ Decoder  │─────▶│ Control   │      │
                    │   └──────────┘      │  FSM      │      │
                    │        │            │ (46 states)│      │
                    │        ▼            └─────┬─────┘      │
                    │   ┌──────────┐            │            │
                    │   │ Regfile  │◀───────────┘            │
                    │   │ 128×64   │ rd/wr                   │
                    │   │ (4×32)   │                         │
                    │   └──┬──┬────┘                         │
                    │      │  │                              │
                    │      ▼  ▼                              │
                    │   ┌──────────┐      ┌───────────┐      │
                    │   │   ALU    │      │  Branch   │      │
                    │   │  +div    │      │ Evaluator │      │
                    │   └──────────┘      └───────────┘      │
                    │        │                               │
                    │        ▼                               │
                    │   ┌──────────┐      ┌───────────┐      │
                    │   │   LSU    │─────▶│ Tile SRAM │      │
                    │   └──────────┘      │ / Xbar    │      │
                    │                     └───────────┘      │
                    │                                         │
                    │   ┌──────────┐  ┌──────────┐  ┌──────┐ │
                    │   │ IC Table │  │Tmpl Table│  │ MsgQ │ │
                    │   │  64-ent  │  │ 256-ent  │  │ 4×512│ │
                    │   └──────────┘  └──────────┘  └──────┘ │
                    └─────────────────────────────────────────┘
```

---

## Instruction Flow: State by State

### 1. Fetch — `S_FETCH`

The FSM begins each instruction by requesting the I-Cache:

```
S_FETCH:
  assert icache_fetch_req with addr = pc
  if icache_fetch_valid:
      inst_latched = icache_fetch_data
      increment IC hit counter
      → S_DECODE
  else:
      stay in S_FETCH (I-Cache fill runs in parallel)
```

On a cache miss, the I-Cache raises `fill_req`. The **fill sequencer** in
`lm1_cpu` reads 8 consecutive 64-bit words from tile SRAM into the cache line.
While the fill runs, the FSM stays in `S_FETCH` polling `icache_fetch_valid`
each cycle.

**Legacy path (`S_FETCH_WAIT`):** The original pre-cache path issued a direct
LSU instruction fetch and waited for `lsu_valid`. This path remains as
fallback but is not exercised in normal operation.

### 2. Decode — `S_DECODE`

The decoder is purely **combinational** — it continuously decodes `inst_latched`.
The `S_DECODE` state latches the decoded fields and reads register operands:

```
S_DECODE:
  dr = decoded instruction (opcode, rd, rs1, rs2, func, imm16)
  imm_r = sign_extend(imm16)
  Read rd  via regfile port A → opa (for 3-operand ops and stores)
  Read rs1 via regfile port B → opb
  → S_EXECUTE
```

The register file uses **asynchronous reads** (combinational), so operands
are available the same cycle they're requested.

### 3. Execute — `S_EXECUTE`

This is the big dispatch state. The opcode determines the next state:

| Category | Instructions | Next State(s) |
|----------|-------------|----------------|
| ALU ops | ARITH_RAW, BITWISE, ARITH_FIX, ADD_FIX_IMM, CMP_TAGGED, TST | `S_ALU_WAIT` |
| Simple imm | LI, LUI | Direct writeback → `S_FETCH` |
| Raw memory | LDR, STR, LDB, STB, LDH, STH, LDW, STW | `S_MEM` → `S_MEM_WAIT` |
| Atomics | CAS_TAGGED, FAA | `S_MEM` (one atomic request) → `S_MEM_WAIT` → `S_BARRIER_CHECK` for a reference CAS stored |
| Tagged loads | LD, LD_CAR_CDR | ref check → `S_FIELD_MEM` → `S_FIELD_WAIT` |
| Tagged stores | ST | ref check → `S_FIELD_MEM` → `S_FIELD_WAIT` |
| Write-barrier | ST_WB, ST_CAR_CDR | ref check → `S_FIELD_MEM` → `S_FIELD_WAIT` → `S_BARRIER_CHECK` |
| Branches | BR, BR_COND | Evaluate → update `pc_n` → `S_FETCH` |
| Calls | CALL_DIRECT, CALL_REG | `S_PUSH_FRAME_0` (3 store states) → target |
| Calls | CALL_IC, TAILCALL_IC | `S_HDR_READ` → `S_IC_DISPATCH` |
| Calls | CALL_CLOSURE | `S_HDR_READ` → `S_CLOS_CODE_RD` → frame push |
| Return | RET | `S_POP_FRAME_0` chain (3 loads) |
| Allocation | ALLOC, ALLOC_CONS, ALLOCV, ALLOC_CLOSURE | Nursery check → `S_ALLOC_HDR` → zero-fill loop |
| Stack multi | PUSH_MULTI, POP_MULTI | `S_MULTI_ITER` loop |
| Queue | SEND, RECV, TRY.RECV | Own queue: direct, trap, wait (an empty RECV ends its turn unretired), or `S_SEND/RECV_WAIT`; another tile's: `S_SEND/RECV_WAIT` |
| GC commands | ENQ_SCAN/COPY/FIXUP/COMPACT | Issue cmd → `S_FETCH` or `S_ENQ_WAIT` |
| System | TRAP, ERET, SYS_INFO, HALT_NOP | Various |

During `S_EXECUTE`, the `rs2` register is read via port A (it wasn't read in
`S_DECODE` since only `rd` and `rs1` were needed for the common case).

### 4. ALU Wait — `S_ALU_WAIT`

Single-cycle operations: ALU sets `alu_valid` and `alu_result` immediately.
The FSM writes the result to the register file and transitions to `S_FETCH`.

Multi-cycle operations (DIV/MOD): The ALU's internal divider FSM runs for
**64 clock cycles** (1 bit per cycle, shift-and-subtract). The control FSM
polls `alu_valid` each cycle. On completion, the result is written back.

If the ALU raises `alu_trap`, the FSM keeps the PC at the faulting
instruction, which `S_TRAP_LOOKUP` saves, captures the trap code and transitions
to `S_TRAP_LOOKUP` instead.

### 5. Memory Access — `S_MEM` / `S_MEM_WAIT`

For raw loads and stores:

```
S_MEM:
  Issue LSU request (op, addr, wdata, and CAS's expected value)
  When the LSU takes it (lsu_ready) → S_MEM_WAIT

S_MEM_WAIT:
  Wait for lsu_valid
  If load: writeback lsu_rdata to rd
  → S_FETCH
```

For sub-word operations (LDB/LDH/LDW/STB/STH/STW), the LSU handles byte
enable generation and sub-word extraction internally. The control FSM simply
issues the appropriate LSU opcode.

Every access is answered, a store's included, and every state that issues a
request moves on only when the LSU takes it, which a cluster access may wait
for while another thread's request holds the core's request register. A state
that issues a request and changes a register, as the frame pushes and
`PUSH.MULTI` move SP, does so only in the cycle the LSU takes the request.

`CAS.TAGGED` and `FAA` issue one atomic request each (`LSU_CAS`, `LSU_FAA`):
the memory that holds the word reads it, decides, writes the result back and
answers with the word as it stood (`04-memory.md`, Atomics). `S_EXECUTE`
reads `CAS.TAGGED`'s new value, Rt_new in bits 10:6, on register port B.
`S_MEM_WAIT` writes `t` or `nil`, or `FAA`'s old word, or traps
`TRAP_NOT_FIXNUM` for `FAA`, and sends a reference `CAS.TAGGED` stored on to
`S_BARRIER_CHECK`, as `ST.WB`'s store goes.

### 6. Tagged Field Access — `S_FIELD_MEM` / `S_FIELD_WAIT`

Before entering field access, the FSM **type-checks** the base register:

```
S_EXECUTE (for LD/ST):
  if !is_any_ref(opa):
      trap TRAP_NOT_REF
  else:
      ta = ref_address(opa) + imm * 8
      → S_FIELD_MEM
```

For cons operations, the check is `is_cons()` and the trap is `TRAP_NOT_CONS`.

### 7. Write Barrier — `S_BARRIER_CHECK` / `S_BARRIER_MARK`

After a `ST.WB`, `ST.CAR` or `ST.CDR` store completes, with `ta` holding
the address of the stored word:

```
S_BARRIER_CHECK:
  If the stored value is a reference with address < gen_boundary (young)
  AND ta >= gen_boundary (the word, and so its container, is old):
      card_addr = card_table_base + (ta >> card_shift)
      → S_BARRIER_MARK (store 0xFF to card_addr via LSU_STORE_BYTE)
  Else:
      → S_FETCH (filtered out)

S_BARRIER_MARK:
  → S_BARRIER_MARK_W (wait for store)
  → S_FETCH
```

The barrier increments either `ctr_barrier_fire` (dirty path) or
`ctr_barrier_filt` (filtered path) for profiling.

### 8. Call/Return Frames

**CALL_DIRECT** pushes a 2-word frame:

```
S_PUSH_FRAME_0:  mem[SP-8] = LR     (save return address)
S_PUSH_FRAME_W0: wait
S_PUSH_FRAME_1:  mem[SP-16] = FP    (save frame pointer)
S_PUSH_FRAME_W1: wait
S_PUSH_FRAME_2:  LR = return_addr; FP = SP-16; SP = SP-16
                  pc = target
                  → S_FETCH
```

**RET** restores the frame:

```
S_POP_FRAME_0:   Load FP from mem[FP]     (saved frame pointer)
S_POP_FRAME_W0:  Wait; FP ← rdata
                 Load LR from mem[FP+8]    (saved return address)
S_POP_FRAME_1:   Wait; LR ← rdata; SP = FP+16
S_POP_FRAME_W1:  Wait
S_POP_FRAME_2:   PC = LR; → S_FETCH
```

### 9. Allocation Sequence

```
S_EXECUTE (ALLOC):
  Read template header from tmpl_table[imm]
  total_words = template_size + n_extra
  if NP + total_words*8 > NL:
      trap TRAP_NURSERY_OVERFLOW
  aa = NP            (base address)
  anw = total_words
  → S_ALLOC_HDR

S_ALLOC_HDR:   mem[aa] = header_word (with patched size)
S_ALLOC_HDR_W: wait
S_ALLOC_ZERO:  mem[ta] = 0  (zero one word; ta steps from aa + 8)
S_ALLOC_ZERO_W: wait; acnt--; if acnt > 0 → S_ALLOC_ZERO
S_ALLOC_INIT:  Type-specific init (cons car, closure code ptr)
S_ALLOC_DONE:  Rd = make_ref(aa); NP += total_words * 8
               increment alloc counter; → S_FETCH
```

The zero-fill loop runs one store per word. For a 4-word object, this is
4 stores × 2 cycles = 8 cycles for the zero fill alone. `acnt` counts the
payload words left and is as wide as the header's 16-bit size field, so
every payload word of any object a header can describe is zeroed.

### 10. Inline Cache Dispatch

```
S_HDR_READ:    Load header from mem[ref_address(receiver)]
S_HDR_WAIT:    Extract shape_id from header[55:24]
               Lookup (callsite_pc, shape_id) in IC table
S_IC_DISPATCH: If hit → push frame (CALL_IC) or jump (TAILCALL_IC)
               If miss → trap TRAP_IC_MISS
```

Miss handling is in software: the trap handler resolves the method, then
executes `IC.INSTALL` to insert the entry for future fast-path hits.

---

## The Control FSM — All 52 States

The heart of the processor is a 52-state FSM in `lm1_control.sv` (~2,700 lines).
The state register is 6 bits wide. Here is every state with its role:

| # | State | Cycles | Role |
|---|-------|--------|------|
| 0 | `S_RESET` | 1 | Initialize; activate thread 0 only |
| 1 | `S_FETCH` | 1+ | I-Cache fetch request; wait on miss |
| 2 | `S_FETCH_WAIT` | 1 | Legacy LSU fetch path |
| 3 | `S_DECODE` | 1 | Latch decoded fields, read rd/rs1 |
| 4 | `S_EXECUTE` | 1 | Big opcode dispatch, read rs2 |
| 5 | `S_ALU_WAIT` | 1-65 | Wait for ALU result (div = 64 cycles) |
| 6 | `S_MEM` | 1+ | Issue LSU load/store or atomic |
| 7 | `S_MEM_WAIT` | 1+ | Wait for the LSU's answer |
| 8 | `S_FIELD_MEM` | 1+ | Tagged field load/store issue |
| 9 | `S_FIELD_WAIT` | 1+ | Tagged field LSU answer |
| 10–14 | `S_PUSH_FRAME_*` | 5 | Save LR/FP, set new frame |
| 15–20 | `S_POP_FRAME_*` | 6 | Restore LR/FP/SP |
| 21–24 | `S_MULTI_*` | N | Push/pop multiple registers |
| 25–34 | `S_ALLOC_*` | 6-40+ | Object allocation + zero fill |
| 35–36 | `S_HDR_READ/WAIT` | 2 | Read object header (IC, closure, shape) |
| 37–38 | `S_CLOS_CODE_*` | 2 | Read closure code pointer |
| 39 | `S_IC_DISPATCH` | 1 | IC hit/miss resolution |
| 40–42 | `S_BARRIER_*` | 1-3 | Write barrier check + card mark |
| 43–44 | `S_SEND/RECV_WAIT` | 1+ | SEND or RECV on a queue the router holds, or on another tile's |
| 45 | `S_TRY_RECV_WB` | 1 | Non-blocking receive writeback |
| 46 | `S_ENQ_WAIT` | 1+ | Wait for GC engine acceptance |
| 47 | `S_FENCE_GC` | 1+ | Wait for GC engines idle |
| 48–49 | `S_TRAP_*` | 2 | Trap handler lookup + dispatch |
| 50 | `S_HALTED` | ∞ | Terminal (per-thread or full halt) |
| 51 | `S_IDLE` | 1+ | Every active thread is parked on the cluster; resume the first answered |

The cycle counts are those of the tile's own SRAM; an access to the cluster's
waits in its issuing state for the core's request register and in its waiting
state for the crossbar's answer, `XBAR_LATENCY` cycles after its grant, a wait
in which the thread parks while another thread is ready (FGMT Threading).

### Typical Cycle Counts

| Instruction | Cycles | Notes |
|-------------|--------|-------|
| LI, LUI, NOP | 4 | FETCH + DECODE + EXECUTE + FETCH |
| ADD.FIX, SUB.FIX | 5 | + ALU_WAIT |
| LDR (hit) | 6 | + MEM + MEM_WAIT |
| STR | 6 | + MEM + MEM_WAIT |
| LD (tagged) | 6 | Ref check + FIELD_MEM + FIELD_WAIT |
| ST.WB, ST.CAR, ST.CDR (no barrier) | 7 | + BARRIER_CHECK (filtered) |
| ST.WB, ST.CAR, ST.CDR (barrier fires) | 9 | + BARRIER_MARK + BARRIER_MARK_W |
| CALL_DIRECT | 9 | + 5 frame-push states |
| RET | 9 | + 5 frame-pop states |
| CALL_IC (hit) | 11 | + HDR_READ + HDR_WAIT + IC_DISPATCH + frame |
| CALL_IC (miss) | ~8 + trap | HDR + trap lookup |
| ALLOC (4-word) | ~16 | HDR + 4×zero + init + done |
| DIV.FIX | ~68 | 64-cycle divider |
| BR (taken) | 4 | Same as LI |
| PUSH_MULTI (8 regs) | ~20 | 8 iterations × ~2.5 cycles |

With 4 threads in FGMT, the effective throughput is 4× these numbers
(modulo memory port contention).

---

## Decoder Detail

The decoder (`lm1_decoder.sv`) is purely combinational. It extracts fields
from the 32-bit instruction and generates control signals.

### Field Extraction

```
instruction[31:26] → opcode (6 bits)
instruction[25:21] → rd     (5 bits)
instruction[20:16] → rs1    (5 bits)
instruction[15:11] → rs2    (5 bits)
instruction[10:6]  → func   (5 bits)
instruction[15:0]  → imm16  (16 bits, sign-extended)
instruction[10:0]  → imm11  (11 bits)
instruction[25:0]  → raw26  (26 bits)
```

### Control Signals

| Signal | When Set |
|--------|----------|
| `rf_we` | Instructions that write a result to `rd` |
| `rf_rd_rs2` | 3-operand instructions needing `rs2` |
| `is_alu_op` | Result comes from ALU |
| `is_mem_load` | Load from memory → `rd` |
| `is_mem_store` | Store to memory |
| `is_branch` | Affects PC (branch/jump) |
| `is_alloc` | Allocation instruction |
| `is_multi_cycle` | Requires multi-state sequencing |
| `is_nop` | No-op (prefetch, NOP, FENCE.GC) |

### Instruction Latch

The decoder doesn't have its own register. Instead, the control FSM manages
`inst_latched` (32-bit register in `lm1_cpu`). It's updated via `inst_latch_en` /
`inst_latch_data` when a valid instruction arrives from either the I-Cache or
the LSU fallback path. The decoder continuously decodes whatever is in the latch.

---

## Register File

`lm1_regfile.sv` — 128 × 64-bit registers organized as 4 banks of 32.

### Architecture

```
Thread 0: regs[0:31]    → addresses 0x00–0x1F
Thread 1: regs[0:31]    → addresses 0x20–0x3F
Thread 2: regs[0:31]    → addresses 0x40–0x5F
Thread 3: regs[0:31]    → addresses 0x60–0x7F
```

Bank select: `banked_addr(tid, ridx) = {tid[1:0], ridx[4:0]}`

### Ports

| Port | Direction | Timing |
|------|-----------|--------|
| Read A (rd_addr1) | Combinational | Used for: rd operand, rs2 in execute, debug |
| Read B (rd_addr2) | Combinational | Used for: rs1 operand, debug readout |
| Write (wr_addr, wr_data, wr_en) | Synchronous (posedge) | Single write per cycle |

### Write-Through Bypass

Both read ports implement combinational forwarding:

```systemverilog
assign rd_data1 = (w_en && rd_addr1 == w_addr) ? w_data : mem[rd_addr1];
assign rd_data2 = (w_en && rd_addr2 == w_addr) ? w_data : mem[rd_addr2];
```

This eliminates read-after-write hazards within the same cycle.

### No Hardwired Zero

Unlike RISC-V (which hardwires `x0=0`), the LM-1 has no zero register.
All 32 registers per thread are fully general-purpose. This is a deliberate
choice: the tagged-word ISA needs `nil` (0x05), not zero, as its
"default" value, so a hardwired zero register would be less useful.

---

## ALU Detail

`lm1_alu.sv` — Arithmetic, logic, comparison, and type-test operations.

### Operation Categories

**Raw 64-bit (untagged):**
- ADD, SUB, MUL: single-cycle
- DIV, MOD: 64-cycle iterative divider

**Tagged fixnum:**
- ADD.FIX, SUB.FIX: single-cycle with overflow detection
- MUL.FIX: single-cycle (untag × tagged into a 128-bit product, which traps
  `FIXNUM_OVERFLOW` unless it fits a signed 64-bit word)
- DIV.FIX: 64-cycle (untag both, divide, retag quotient; the most negative
  fixnum over -1 traps `FIXNUM_OVERFLOW`, and the divider starts only on two
  fixnums)

**Bitwise:**
- AND, OR, XOR, NOT, SHL, SHR, ASR: single-cycle

**Type tests (TST):**
- Tests tag bits against 8 type constants (fixnum, ref, cons, special, nil, char, sfloat, header)
- Result: `VAL_T` or `VAL_NIL`

**Shape test (TST_SHAPE):**
- Reads header from memory (handled by FSM, not ALU)
- Compares `shape_id` field

**Comparison (CMP_TAGGED):**
- CMP: signed fixnum → tagged -1/0/+1; identity compare for refs
- EQ: bitwise equality → `VAL_T` / `VAL_NIL`

### The Divider

The divider is a sequential shift-and-subtract unit:

```
DIV_IDLE → (start) → DIV_RUNNING → (64 cycles) → DIV_DONE → DIV_IDLE
```

Internal state: 64-bit quotient `div_q`, 64-bit remainder `div_r`,
6-bit counter `div_count`. Each cycle shifts the dividend left by 1 bit
into the remainder, conditionally subtracts the divisor, and shifts
the result bit into the quotient.

Division by zero is detected at start and immediately produces
`DIV_DONE` with `div_by_zero = 1`.

### Overflow Detection

For tagged fixnum arithmetic:

```
ADD overflow: (a_sign == b_sign) && (a_sign != result_sign)
SUB overflow: (a_sign != b_sign) && (b_sign == result_sign)
MUL overflow: result[0] != 0  (tag bit should be 0 for valid fixnum)
```

---

## Branch Evaluator

`lm1_branch.sv` — Condition evaluation and target computation.

### Target Calculation

```
target = pc + sign_extend(offset[15:0]) << 2
```

The offset is in **words** (4 bytes each). The shift converts to bytes.
Maximum branch range: ±128 KiB from current PC.

### Conditions

| Code | Name | Test |
|------|------|------|
| 0 | `BR_T` (Truthy) | `val ≠ VAL_NIL && val ≠ 0` |
| 1 | `BR_NIL` | `val == VAL_NIL` (exact 64-bit match) |
| 2 | `BR_FIX_LT` | Fixnum < 0: `!val[0] && val[63]` |
| 3 | `BR_FIX_EQ` | Equal to zero: `val == 0` |
| 4 | `BR_FIX_GT` | Fixnum > 0: `!val[0] && !val[63] && val ≠ 0` |
| 5 | `BR_EQ_Z` | Word-zero: `val == 64'h0` |

The truthy test is the most important: it follows Lisp semantics where
everything except `nil` and fixnum-zero is considered true.

---

## Load/Store Unit

`lm1_lsu.sv` — carries the control unit's accesses to the tile's own SRAM and,
through the crossbar, to the cluster's shared SRAM, with sub-word support.

### Operations

| Code | Operation | Read/Write | Width |
|------|-----------|------------|-------|
| 0 | `NONE` | — | — |
| 1 | `IFETCH` | Read | 32-bit instruction |
| 2 | `LOAD64` | Read | 64-bit word |
| 3 | `STORE64` | Write | 64-bit word |
| 4 | `LOAD32` | Read | 32-bit (for LI32) |
| 5 | `LOAD_BYTE` | Read | 8-bit, zero-extended |
| 6 | `STORE_BYTE` | Write | 8-bit |
| 7 | `LOAD_HALF` | Read | 16-bit, zero-extended |
| 8 | `STORE_HALF` | Write | 16-bit |
| 9 | `LOAD_WORD` | Read | 32-bit, zero-extended |
| 10 | `STORE_WORD` | Write | 32-bit |
| 11 | `CAS` | Read, then write | 64-bit, one atomic request |
| 12 | `FAA` | Read, then write | 64-bit, one atomic request |

### Two Paths

The LSU decides by the address (`04-memory.md`, Address Decode):

```
Own SRAM:  L_IDLE → (read or atomic) → L_READ  → answer, an atomic's write-back
                  → (write)          → L_STORE → answer
Cluster:   request register → crossbar grant → answer with the thread's tag
           → the thread's record → the control unit takes it
```

- **Own SRAM.** One access at a time, answered in the cycle after the LSU
  takes it. A local `CAS` or `FAA` reads its word and, in the answering cycle
  `L_READ`, writes the result back by `lm1_pkg::atomic_stores` and
  `atomic_value`.
- **Cluster.** The LSU holds one request register for the core: a request
  waits there until the crossbar grants it, and `req_ready` stays low for a
  new cluster request while it is full. The request carries the thread
  (`thread`, the control unit's `cur_thread`) as its tag. Each thread has a
  record (`rec_busy`, `rec_done`, the answer, and the op and byte offset for a
  narrow load's extraction). The answer the crossbar returns with a thread's
  tag lands in that thread's record; the LSU offers the running thread's
  answer as `resp_valid`, at once when it arrives while the thread waits, and
  frees the record when the control unit takes it (`resp_take`, raised in the
  waiting states). `remote` says the running thread's access is in flight at
  the cluster, and `answered` which threads' answers wait in their records.

### Byte Enable Generation

The SRAM is 64-bit wide. For sub-word stores, the LSU generates byte enables,
which reach the tile's own SRAM and, through the crossbar, the shared SRAM:

| Store Type | Byte Enable Pattern |
|------------|-------------------|
| STORE64 | `0xFF` (all bytes) |
| STORE_BYTE | `0x01 << addr[2:0]` |
| STORE_HALF | `0x03 << {addr[2:1], 0}` |
| STORE_WORD | `addr[2] ? 0xF0 : 0x0F` |
| CAS, FAA | `0xFF` |

Store data is replicated across the 64-bit word so the correct byte lane
always has the right value regardless of alignment.

### Sub-Word Extraction (Loads)

| Load Type | Extraction |
|-----------|-----------|
| LOAD64, CAS, FAA | Full 64-bit word |
| LOAD_BYTE | `{56'b0, rdata[addr_low*8 +: 8]}` |
| LOAD_HALF | `{48'b0, rdata[half_offset*8 +: 16]}` |
| LOAD_WORD, LOAD32 | `addr[2] ? {32'b0, rdata[63:32]} : {32'b0, rdata[31:0]}` |
| IFETCH | The full word, and the instruction from its half that `addr[2]` selects |

-----------|-----------|
| LOAD64 | Full 64-bit `rdata` |
| LOAD_BYTE | `{56'b0, rdata[addr_low*8 +: 8]}` |
| LOAD_HALF | `{48'b0, rdata[half_offset*8 +: 16]}` |
| LOAD_WORD | `addr[2] ? {32'b0, rdata[63:32]} : {32'b0, rdata[31:0]}` |
| IFETCH / LOAD32 | Same as LOAD_WORD |

---

## FGMT Threading

### Mechanism

The LM-1 supports 4 hardware threads (`NUM_THREADS = 4`). A thread is
**ready** when it is active and either runs between instructions or is
parked with its memory answer in hand. The core moves to another ready
thread at four points, in round-robin order from the thread after the
running one:

```
1. An instruction ends (ns = S_FETCH from a completed instruction):
     thread_pc[cur_thread] <= pc_n; take up the next ready thread, if any
2. The running thread parks (below): take up the next ready thread
3. The running thread halts: take up the next ready thread, or idle in
   S_IDLE while every other active thread is parked without its answer
4. In S_IDLE: take up the first thread whose answer arrives

Taking up thread n:  parked n → restore its instruction's state, and go on
                                in the waiting state it parked in
                     otherwise → state = S_FETCH, pc = thread_pc[n]
```

**Parking** (`spec/03-core.md` § 4.2). A thread whose access waits on the
cluster's answer (a waiting state, `lsu_remote` high and `lsu_valid` low)
parks when another thread is ready: the core saves its instruction's state,
the FSM state, PC, latched instruction and the temporaries (`parked_ctx`),
and takes up the next ready thread at the same clock edge. The waiting
states hold every register while no answer has come, so the saved state is
exactly where the thread stopped. The thread's request goes on through the
crossbar meanwhile; its answer lands in the thread's record in the LSU
(`lsu_answered`), which makes it ready, and when the core takes it up again
it resumes in its waiting state and takes the answer. A thread waiting on
its own tile's SRAM never parks, since that answer comes the next cycle, so
a local `CAS.TAGGED` or `FAA` runs its read and write with no other thread
between. Each thread keeps one access in flight, so up to four are in
flight for the core, each answered with its thread's tag.

### Thread State

| Signal | Width | Description |
|--------|-------|-------------|
| `cur_thread` | 2 bits | Currently executing thread index |
| `thread_pc[0:3]` | 4 × 64 bits | Per-thread program counter between instructions |
| `thread_active[3:0]` | 4 bits | Bitmask of active threads |
| `parked[3:0]` | 4 bits | Threads parked on a cluster access |
| `parked_ctx[0:3]` | 4 × in-flight state | A parked thread's FSM state, PC, instruction and temporaries |
| `thr_trap_tbl`, `thr_trap_pc`, `thr_trap_cause`, `thr_in_trap` | per thread | Each thread's trap table, saved PC, cause and in-handler flag (`spec/03-core.md` § 6.1) |

The card table's base and shift, the generation boundary and the queue base
are the core's, shared by its threads, as the models keep them per tile.

### Startup

On reset, only thread 0 is active (`thread_active = 4'b0001`). `TRAP 0x96`,
`START_THREAD`, makes the halted thread `r1[1:0]` active at the PC in `r2`
(`spec/02-isa.md` § 11.6); a thread already active is left as it is.
`THREAD.ID` reads `cur_thread`.

### Halt Behavior

When a thread executes `HALT` (rd=0):
1. `thread_active[cur_thread]` is cleared
2. If another thread is ready, the FSM switches to it; if every other active
   thread is parked without its answer, the core idles in `S_IDLE` until one
   arrives
3. The CPU-level `halted` signal only asserts when `thread_active == 0` and `state == S_HALTED`

### Register Banking

Each thread has its own 32-register bank in the 128-entry register file.
The banking function `banked_addr(tid, ridx) = {tid[1:0], ridx[4:0]}`
provides thread isolation without any save/restore overhead on switch.

---

## I-Cache

### Organization

`lm1_icache.sv` — 8 KiB direct-mapped cache.

| Parameter | Value |
|-----------|-------|
| Line size | 8 × 64-bit words (64 bytes) |
| Lines | 16 |
| Total | 16 × 64 = 1024 bytes... 8192 bits per line → 8 KiB total |
| Tag width | address bits above line+offset |
| Associativity | Direct-mapped (1-way) |

### Fill Sequencer (in `lm1_cpu`)

```
ICFILL_IDLE:
  Wait for icache_fill_req (cache miss)
  Compute icfill_base from fill_addr
  → ICFILL_READ

ICFILL_READ:
  Assert sram_en with addr = icfill_base + cnt
  → ICFILL_RESP

ICFILL_RESP:
  Forward sram_rdata to icache via fill_valid + fill_data
  cnt++
  if cnt == 7: assert fill_done → ICFILL_IDLE
  else: → ICFILL_READ (next word)
```

Fill takes **16 cycles** (8 reads × 2 cycles each — one for address setup,
one for data). During fill, the SRAM port is occupied, blocking CPU memory
accesses.

### Memory Port Priority

The SRAM port mux in `lm1_cpu` has this priority:

```
1. External (program load / debug)  ← highest
2. I-Cache fill
3. LSU (local address)              ← lowest
4. (Cluster access goes via crossbar, not local SRAM)
```

---

## Trap System

### Entry Path

The trap state is each thread's own: `trap_tbl`, `trap_pc`, `trap_cause` and
`in_trap` below are the running thread's (`thr_trap_*[cur_thread]`), so a
thread that traps while another runs its handler disturbs neither.

```
Trap triggered (type error, nursery overflow, IC miss, etc.):
  1. tc = trap_code
  → S_TRAP_LOOKUP:
     trap_pc = pc
     trap_cause = tc
     in_trap = 1
     Issue LSU load: addr = trap_tbl + tc * 8
     → S_TRAP_WAIT
  → S_TRAP_WAIT:
     If handler_addr == 0: → S_HALTED (unhandled trap)
     Else: pc = handler_addr; → S_FETCH
```

### System Traps (Non-Faulting)

System traps (`TRAP` with imm bit 7 set) are handled directly in `S_EXECUTE`
without entering the trap handler path; a code from 0x80 up that none of
them has is reserved and faults with `TRAP_UNIMPLEMENTED`:

| Code | Name | Action |
|------|------|--------|
| 0x90 | SET_TRAP_TABLE | `trap_tbl = r1` |
| 0x91 | SET_TEMPLATE | `tmpl[r1[7:0]] = r2` |
| 0x92 | SET_CARD_BASE | `card_table_base = r1` |
| 0x93 | SET_CARD_SHIFT | `card_shift = r1[5:0]` |
| 0x94 | SET_GEN_BOUNDARY | `gen_boundary = r1` |
| 0x95 | SET_QUEUE_BASE | `queue_base = r1` |
| 0x96 | START_THREAD | thread `r1[1:0]`, when halted, starts at `r2` |

### Exception Return

`ERET` restores `pc = trap_pc`, clears `in_trap`, and returns to `S_FETCH`.
A fault leaves `pc` at the faulting instruction when it enters
`S_TRAP_LOOKUP`, so `ERET` runs that instruction again; an explicit `TRAP`
advances `pc` first, so `ERET` resumes after it (spec/03-core.md § 6.3).
`ERET.NEXT`, `ERET` with func 1, sets `pc = trap_pc + 4` instead, for a
handler that carried out the faulting instruction itself. If either is
executed outside a trap handler, or `ERET` carries another func, it traps
`TRAP_UNIMPLEMENTED`.

---

## Performance Counters

`lm1_perf_counters.sv` — 9 × 64-bit counters, which wrap.

| Index | Counter | Strobe Signal |
|-------|---------|---------------|
| 0 | Allocations | `ctr_alloc_inc` |
| 1 | Bytes allocated | `ctr_alloc_bytes_inc[15:0]` |
| 2 | Barrier fires | `ctr_barrier_fire_inc` |
| 3 | Barrier filtered | `ctr_barrier_filt_inc` |
| 4 | IC hits | `ctr_ic_hit_inc` |
| 5 | IC misses | `ctr_ic_miss_inc` |
| 6 | GC engine busy cycles | `gc_engine_busy` (level) |
| 7 | Nursery overflows | `ctr_nursery_ovf_inc` |
| 8 | Memory stall cycles | `ctr_mem_stall_inc` |

Counters are read via `SYS_INFO` with `rs1 = SYS_PERF_CTR` and `imm16[4:0]`
selecting the counter index; an index past 8 reads 0. The control FSM
raises `ctr_mem_stall_inc` in each clock it waits on memory: in `S_FETCH`
while an I-cache fill runs, in a state that requests the LSU while the LSU
cannot take the request, in a state that waits for the LSU's answer while
none has come, and in `S_IDLE`. A thread parked on the cluster while the
core runs another counts none, since the core runs no waiting state then. spec/02-isa.md § 11.6 lists what each counter counts
on the RTL and in the models.

### Cycle and Instruction Counters

The control FSM keeps two more counters, which `SYS_INFO` reads by their
own sub-codes (spec/02-isa.md § 11.6). `cyc`, read by `SYS_INFO` 2 (`CYCLE`)
and driven out of `lm1_cpu` as `cycle_count`, adds one on every clock from
reset. The tile gates the clock of a halted core, so the count stops with
it. `instret[t]`, one per thread, counts the instructions thread *t* has
retired, and `SYS_INFO` 15 (`INSTRET`) reads the current thread's. The state
that ends an instruction raises `retire` along with its PC advance; a fault,
and a RECV that ends its turn waiting, leave it low. The CPU bench prints
both counters after each program.

---

## Supporting Tables

### Template Table (`lm1_tmpl_table.sv`)

256-entry × 64-bit table of pre-formed header words. Used by allocation
instructions to avoid runtime header construction. Written via `TRAP 0x91`
(SET_TEMPLATE). Read port provides the template during `S_EXECUTE` for
allocation opcodes.

### IC Table (`lm1_ic_table.sv`)

64-entry 2-way set-associative SRAM-backed inline cache (32 sets × 2 ways,
indexed by `callsite_pc[6:2] ^ shape_id[4:0]`). Each way is stored in an
`lm1_sram_sp` macro (32 × 160 bits = 1.25 KiB total) holding
`{callsite_pc, shape_id, target_address}`; resettable valid bitmasks (64 FFs)
and per-set 1-bit LRU (32 FFs) live in flip-flops so the SRAM macros require
no async reset.

Operations:
- **Lookup**: 1-cycle synchronous read — `lm1_control` asserts `ic_lu_valid`
  with `(ic_lu_pc, ic_lu_shape)` in `S_HDR_WAIT` (cycle T) and samples
  `ic_hit`, `ic_hit_target` in `S_IC_DISPATCH` (cycle T+1); hits update LRU.
- **Install**: 2-cycle probe + write — `lm1_control` asserts `ic_inst_valid`
  with `(pc, shape, target)` for one cycle; cycle T probes both ways of the
  set and cycle T+1 updates an existing matching way in place, fills an empty
  way, or evicts the LRU way.

---

## Debug Interface

When the CPU is halted, the debug interface allows register reads:

```
Input:  dbg_reg_addr (5-bit register index)
Output: dbg_reg_data (64-bit register value)
```

The address is routed through the regfile's port B with thread 0's bank
(`banked_addr(0, dbg_reg_addr)`). The result is latched every cycle while
halted and exposed as `dbg_reg_data`. This is used by the testbench to
verify register contents after program execution.
