<!-- SPDX-FileCopyrightText: 2026 Daniel Goldman -->
<!-- SPDX-License-Identifier: CC-BY-4.0 -->
# LM-1 Instruction Encoding and Binary Format

**Spec ID:** LM1-SPEC-07  
**Revision:** 0.2  
**Date:** 2026-12-28

---

## 1. Scope

This document specifies the binary encoding of LM-1 instructions and the `.lmo` object file format. All instructions are fixed-width **32 bits** (except `LI32`, which takes one 32-bit trailing immediate word), simplifying fetch, decode, and alignment.

## 2. Encoding Principles

1. **Fixed 32-bit width.** No variable-length instruction headers; simplifies the in-order DOP core.
2. **6-bit family/opcode field.** Bits `31:26` identify the instruction family and operation.
3. **Orthogonal register fields.** Register specifiers are 5 bits in consistent positions across formats.
4. **Immediates are sign-extended** unless otherwise noted.
5. **No condition codes.** Conditional branches test one register directly.
6. **Reserved encodings trap.** Any unassigned opcode, `func`, branch `cond`, bank, `SYS_INFO` sub-code, or `CTL.RD`/`CTL.WR` `ctl_id` is reserved: executing it raises `TRAP_UNIMPLEMENTED` ([02-isa.md](02-isa.md) § 12) before modifying state. Payload bits marked reserved/0 are ignored by hardware and written as `0` by software.

## 3. Top-Level Format

```
 31    26 25                                  0
┌────────┬────────────────────────────────────┐
│ opcode │        format-dependent fields     │
│ (6 bit)│                                    │
└────────┴────────────────────────────────────┘
```

All 64 top-level 6-bit opcode slots (`000000`–`111111`) are assigned as follows:

| Opcode Range | Family | Description |
|:------------:|:------:|-------------|
| `000000`–`000111` | F1 | Tagged arithmetic & type tests; `000101`/`000110` hold `LDW`/`STW`; `000111` holds `FIX.TAG`/`FIX.UNTAG`/`MOV` |
| `001000`–`001011` | F2 | Allocation (`ALLOC`, `ALLOC.CONS`, `ALLOCV`, `ALLOC.CLOSURE`) |
| `001100`–`001101` | Control | Hardware control registers (`CTL.RD`, `CTL.WR`) |
| `001110`–`001111` | Raw Stack | Untraced raw stack indexed access (`LDR.RAW`, `STR.RAW`) |
| `010000`–`010100` | F3 | Field access with barriers (`LD`, `LD.CAR`/`CDR`, `ST`, `ST.WB`, `ST.CAR`/`CDR`) |
| `010101` | F8 | Capability mode (**REQUIRED**: `MKCAP`, `CHKCAP`, `NARROW`, `SEAL`, `UNSEAL`) |
| `010110` | Raw Stack | Untraced raw stack pointer adjust (`ADJ.RSP`) |
| `010111` | F4 | Register indirect call (`CALL.REG`) |
| `011000`–`011111` | F4 | Dynamic dispatch (`CALL.IC`, `IC.INSTALL`, `CALL.DIRECT`, `CALL.CLOSURE`, `RET`, `TAILCALL.*`, `JR`) |
| `100000`–`100011` | F5 | Pointer prefetch (`PREFETCH.*`, `GATHER.PREFETCH`) |
| `100100`–`100111` | F6 | Concurrency & messaging (`SEND`, `RECV`/`TRY.RECV`, `CAS.TAGGED`, `FAA`/`FENCE.GC`) |
| `101000`–`101011` | F7 | Region / movement-engine ops (`ENQ.*`, `POLL.ENGINE`, `AWAIT.ENGINE`) |
| `101100`–`101111` | Scalar | Byte and halfword raw loads and stores (`LDB`, `STB`, `LDH`, `STH`) |
| `110000`–`111011` | Scalar | Untagged 64-bit arithmetic, bitwise, `LDR`/`STR`, branches, tagged & raw stack push/pop, immediates |
| `111100`–`111111` | System | `TRAP`, `ERET`/`ERET.NEXT`, `SYS_INFO`, `HALT`/`NOP` |

All 64 top-level opcodes are now populated; future extensions use reserved `func`, sub-code, `cond`, or `ctl_id` slots within existing opcodes.

## 4. Instruction Formats

Five canonical formats — R, I, S, B, and X:

### 4.1 Format R (Register-Register)

```
 31    26 25  21 20  16 15  11 10   6  5      0
┌────────┬──────┬──────┬──────┬──────┬─────────┐
│ opcode │  Rd  │  Rs1 │  Rs2 │ func │ (rsvd)  │
│  (6)   │  (5) │  (5) │  (5) │  (5) │  (6)    │
└────────┴──────┴──────┴──────┴──────┴─────────┘
```

### 4.2 Format I (Register-Immediate)

```
 31    26 25  21 20  16 15                    0
┌────────┬──────┬──────┬────────────────────────┐
│ opcode │  Rd  │  Rs1 │      imm16 (signed)    │
│  (6)   │  (5) │  (5) │         (16)           │
└────────┴──────┴──────┴────────────────────────┘
```

### 4.3 Format S (Store)

```
 31    26 25  21 20  16 15  11 10            0
┌────────┬──────┬──────┬──────┬───────────────┐
│ opcode │  Rs  │  Rt  │field │   imm11       │
│  (6)   │  (5) │  (5) │  (5) │    (11)       │
└────────┴──────┴──────┴──────┴───────────────┘
```

### 4.4 Format B (Branch)

```
 31    26 25  21 20  16 15                    0
┌────────┬──────┬──────┬────────────────────────┐
│ opcode │  Rs  │ cond │   offset16 (signed)    │
│  (6)   │  (5) │  (5) │      (16)              │
└────────┴──────┴──────┴────────────────────────┘
```

`offset16` is a signed offset in 32-bit instructions from the branch's own address (range ±128 KiB).

### 4.5 Format X (Extended / Special)

```
 31    26 25                                  0
┌────────┬────────────────────────────────────┐
│ opcode │       instruction-specific         │
│  (6)   │            (26)                    │
└────────┴────────────────────────────────────┘
```

---

## 5. Family-Specific Encodings

### 5.1 Family 1: Tagged Arithmetic, Type Tests & Conversions

#### `TST Rd, Rs, #tag` — Format I

```
opcode = 000000
Rd = destination, Rs1 = source
imm16[2:0] = tag constant (TAG_FIXNUM=0 .. TAG_HEADER=7)
imm16[15:3] = 0
```

#### `TST.SHAPE Rd, Rs, #shape_id` — Format I

```
opcode = 000001
Rd = destination, Rs1 = source
imm16 = low 16 bits of shape_id
```

#### `ADD.FIX`, `SUB.FIX`, `MUL.FIX`, `DIV.FIX` — Format R

```
opcode = 000010
func = 00000 (ADD.FIX), 00001 (SUB.FIX), 00010 (MUL.FIX), 00011 (DIV.FIX)
```

#### `ADD.FIX.IMM Rd, Rs, #imm` — Format I

```
opcode = 000011
imm16 = pre-tagged signed fixnum constant (bit 0 = 0)
```

#### `CMP.TAGGED`, `EQ` — Format R

```
opcode = 000100
func = 00000 (CMP.TAGGED), 00001 (EQ)
```

#### `FIX.TAG`, `FIX.UNTAG`, `MOV` — Format R

```
opcode = 000111
Rd = destination, Rs1 = Rs (source), Rs2 = 0, bits 5:0 = 0
func = 00000 (FIX.TAG), 00001 (FIX.UNTAG), 00010 (MOV)
```

Other `func` values (`00011`–`11111`) are reserved (`TRAP_UNIMPLEMENTED`). `FIX.TAG` clears `RAW_MASK[Rd] = 0`; `FIX.UNTAG` sets `RAW_MASK[Rd] = 1`; `MOV` copies both value and `RAW_MASK[Rs]` verbatim to `Rd`.

### 5.2 Family 2: Allocation

#### `ALLOC Rd, #words, #header_template` — Format X

```
opcode = 001000

 25  21 20      16 15                        0
┌──────┬──────────┬────────────────────────────┐
│  Rd  │  words   │   header_template_index    │
│  (5) │  (5)     │        (16)                │
└──────┴──────────┴────────────────────────────┘
```

#### `ALLOC.CONS Rd, Rs_car, Rs_cdr` — Format R

```
opcode = 001001
Rd = destination, Rs1 = Rs_car (0 = nil), Rs2 = Rs_cdr (0 = nil), func = 00000
```

#### `ALLOCV Rd, Rs_length, #header_template` — Format X

```
opcode = 001010

 25  21 20  16 15                            0
┌──────┬──────┬────────────────────────────────┐
│  Rd  │Rs_len│   header_template_index        │
│  (5) │  (5) │         (16)                   │
└──────┴──────┴────────────────────────────────┘
```

Emits a 1-word header when `size = len + 1 ≤ 65,535` and a 2-word extended header ([01-object-model.md](01-object-model.md) § 3.5.1) when `size > 65,535` (trapping `TRAP_NURSERY_OVERFLOW` whenever the object does not fit in the tile nursery).

#### `ALLOC.CLOSURE Rd, Rs_code, #env_size` — Format X

```
opcode = 001011

 25  21 20  16 15     11 10                  0
┌──────┬──────┬────────┬──────────────────────┐
│  Rd  │Rs_cod│env_size│     (reserved, 0)    │
│  (5) │  (5) │  (5)   │       (11)           │
└──────┴──────┴────────┴──────────────────────┘
```

### 5.3 Family 3: Field Access with Barriers

#### `LD Rd, Rs, #field` — Format I

```
opcode = 010000
Rd = destination, Rs1 = object ref, imm16[4:0] = field index (0–31), imm16[15:5] = 0
```

#### `LD.CAR Rd, Rs` / `LD.CDR Rd, Rs` — Format I

```
opcode = 010001
imm16 = 0 (LD.CAR), imm16 = 1 (LD.CDR)
```

#### `ST Rs, #field, Rt` — Format S

```
opcode = 010010
```

#### `ST.WB Rs, #field, Rt` — Format S

```
opcode = 010011
```

#### `ST.CAR Rs, Rt` / `ST.CDR Rs, Rt` — Format S

```
opcode = 010100
field = 0 (ST.CAR), field = 1 (ST.CDR)
```

### 5.4 Family 4: Dynamic Dispatch

- `CALL.IC Rs_receiver`: `opcode = 011000`, Format I (`Rd[25:21] = receiver`, `bits 20:0 = 0`)
- `IC.INSTALL Rs_site, Rs_receiver, Rs_entry`: `opcode = 011001`, Format R (`Rd = Rs_site`, `Rs1 = Rs_receiver`, `Rs2 = Rs_entry`, `func = 00000`, Supervisor only)
- `CALL.DIRECT #offset`: `opcode = 011010`, Format I (`bits 25:16 = 0`, `imm16 = signed instruction offset`)
- `CALL.CLOSURE Rs_closure`: `opcode = 011011`, Format I (`Rd[25:21] = closure`, `bits 20:0 = 0`)
- `RET`: `opcode = 011100`, Format X (`bits 25:0 = 0`)
- `TAILCALL.IC Rs_receiver`: `opcode = 011101`, Format I (same layout as `CALL.IC`)
- `TAILCALL.DIRECT #offset`: `opcode = 011110`, Format I (same layout as `CALL.DIRECT`)
- `JR Rs`: `opcode = 011111`, Format I (`Rd[25:21] = Rs`, `bits 20:0 = 0`)
- `CALL.REG Rs`: `opcode = 010111`, Format I (`Rd[25:21] = Rs`, `bits 20:0 = 0`)

### 5.5 Family 5: Pointer Prefetch

- `PREFETCH.REF Rs`: `opcode = 100000`, Format I (`Rd = 0`, `Rs1 = ref`, `imm16 = 0`)
- `PREFETCH.FIELD Rs, #field`: `opcode = 100001`, Format I (`Rd = 0`, `Rs1 = ref`, `imm16 = field`)
- `PREFETCH.CDR Rs`: `opcode = 100010`, Format I (`Rd = 0`, `Rs1 = cons ref`, `imm16 = 0`)
- `GATHER.PREFETCH Rs_base, Rs_index_vec, #count` *(Optional)*: `opcode = 100011`, Format R (`Rd = 0`, `Rs1 = base`, `Rs2 = index_vec`, `func = count`)

### 5.6 Family 6: Concurrency & Messaging

- `SEND Rs_queue, Rt_value`: `opcode = 100100`, Format S (`Rs = queue`, `Rt = value`, `field = 0`)
- `RECV Rd, Rs_queue`: `opcode = 100101`, Format I (`Rd = dest`, `Rs1 = queue`, `imm16 = 0`)
- `TRY.RECV Rd, Rd2, Rs_queue`: `opcode = 100101`, Format R (`Rd = value`, `Rs1 = queue`, `Rs2 = 0`, `func[4:0] = Rd2`, nonzero so `Rd2 ≠ r0`)
- `CAS.TAGGED Rd, Rs_addr, Rs_expected, Rt_new`: `opcode = 100110`, Format X (`25:21 = Rd`, `20:16 = Rs_addr`, `15:11 = Rs_expected`, `10:6 = Rt_new`, `5:0 = 0`)
- `FAA Rd, Rs_addr, Rs_delta`: `opcode = 100111`, Format R (`func = 00000`)
- `FENCE.GC`: `opcode = 100111`, Format X (`func = 11111`, all other payload bits `0`)

### 5.7 Family 7: Region / Bulk Ops

- `ENQ.SCAN Rs_region, Rd_result`: `opcode = 101000`, Format I (Supervisor only)
- `ENQ.COPY Rs_src_region, Rd_dst_region`: `opcode = 101001`, Format I (Supervisor only)
- `ENQ.FIXUP Rs_pointer_list, Rs_forwarding_table`: `opcode = 101010`, Format R (Supervisor only)
- `ENQ.COMPACT Rs_region`: `opcode = 101011`, Format I (`imm16 = 0`, Supervisor only)
- `POLL.ENGINE Rd, Rs_descriptor`: `opcode = 101011`, Format I (`func = 00001` in `imm16`)
- `AWAIT.ENGINE Rs_descriptor`: `opcode = 101011`, Format I (`func = 00010` in `imm16`)

### 5.8 Supplementary Scalar, Raw Stack, Control Registers & System

#### Raw 64-Bit Wrapping Arithmetic (`ADD`, `SUB`, `MUL`, `DIV`, `MOD`) — Format R

```
opcode = 110000
func = 00000 (ADD), 00001 (SUB), 00010 (MUL), 00011 (DIV), 00100 (MOD)
```

#### Raw Bitwise (`AND`, `OR`, `XOR`, `SHL`, `SHR`, `ASR`, `NOT`) — Format R

```
opcode = 110001
func = 00000 (AND), 00001 (OR), 00010 (XOR), 00011 (SHL), 00100 (SHR),
       00101 (ASR), 00110 (NOT — Rs2 ignored)
```

#### Raw Load/Store (`LDR`, `STR`, `LDW`, `STW`, `LDH`, `STH`, `LDB`, `STB`) — Format I

| Width | Load | Store |
|-------|:----:|:-----:|
| Doubleword (64-bit) | `LDR` `110010` | `STR` `110011` |
| Word (32-bit) | `LDW` `000101` | `STW` `000110` |
| Halfword (16-bit) | `LDH` `101110` | `STH` `101111` |
| Byte (8-bit) | `LDB` `101100` | `STB` `101101` |

```
loads:  Rd[25:21] = destination, Rs1[20:16] = base, imm16 = signed byte offset
stores: bits 25:21 = base (Rs), bits 20:16 = value (Rt), imm16 = signed byte offset
```

#### Branches — Format B

```
opcode = 110100 (BR): bits 25:16 = 0
opcode = 110101:
    Rs (25:21) = register tested
    cond (20:16) = 00000 BR.T, 00001 BR.NIL, 00010 BR.FIX.LT,
                   00011 BR.FIX.EQ, 00100 BR.FIX.GT, 00101 BR.EQ
```

#### Tagged & Untraced Raw Stack Push / Pop — Format R

```
opcode = 110110
Rd (25:21) = register pushed or popped, Rs1 = 0, Rs2 = 0, bits 5:0 = 0
func (10:6) = 00000 (PUSH — tagged sp),
              00001 (POP — tagged sp, clears RAW_MASK[Rd]),
              00010 (PUSH.RAW — untraced rsp, bounds-checked),
              00011 (POP.RAW — untraced rsp, bounds-checked, sets RAW_MASK[Rd])
```

#### Untraced Raw Stack Indexed Access & Pointer Adjust — Format I

```
opcode = 001110 (LDR.RAW Rd, #slot):
    Rd (25:21) = destination (sets RAW_MASK[Rd] = 1)
    Rs1 (20:16) = 0
    imm16 = signed 8-byte slot offset from rsp (checked against [rsp_base, rsp_limit))

opcode = 001111 (STR.RAW Rs, #slot):
    Rd (25:21) = Rs (source value)
    Rs1 (20:16) = 0
    imm16 = signed 8-byte slot offset from rsp (checked against [rsp_base, rsp_limit))

opcode = 010110 (ADJ.RSP #slots):
    Rd (25:21) = 0
    Rs1 (20:16) = 0
    imm16 = signed 8-byte slot delta added to rsp (checked against [rsp_base, rsp_limit])
```

#### Multi-Register Tagged Stack (`PUSH.MULTI`, `POP.MULTI`) — Format I

```
opcode = 111001 (PUSH.MULTI), 111010 (POP.MULTI)
Rd (25:21) = bank (0: r0–r15, 1: r16–r31), Rs1 = 0, imm16 = 16-bit register mask
```

#### Hardware Control Registers (`CTL.RD`, `CTL.WR`) — Format I

```
opcode = 001100 (CTL.RD Rd, Rs_idx, #ctl_id):
    Rd (25:21) = destination (sets RAW_MASK[Rd] = 1)
    Rs1 (20:16) = Rs_idx (r0 / 00000 for scalar control registers)
    imm16 = ctl_id (0x00..0x1D; undefined values trap TRAP_UNIMPLEMENTED)

opcode = 001101 (CTL.WR Rs_val, Rs_idx, #ctl_id):
    Rd (25:21) = Rs_val (value written)
    Rs1 (20:16) = Rs_idx (r0 / 00000 for scalar control registers)
    imm16 = ctl_id (0x00..0x1D; undefined values trap TRAP_UNIMPLEMENTED)
```

Assigned `ctl_id` constants (full semantics and privilege rules in [02-isa.md](02-isa.md) § 11.6):

| `ctl_id` | Register | `ctl_id` | Register | `ctl_id` | Register |
|:--------:|----------|:--------:|----------|:--------:|----------|
| `0x00` | `CTL_TRAP_TABLE` | `0x09` | `CTL_PRIV_MODE` | `0x13` | `CTL_LEND_LIMIT` |
| `0x01` | `CTL_TEMPLATE` | `0x0A` | `CTL_RAW_MASK` | `0x14` | `CTL_LEND_COMMIT` |
| `0x02` | `CTL_CARD_BASE` | `0x0B` | `CTL_RSP` | `0x18` | `CTL_BOOT_ADDR` |
| `0x03` | `CTL_CARD_SHIFT` | `0x0C` | `CTL_RSP_BASE` | `0x19` | `CTL_BOOT_LEN` |
| `0x04` | `CTL_GEN_BOUNDARY` | `0x0D` | `CTL_RSP_LIMIT` | `0x1A` | `CTL_BOOT_ARG` |
| `0x05` | `CTL_QUEUE_BASE` | `0x10` | `CTL_SHARED_BASE` | `0x1B` | `CTL_LINK_STATUS` |
| `0x06` | `CTL_THREAD_START` | `0x11` | `CTL_SHARED_LIMIT` | `0x1C` | `CTL_BIST_CMD` |
| `0x07` | `CTL_THREAD_ARG` | `0x12` | `CTL_LEND_BASE` | `0x1D` | `CTL_BIST_STATUS` |
| `0x08` | `CTL_THREAD_CTRL` | | | | |

#### Immediate Loads (`LI`, `LUI`, `LI32`) — Format I

```
opcode = 110111 (LI Rd, #imm16):   sign-extended 16-bit immediate
opcode = 111000 (LUI Rd, #imm16):  imm16 << 16, other bits 0
opcode = 111011 (LI32 Rd, #imm32): trailing 32-bit word zero-extended; PC += 8
```

In user/capability mode, resulting bits `[2:0]` matching `001`, `011`, or `111` automatically set `RAW_MASK[Rd] = 1` ([02-isa.md](02-isa.md) § 2.5).

#### System (`TRAP`, `ERET`, `ERET.NEXT`, `SYS_INFO`, `HALT`, `NOP`)

- `TRAP #code`: `opcode = 111100`, Format X (`bits 7:0 = code`, `bits 25:8 = 0`; codes `0x90..0x96` are deprecated supervisor compatibility aliases for `CTL.WR`)
- `ERET` / `ERET.NEXT`: `opcode = 111101`, Format R (`func = 00000` `ERET`, `func = 00001` `ERET.NEXT`; other bits `0`)
- `SYS_INFO Rd, #sub`: `opcode = 111110`, Format I (`Rd[25:21]`, `sub` in `20:16`, counter index in `imm16[4:0]` for sub-code `10`; sub-codes `16..31` reserved)
- `HALT` / `NOP`: `opcode = 111111`, Format X (`bits 25:21 = 00000` `HALT`, `00001` `NOP`; other values reserved; `bits 20:0 = 0`)

### 5.9 Family 8: Capability Mode *(REQUIRED)* — Format R

```
opcode = 010101
func (10:6) = 00000 MKCAP, 00001 CHKCAP, 00010 NARROW, 00011 SEAL, 00100 UNSEAL
```

| Instruction | `Rd` (`25:21`) | `Rs1` (`20:16`) | `Rs2` (`15:11`) | `bits 5:1` | `bit 0` |
|-------------|:--------------:|:---------------:|:---------------:|:----------:|:-------:|
| `MKCAP Rd, Rs_ref, Rs_bounds, Rs_perms` | `Rd` | `Rs_ref` | `Rs_bounds` | `Rs_perms` | `0` |
| `CHKCAP Rs_cap, #perm` | `0` | `Rs_cap` | `#perm` (`5`-bit mask) | `0` | `0` |
| `NARROW Rd, Rs_cap, Rs_new_bounds [, #perm_clear]` | `Rd` | `Rs_cap` | `Rs_new_bounds` | `#perm_clear` (`5`-bit mask, `0` = clear none) | `0` |
| `SEAL Rd, Rs_cap, Rs_type` | `Rd` | `Rs_cap` | `Rs_type` | `0` | `0` |
| `UNSEAL Rd, Rs_cap, Rs_type` | `Rd` | `Rs_cap` | `Rs_type` | `0` | `0` |

`MKCAP` encodes its third source register `Rs_perms` in bits `5:1` (bit `0` = `0`). `NARROW` encodes an optional 5-bit `#perm_clear` mask in bits `5:1` (`00000` clears no permissions; bit `k = 1` clears permission bit `k`, preserving compatibility with 3-operand `NARROW Rd, Rs_cap, Rs_new_bounds`). `CHKCAP` encodes its 5-bit permission mask `#perm` in bits `15:11` (`bit 0 = PERM_R`, `bit 1 = PERM_W`, `bit 2 = PERM_X`, `bit 3 = PERM_STORE_REF`, `bit 4 = PERM_SEAL`). Bounds registers pack `base_offset` in bits `[31:0]` and `length` in bits `[63:32]`. Ref metadata bits `[63:61]` carry `CAP_R` (bit `61`), `CAP_W` (bit `62`), and `CAP_BOUNDED` (bit `63`), where `CAP_BOUNDED = 1` references a hardware-checked capability descriptor object (`hdr-sub = 10001`; [01-object-model.md](01-object-model.md) § 4.8 and [02-isa.md](02-isa.md) § 10). Other `func` values (`00101`–`11111`) are reserved (`TRAP_UNIMPLEMENTED`).

---

## 6. Header-Template Table

Allocation instructions index a **header-template table** by a 16-bit index (`0..65,535`). Each tile holds a **fast hardware header-template table of `256` entries (`2 KiB` dedicated SRAM, indices `0..255`)**, programmed in Supervisor mode via `CTL_TEMPLATE` (`0x01`; deprecated alias `TRAP 0x91`). Indices `256..65,535` resolve through runtime-managed overflow tables in tile scratch or cluster shared SRAM.

| Index | Header Template | Object Type |
|:-----:|-----------------|-------------|
| `0` | Cons header (`hdr-sub = 00001`, `size = 2`) | Cons cell |
| `1` | Closure header (`hdr-sub = 00100`) | Closure |
| `2` | Vector header (`hdr-sub = 00010`) | General vector |
| `3` | Bytevector / String header (`hdr-sub = 00011`) | Bytevector / String |
| `4` | Capability descriptor header (`hdr-sub = 10001`, `size = 4`) | Bounded/sealed capability descriptor |
| `5..255` | Fast application & registered record shapes | Hot user classes & shared record kinds |

---

## 7. Instruction Alignment

All instructions are 4-byte aligned. `pc` is always a multiple of 4. Branch and direct-call offsets are in units of 4 bytes (1 instruction word).

---

## 8. Encoding Summary Table

| Instruction | Opcode | Format | Key Fields |
|-------------|:------:|:------:|------------|
| `TST` | `000000` | I | `Rd`, `Rs`, `tag` |
| `TST.SHAPE` | `000001` | I | `Rd`, `Rs`, `shape_id_lo` |
| `ADD.FIX` / `SUB.FIX` / `MUL.FIX` / `DIV.FIX` | `000010` | R | `Rd`, `Rs1`, `Rs2`, `func = 0..3` |
| `ADD.FIX.IMM` | `000011` | I | `Rd`, `Rs`, `imm16` |
| `CMP.TAGGED` / `EQ` | `000100` | R | `Rd`, `Rs1`, `Rs2`, `func = 0..1` |
| `LDW` | `000101` | I | `Rd`, `Rs`, `offset` |
| `STW` | `000110` | I | `Rs`, `Rt`, `offset` |
| `FIX.TAG` / `FIX.UNTAG` / `MOV` | `000111` | R | `Rd`, `Rs`, `func = 0..2` |
| `ALLOC` | `001000` | X | `Rd`, `words`, `template` |
| `ALLOC.CONS` | `001001` | R | `Rd`, `Rs_car`, `Rs_cdr` |
| `ALLOCV` | `001010` | X | `Rd`, `Rs_len`, `template` |
| `ALLOC.CLOSURE` | `001011` | X | `Rd`, `Rs_code`, `env_size` |
| `CTL.RD` | `001100` | I | `Rd`, `Rs_idx`, `ctl_id` |
| `CTL.WR` | `001101` | I | `Rs_val`, `Rs_idx`, `ctl_id` |
| `LDR.RAW` | `001110` | I | `Rd`, `slot` |
| `STR.RAW` | `001111` | I | `Rs`, `slot` |
| `LD` | `010000` | I | `Rd`, `Rs`, `field` |
| `LD.CAR` / `LD.CDR` | `010001` | I | `Rd`, `Rs`, `0`/`1` |
| `ST` | `010010` | S | `Rs`, `field`, `Rt` |
| `ST.WB` | `010011` | S | `Rs`, `field`, `Rt` |
| `ST.CAR` / `ST.CDR` | `010100` | S | `Rs`, `Rt`, `0`/`1` |
| `MKCAP` / `CHKCAP` / `NARROW` / `SEAL` / `UNSEAL` | `010101` | R | `func = 0..4` (§ 5.9, **REQUIRED**) |
| `ADJ.RSP` | `010110` | I | `slots` |
| `CALL.REG` | `010111` | I | `Rs` |
| `CALL.IC` | `011000` | I | `Rs_rcv` |
| `IC.INSTALL` | `011001` | R | `Rs_site`, `Rs_rcv`, `Rs_entry` |
| `CALL.DIRECT` | `011010` | I | `offset` |
| `CALL.CLOSURE` | `011011` | I | `Rs_closure` |
| `RET` | `011100` | X | — |
| `TAILCALL.IC` | `011101` | I | `Rs_rcv` |
| `TAILCALL.DIRECT` | `011110` | I | `offset` |
| `JR` | `011111` | I | `Rs` |
| `PREFETCH.REF` | `100000` | I | `Rs` |
| `PREFETCH.FIELD` | `100001` | I | `Rs`, `field` |
| `PREFETCH.CDR` | `100010` | I | `Rs` |
| `GATHER.PREFETCH` | `100011` | R | `Rs_base`, `Rs_idx`, `count` |
| `SEND` | `100100` | S | `Rs_q`, `Rt_val` |
| `RECV` / `TRY.RECV` | `100101` | I / R | `Rd`, `Rs_q` (`func = Rd2` for `TRY.RECV`) |
| `CAS.TAGGED` | `100110` | X | `Rd`, `Rs_addr`, `Rs_exp`, `Rt_new` |
| `FAA` / `FENCE.GC` | `100111` | R / X | `func = 0` (`FAA`) / `func = 31` (`FENCE.GC`) |
| `ENQ.SCAN` | `101000` | I | `Rs_region`, `Rd` |
| `ENQ.COPY` | `101001` | I | `Rs_src`, `Rd_dst` |
| `ENQ.FIXUP` | `101010` | R | `Rs_ptrs`, `Rs_fwd` |
| `ENQ.COMPACT` / `POLL.ENGINE` / `AWAIT.ENGINE` | `101011` | I | `func = 0..2` |
| `LDB` / `STB` / `LDH` / `STH` | `101100`–`101111` | I | `Rd`/`Rs`, `Rs`/`Rt`, `offset` |
| `ADD` / `SUB` / `MUL` / `DIV` / `MOD` (raw) | `110000` | R | `func = 0..4` |
| `AND` / `OR` / `XOR` / `SHL` / `SHR` / `ASR` / `NOT` | `110001` | R | `func = 0..6` |
| `LDR` / `STR` | `110010`–`110011` | I | `Rd`/`Rs`, `Rs`/`Rt`, `offset` |
| `BR` | `110100` | B | `offset` |
| `BR.T` / `BR.NIL` / `BR.FIX.*` / `BR.EQ` | `110101` | B | `Rs`, `cond`, `offset` |
| `PUSH` / `POP` / `PUSH.RAW` / `POP.RAW` | `110110` | R | `Rd`, `func = 0..3` |
| `LI` | `110111` | I | `Rd`, `imm16` |
| `LUI` | `111000` | I | `Rd`, `imm16` |
| `PUSH.MULTI` / `POP.MULTI` | `111001`–`111010` | I | `bank`, `mask` |
| `LI32` | `111011` | I (+1w) | `Rd`; trailing 32-bit immediate |
| `TRAP` | `111100` | X | `code` (`8`-bit) |
| `ERET` / `ERET.NEXT` | `111101` | R | `func = 0..1` |
| `SYS_INFO` (`TILE.ID`, `THREAD.ID`, `CYCLE`, `INSTRET`, etc.) | `111110` | I | `Rd`, `sub` in `20:16` |
| `HALT` / `NOP` | `111111` | X | `bits 25:21 = 0`/`1` |

---

## 9. Object File Format

Compiled functions are stored in **LM-1 object files** (`.lmo`):

```
┌────────────────────────────────┐
│         File Header            │
│  magic: "LMO1"                 │
│  version: 1                    │
│  section_count: N              │
│  entry_point: offset           │
└────────────────────────────────┘
│       Section Table            │
│  [{name, type, offset, size}]  │
└────────────────────────────────┘
│       .code section            │
│  (32-bit instructions)         │
└────────────────────────────────┘
│       .data section            │
│  (tagged constants, templates) │
└────────────────────────────────┘
│       .relo section            │
│  (relocation entries)          │
└────────────────────────────────┘
│       .symtab section          │
│  (symbol definitions/refs)     │
└────────────────────────────────┘
│       .debug section (opt)     │
│  (source locations, names)     │
└────────────────────────────────┘
```

### Section Types

| Type | ID | Description |
|------|:--:|-------------|
| `CODE` | `1` | Executable instructions |
| `DATA` | `2` | Tagged constant data |
| `RELO` | `3` | Relocation table |
| `SYMTAB` | `4` | Symbol table |
| `DEBUG` | `5` | Debug information |
| `TEMPLATES` | `6` | Header-template definitions |
| `META` | `7` | Function metadata (arglists, docstrings) |

### Relocation Entry

```
relo_entry = {
    offset: uint32      ; byte offset within the section
    type: uint8         ; relocation type
    symbol: uint24      ; symbol table index
}
```

Relocation types:
- `R_LM1_ABS64`: 64-bit absolute address
- `R_LM1_REL16`: 16-bit relative offset (for branch/imm fields)
- `R_LM1_TEMPLATE`: header-template table index
