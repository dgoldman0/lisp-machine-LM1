<!-- SPDX-FileCopyrightText: 2026 Daniel Goldman -->
<!-- SPDX-License-Identifier: CC-BY-4.0 -->
# LM-1 Universal Object Word Model

**Spec ID:** LM1-SPEC-01  
**Revision:** 0.2  
**Date:** 2026-12-28

---

## 1. Scope

This document defines the **tagged word format**, **extended object header**, **hardware capability representation**, and **untagged 64-bit wrapping integer discipline** used by all LM-1 instructions and memory. Every traced 64-bit machine word is self-describing so hardware can classify its dynamic type without consulting external metadata, while hardware-tracked raw registers (`RAW_MASK`), an untraced raw stack (`rsp`), and declared raw heap words carry full 64-bit bit patterns without confusing the collector.

## 2. Design Goals

1. **Single-cycle type testing.** `TST` instructions resolve in 1 cycle.
2. **Low-overhead fixnum arithmetic.** Tagged 63-bit fixnums add and subtract directly without untagging.
3. **Full 48-bit unified address space for refs.** Heap pointers address MegaPad lent memory, tile/cluster SRAM, and private LPDDR4X/5 in `[50:3]` while preserving 13 metadata bits in `[63:51]`.
4. **Precise GC identification alongside 64-bit wrapping integers.** Hardware separates traced tagged words from untagged 64-bit values in registers (`RAW_MASK`), on the raw stack (`rsp`), and inside declared raw heap payloads.
5. **Hardware capability safety.** Refs carry fast-path permission bits and bounded/sealed descriptor flags enforced in hardware across every Leviathan chiplet.

## 3. Word Layout

All traced values in registers, on the tagged stack, and in traced heap slots are 64-bit words whose low 3 bits form the **primary tag**.

```
 63                              3  2  1  0
┌──────────────────────────────────┬────────┐
│            payload               │  tag   │
└──────────────────────────────────┴────────┘
```

### 3.1 Primary Tag Encoding

| Tag (bits 2:0) | Class | Description |
|:-:|:-:|:--|
| `000` | **Fixnum (even)** | Immediate signed integer |
| `001` | **Ref** | Pointer to heap object |
| `010` | **Fixnum (odd)** | Immediate signed integer (tag bit 0 = 0 for all fixnums) |
| `011` | **Cons Ref** | Pointer to cons cell (specialized ref) |
| `100` | **Fixnum (even)** | Immediate signed integer |
| `101` | **Special** | Immediates: nil, t, unbound, characters, single-floats |
| `110` | **Fixnum (odd)** | Immediate signed integer |
| `111` | **Header** | Object header word (appears only in memory, never valid as a traced register value) |

**Fixnum rule:** A traced word is a fixnum if and only if bit 0 is `0`. This gives fixnums a single-bit test and a 63-bit signed integer range ($-2^{62}$ to $2^{62}-1$). Fixnum addition and subtraction operate directly on the tagged word because tag bit 0 cancels; multiplication and division compensate with a 1-bit shift. Full 64-bit wrapping integers live in registers marked by `RAW_MASK`, on the untraced raw stack (`rsp`), or in raw heap fields (§ 3.7).

**Ref rule:** A traced word is a heap pointer if bits 1:0 are `01`. Bit 2 distinguishes general refs (`001`) from cons refs (`011`). Bits `[50:3]` carry the 48-bit, 8-byte-aligned effective address across the unified disjoint address map ([04-soc.md](04-soc.md) § 7.3), leaving bits `[63:51]` for **metadata** (§ 3.3).

### 3.2 Fixnum Detail

```
 63                                        1  0
┌────────────────────────────────────────────┬──┐
│          signed integer value              │0 │
└────────────────────────────────────────────┴──┘
```

- The value is stored as a **shifted integer**: the numeric value is `word >> 1` (arithmetic right shift).
- Addition: `a + b` preserves tag bit 0.
- Subtraction: `a - b` preserves tag bit 0.
- Multiplication: `(a >> 1) * b` or `a * (b >> 1)` compensates for the double shift.
- Overflow on any fixnum instruction (`ADD.FIX`, `SUB.FIX`, `MUL.FIX`, `DIV.FIX`, `ADD.FIX.IMM`, `FIX.TAG`) MUST trap `TRAP_FIXNUM_OVERFLOW` to the runtime slow path, which promotes to a heap-allocated bignum.

**Rationale:** Using bit 0 alone for the fixnum test maximizes fixnum range and simplifies the common `fixnump` predicate. The full 3-bit primary tag is consulted only when bit 0 is `1`.

### 3.3 Ref Detail and Fast-Path Capability Bits

```
 63  62  61 60  59 58      51 50                            3  2  1  0
┌───┬───┬───┬─────┬──────────┬──────────────────────────────┬──┬─────┐
│ B │ W │ R │ gen │shape hint│     address bits 50:3        │C │ 0 1 │
└───┴───┴───┴─────┴──────────┴──────────────────────────────┴──┴─────┘
  │   │   │
  │   │   └── bit 61: CAP_R (read permission)
  │   └────── bit 62: CAP_W (write permission)
  └────────── bit 63: CAP_BOUNDED (bounded/sealed capability descriptor)
```

- **Address extraction:** To dereference a ref, mask out the low 3 tag bits and high 13 metadata bits: `effective_addr = word & 0x0007_FFFF_FFFF_FFF8`. Every mapped address in [04-soc.md](04-soc.md) § 7.3 lies in `0x0000_0000_0000`–`0x0007_FFFF_FFFF`, fitting within bits `[50:3]` with zero overlap with MegaPad's `0x0010_0000`–`0xFEFF_FFFF` external memory and preserving all 13 metadata bits `[63:51]`.
- **Cons bit (bit 2):** `0` = general ref, `1` = cons ref. Cons refs provide a single-cycle `consp` predicate without loading the object header.
- **Metadata bits `[63:51]` (13 bits):**
  - **Shape cache hint (bits `[58:51]`, 8 bits):** A hash of the object's shape ID used by `CALL.IC` and `TST.SHAPE` as a fast hint before loading the header. A mismatch triggers a normal header load rather than an error.
  - **GC generation bits (bits `[60:59]`, 2 bits):** Encodes the generation/region of the referenced object so `ST.WB` can filter same-generation stores without a region lookup.
  - **Capability bits (bits `[63:61]`, 3 bits):** Enforced by hardware in capability mode (REQUIRED on every Leviathan chiplet; see [02-isa.md](02-isa.md) § 10):
    - **Bit 61 (`CAP_R`):** Fast-path read permission (`PERM_R`).
    - **Bit 62 (`CAP_W`):** Fast-path write permission (`PERM_W`). Loading a ref through a capability that lacks write permission clears `CAP_W` (and `PERM_W`/`PERM_STORE_REF`) on the loaded ref ([05-memory-gc.md](05-memory-gc.md) § 12.8).
    - **Bit 63 (`CAP_BOUNDED`):** Marks a bounded or sealed capability. Its effective address points to a hardware-checked **capability descriptor object** (`hdr-sub = 10001`, § 4.8) holding `[target_ref, base_offset, length, perms_and_seal_type]`. Hardware caches active descriptors in a small per-thread capability cache and forbids mutator stores to `hdr-sub = 10001`.
    - **Fast-path encoding (`CAP_BOUNDED = 0`):** `bits[62:61] = 00` represents an unrestricted ref (`PERM_R | PERM_W | PERM_X | PERM_STORE_REF`, matching freshly allocated refs and shared-heap refs whose bits `[63:51]` are zero); `01` (`CAP_R = 1, CAP_W = 0`) represents a fast-path read-only propagated ref (`PERM_R | PERM_X`); `10` represents write-only (`PERM_W`); and `11` represents explicit fast-path R+W (`PERM_R | PERM_W | PERM_X | PERM_STORE_REF`).
- **No metadata in shared memory:** A reference stored in the shared heap that LM-1 keeps with MegaPad, or in a slot of MegaPad's handle table, carries zero in bits `[63:51]` ([05-memory-gc.md](05-memory-gc.md) § 12.1), so two references to one shared object are equal words. When LM-1 loads a shared reference through a capability in user/capability mode, hardware applies the container capability's permission ceiling (for example, propagating read-only status into `[63:61]`).

**Alignment:** All heap objects MUST be aligned to 8 bytes (low 3 address bits zero), enforced by `ALLOC`, `ALLOC.CONS`, `ALLOCV`, and `ALLOC.CLOSURE`.

### 3.4 Special Immediates

```
 63                              8  7     3  2  1  0
┌──────────────────────────────────┬────────┬────────┐
│            payload               │ subtype│ 1  0  1│
└──────────────────────────────────┴────────┴────────┘
```

Tag `101` encodes non-pointer immediates that are not fixnums. The **subtype** field (bits `[7:3]`, 5 bits) distinguishes:

| Subtype | Value | Description |
|:-:|:-:|:--|
| `00000` | `#<nil>` | The empty list / false (`nil`) |
| `00001` | `#<t>` | Boolean true |
| `00010` | `#<unbound>` | Unbound variable marker |
| `00011` | `#<eof>` | End-of-file marker |
| `00100` | `#<void>` | No-value / void return |
| `00101` | `#<undefined>` | Undefined sentinel |
| `00110` | Character | Bits `[63:8]` hold a Unicode code point (up to 21 bits used) |
| `00111` | Single-float | Bits `[63:8]` hold an IEEE 754 binary32 (upper 24 bits zero) |
| `01000`–`11111` | *Reserved* | Reserved for future use |

**Canonical nil:** `0x0000_0000_0000_0005` (subtype `00000`, tag `101`).

**Canonical t:** `0x0000_0000_0000_000D` (subtype `00001`, tag `101`).

### 3.5 Object Headers (Memory-Only)

Objects with `size ≤ 65,535` payload words use a **standard 1-word header** with payload starting at byte offset `8`:

```
 63      56 55                   24 23    8  7     3  2  1  0
┌──────────┬───────────────────────┬────────┬────────┬────────┐
│  GC bits │      shape ID        │  size  │ hdr-sub│ 1  1  1│
└──────────┴───────────────────────┴────────┴────────┴────────┘
```

Tag `111` marks an **object header word**. Headers appear only at the start of a heap-allocated object.

| Field | Bits | Description |
|-------|------|-------------|
| **tag** | `2:0` | Always `111` |
| **hdr-sub** | `7:3` | Header subtype (see table below) |
| **size** | `23:8` | Payload word count (0 to `65,535` words, header excluded). Objects with `size > 65,535` use the 2-word extended header (`hdr-sub = 11111`, `size = 0xFFFF`; § 3.5.1). |
| **shape ID** | `55:24` | 32-bit identifier for the object's shape/class, used by `CALL.IC` and `TST.SHAPE`. |
| **GC bits** | `63:56` | 8 bits of GC metadata (forwarding flag `0xFF`, generation/pinned flags in private memory; shared-heap marks stay outside headers per [05-memory-gc.md](05-memory-gc.md) § 12.3). |

#### 3.5.1 Extended Object Header (`size > 65,535` Payload Words)

Objects whose payload exceeds `65,535` words (such as large vectors, strings, bytevectors, or records exceeding `~512 KiB`) use a **2-word extended header**:

```
Word 0 (offset 0):
 63      56 55                   24 23    8  7     3  2  1  0
┌──────────┬───────────────────────┬────────┬────────┬────────┐
│  GC bits │      shape ID         │ 0xFFFF │ 11111  │ 1  1  1│
└──────────┴───────────────────────┴────────┴────────┴────────┘

Word 1 (offset 8):
 63                                      16 15    8  7     3  2  1  0
┌──────────────────────────────────────────┬────────┬────────┬────────┐
│          extended_size (48 bits)         │  0x00  │ actual │ 1  1  1│
│          (payload word count)            │ (rsvd) │hdr-sub │        │
└──────────────────────────────────────────┴────────┴────────┴────────┘
```

- **Word 0 (offset 0):** Carries `tag[2:0] = 111`, `hdr-sub[7:3] = 11111`, sentinel `size[23:8] = 0xFFFF`, `shape ID[55:24]`, and `GC bits[63:56]`.
- **Word 1 (offset 8):** Carries `tag[2:0] = 111` so the word can never be mistaken for a reference, the object's `actual hdr-sub[7:3]` (never `11111`), `reserved[15:8] = 0`, and `extended_size[63:16]` holding the 48-bit payload word count.
- **Payload base:** Payload word 0 starts at byte offset `16` instead of offset `8` (for example, logical `length` lies at offset `16` for extended vectors, strings, and bytevectors, and tagged field count `t` lies at offset `16` for extended records).
- **Hardware and engine handling:** `LD`, `ST`, `ST.WB`, and the movement engines inspect Word 0; when `hdr-sub == 11111`, they shift the payload base by `+8` bytes (to offset `16`) and read the actual subtype and 48-bit payload word count from Word 1. `ALLOCV` emits a 1-word header when `size ≤ 65,535` and a 2-word extended header when `size > 65,535` ([02-isa.md](02-isa.md) § 4.3).
- **Forwarding an extended object:** During evacuation, the copier reads Word 0 and Word 1, copies the 2-word extended header and full payload to the destination, and then overwrites source Word 0 with a forwarding pointer (`GC bits = 0xFF`, destination address in `[55:3]`; § 3.6) while leaving source Word 1 intact at offset `8`.

#### Header Subtypes

| hdr-sub | Object Kind |
|:-:|:--|
| `00000` | **Standard instance** (fixed slots followed by optional variable-length payload) |
| `00001` | **Cons cell** (exactly 2 payload words: car, cdr) |
| `00010` | **Vector** (length fixnum followed by tagged words) |
| `00011` | **Bytevector / String** (length fixnum followed by raw bytes) |
| `00100` | **Closure** (code pointer + captured environment slots) |
| `00101` | **Symbol** (name, value, plist, package) |
| `00110` | **Bignum** (arbitrary-precision integer) |
| `00111` | **Ratio** (numerator, denominator) |
| `01000` | **Double-float** (IEEE 754 binary64, boxed) |
| `01001` | **Complex** (real, imaginary) |
| `01010` | **Weak reference** |
| `01011` | **Continuation / stack frame** |
| `01100` | **Port / I/O object** |
| `01101` | **Hash table** |
| `01110` | **Foreign pointer** (opaque, not traced by GC) |
| `01111` | **Shape descriptor** (class/layout metadata) |
| `10000` | **Record** (tagged fields, then raw words; § 4.7) |
| `10001` | **Capability descriptor** (hardware-checked bounded/sealed capability; § 4.8) |
| `10010`–`11110` | *Reserved* |
| `11111` | **Extended header sentinel** (Word 1 holds actual subtype and 48-bit payload size; § 3.5.1) |

#### Traced and Raw Words

Every word after an object's header (1-word or 2-word extended) is **traced**, a tagged word that the collector classifies by its tag, unless the object's effective subtype marks it **raw** — a word the collector never reads as a reference and that may hold any 64-bit bit pattern. The raw words are:

| Effective Subtype | Raw words |
|:-:|--|
| `00011` Bytevector / String | Every payload word after the length word (§ 4.6) |
| `00110` Bignum | The limbs |
| `01000` Double-float | The binary64 bits |
| `01110` Foreign pointer | The raw address / descriptor word |
| `10000` Record | The `r` words after its length word and `t` tagged fields (§ 4.7) |
| `10001` Capability descriptor | Payload words 1–3 (`base_offset`, `length`, `perms_and_seal_type`); word 0 (`target_ref`) is traced (§ 4.8) |

Scanning, copying, and fixup therefore walk objects by their headers (handling both 1-word and 2-word extended headers) and skip raw words according to layout.

### 3.6 Forwarding Pointers

During GC, a moved object's header (Word 0) is replaced by a **forwarding pointer**:

```
 63      56 55                            3  2  1  0
┌──────────┬───────────────────────────────┬────────┐
│   0xFF   │     new-address bits 55:3     │ 1  1  1│
└──────────┴───────────────────────────────┴────────┘
```

A header with GC bits `[63:56] = 0xFF` is a forwarding pointer, with `[55:3]` holding the destination address (covering the full 48-bit address space in `[50:3]`). The mutator MUST NOT encounter forwarding pointers in normal operation; the GC's fixup pass resolves them before resuming mutators.

### 3.7 Untagged 64-Bit Wrapping Integers (`RAW_MASK` and Untraced Raw Stack)

Lisp fixnums hold 63 signed bits and trap on overflow, whereas sandboxed computations, cryptographic routines, and systems code require full 64-bit wrapping integers without heap-boxing or risking false GC roots. LM-1 supports full 64-bit untagged values in registers and on a dedicated raw stack without altering the 64-bit register width:

1. **Per-thread 32-bit `RAW_MASK` register:** Bit `i` (`0 ≤ i ≤ 31`) indicates whether `r[i]` currently holds a raw untagged 64-bit value (`1`) or a tagged word (`0`). All 32 bits (`r0`–`r31`) are tracked uniformly because `r0` is a writable general-purpose register rather than a hardwired zero register.
   - GC root scanning skips `r[i]` whenever `RAW_MASK[i] = 1`.
   - Any tagged, pointer, fixnum, or capability instruction consuming a register with `RAW_MASK = 1` traps (`TRAP_NOT_REF` or `TRAP_NOT_FIXNUM`; [02-isa.md](02-isa.md) § 2.5).
   - Raw 64-bit arithmetic and bitwise instructions (`ADD`, `SUB`, `MUL`, `DIV`, `MOD`, `AND`, `OR`, `XOR`, `SHL`, `SHR`, `ASR`, `NOT`) wrap modulo $2^{64}$ with no overflow trap and set `RAW_MASK[Rd] = 1`, as do raw loads (`LDR`, `LDB`, `LDH`, `LDW`, `POP.RAW`, `LDR.RAW`), `FIX.UNTAG`, and `CTL.RD`.
   - Tagged instructions (`ADD.FIX*`, `SUB.FIX`, `MUL.FIX`, `DIV.FIX`, `ALLOC*`, `LD`, `LD.CAR`, `LD.CDR`, `TST`, `TST.SHAPE`, `CMP.TAGGED`, `EQ`, `RECV`, `TRY.RECV`, `CAS.TAGGED`, `FAA`, `POP`, `FIX.TAG`, `MKCAP`, `NARROW`, `SEAL`, `UNSEAL`) clear `RAW_MASK[Rd] = 0`.
   - `MOV Rd, Rs` copies both the 64-bit value and `RAW_MASK[Rs]` verbatim to `Rd`.
   - In user/capability mode, immediate loads (`LI`, `LUI`, `LI32`) automatically set `RAW_MASK[Rd] = 1` if the resulting bits `[2:0]` equal a pointer or header tag (`001`, `011`, `111`), preventing forged references; fixnum and special immediates leave `RAW_MASK[Rd] = 0`.
2. **Per-thread untraced raw stack (`rsp`):** Each hardware thread owns a raw stack bounded in hardware by `[rsp_base, rsp_limit)` inside tile local SRAM (`8 KiB` default alongside the `24 KiB` GC-traced tagged stack `sp`).
   - Accessed exclusively through bounds-checked raw-stack instructions (`PUSH.RAW`, `POP.RAW`, `LDR.RAW`, `STR.RAW`, `ADJ.RSP`) so user/capability code never holds a forgeable raw pointer to stack memory.
   - The collector traces `sp` as 100% tagged words and never scans `[rsp_base, rsp_limit)`.

## 4. Object Layout in Memory

All heap objects start with a 1-word header (`size ≤ 65,535`, payload word 0 at offset `8`) or a 2-word extended header (`size > 65,535`, Word 0 at offset `0`, Word 1 at offset `8`, payload word 0 at offset `16`). The diagrams below show standard 1-word header offsets; for extended-header objects, add `+8` bytes to every payload offset.

### 4.1 Cons Cell

```
Offset 0:  header  (hdr-sub = 00001, size = 2, shape = <cons-shape-id>)
Offset 8:  car     (tagged word)
Offset 16: cdr     (tagged word)
```

Total: 3 words = 24 bytes. Cons-ref (tag `011`) points to offset `0` of this object.

**Note:** Implementations MAY use a **headerless cons** optimization outside the shared heap where the cons-ref tag alone identifies the layout (2 words = 16 bytes). Cons cells in the shared heap ([05-memory-gc.md](05-memory-gc.md) § 12) always carry headers because MegaPad reads and allocates them there and the collector walks MegaPad's allocation regions by their headers.

### 4.2 Standard Instance

```
Offset 0:   header    (hdr-sub = 00000, size = N, shape = <shape-id>)
Offset 8:   slot[0]   (tagged word)
Offset 16:  slot[1]   (tagged word)
...
Offset 8*N: slot[N-1] (tagged word)
```

### 4.3 Vector

```
Offset 0:  header       (hdr-sub = 00010, size = len + 1, shape = <vector-shape-id>)
Offset 8:  length       (fixnum — the logical length of the vector)
Offset 16: element[0]   (tagged word)
Offset 24: element[1]   (tagged word)
...
```

Vectors with `len > 65,534` (`size > 65,535`) use the 2-word extended header (§ 3.5.1), placing `length` at offset `16` and `element[0]` at offset `24`.

### 4.4 Closure

```
Offset 0:  header       (hdr-sub = 00100, size = N + 1, shape = <closure-shape-id>)
Offset 8:  code-entry   (raw code pointer or ref to code object)
Offset 16: env[0]       (tagged word — captured variable)
Offset 24: env[1]       (tagged word)
...
```

### 4.5 Symbol

```
Offset 0:  header       (hdr-sub = 00101, size = 4, shape = <symbol-shape-id>)
Offset 8:  name         (ref to string)
Offset 16: value        (tagged word — global value cell)
Offset 24: plist        (ref to list or nil)
Offset 32: package      (ref to package or nil)
```

### 4.6 Bytevector and String

```
Offset 0:  header       (hdr-sub = 00011, size = 1 + ceil(n/8), shape = <bytevector-shape-id> or <string-shape-id>)
Offset 8:  length       (fixnum — n, the number of bytes)
Offset 16: bytes        (raw; byte i at offset 16 + i, the last word zero-padded)
```

A string is a bytevector with the string shape, holding UTF-8 bytes. Bytevectors and strings with `1 + ceil(n/8) > 65,535` use the 2-word extended header (§ 3.5.1), placing `length` at offset `16` and byte `0` at offset `24`. Words after the length word are raw (§ 3.5).

### 4.7 Record

A record holds `t` tagged fields and `r` raw words in a layout fixed by its shape:

```
Offset 0:          header      (hdr-sub = 10000, size = 1 + t + r, shape = <record-kind-shape-id>)
Offset 8:          count       (fixnum — t, the number of tagged fields)
Offset 16:         field[0]    (tagged word)
...
Offset 8*t+8:      field[t-1]  (tagged word)
Offset 8*t+16:     raw[0]      (raw word)
...
Offset 8*(t+r)+8:  raw[r-1]    (raw word)
```

The tagged-field count lets the collector locate the raw words from the object alone without consulting the shape. Records implement the record kinds of Leviathan's language (Uroko), which MegaPad also constructs in the shared heap; each record kind is registered as a shape naming its field kinds ([05-memory-gc.md](05-memory-gc.md) § 12.6).

### 4.8 Capability Descriptor (`hdr-sub = 10001`)

A ref with `CAP_BOUNDED` (bit 63) set points to a hardware-checked capability descriptor object:

```
Offset 0:  header              (hdr-sub = 10001, size = 4, shape = <cap-desc-shape-id>)
Offset 8:  target_ref          (traced ref — underlying target object or region ref)
Offset 16: base_offset         (raw 64-bit word — starting offset in words/bytes within target)
Offset 24: length              (raw 64-bit word — accessible length in words/bytes)
Offset 32: perms_and_seal_type (raw 64-bit word — [4:0] 5-bit permission mask, [5] sealed flag, [63:32] seal type token)
```

Total: 5 words = 40 bytes. The collector traces and updates `target_ref` (offset `8`) when the target moves and skips raw words at offsets `16`–`32`. Hardware forbids any mutator store (`ST`, `ST.WB`, `STR`, `STW`, `STH`, `STB`, `CAS.TAGGED`, `FAA`) into an object with `hdr-sub = 10001` (`TRAP_CAPABILITY_VIOLATION`); only `MKCAP`, `NARROW`, `SEAL`, and `UNSEAL` create new descriptor objects ([02-isa.md](02-isa.md) § 10).

## 5. Tag Manipulation Rules

### 5.1 Extracting Address from Ref

```
effective_address = word & 0x0007_FFFF_FFFF_FFF8
```

This masks out the 3 tag bits and the 13 metadata bits `[63:51]`.

### 5.2 Constructing a Ref

```
ref = (address & 0x0007_FFFF_FFFF_FFF8) | tag | (metadata << 51)
```

Where `tag` is `001` (general ref) or `011` (cons ref).

### 5.3 Fixnum Value Extraction

```
integer_value = (int64_t)word >> 1     // arithmetic right shift
```

### 5.4 Fixnum Construction

```
fixnum_word = (value << 1)             // bit 0 is always 0
```

### 5.5 Type Predicates (Hardware-Accelerated)

| Predicate | Test (when `RAW_MASK[Rs] == 0`) |
|-----------|---------------------------------|
| `fixnump` | `(word & 1) == 0` |
| `refp` | `(word & 3) == 1` |
| `cons-refp` | `(word & 7) == 3` |
| `general-refp` | `(word & 7) == 1` |
| `specialp` | `(word & 7) == 5` |
| `nilp` | `word == 0x05` |
| `headerp` | `(word & 7) == 7` |
| `characterp` | `(word & 0xFF) == 0x35` (tag=`101`, subtype=`00110`) |
| `single-floatp` | `(word & 0xFF) == 0x3D` (tag=`101`, subtype=`00111`) |

All of these execute in one cycle via `TST`.

## 6. Invariants

The following invariants MUST hold at all times for every conforming implementation:

1. **Tag integrity.** Every register with `RAW_MASK[i] = 0`, every word on the tagged stack (`sp`), and every traced word of a heap object (§ 3.5) holds a valid primary tag. Registers with `RAW_MASK[i] = 1`, words inside `[rsp_base, rsp_limit)`, and raw heap words may hold any 64-bit bit pattern.
2. **Pointer alignment.** Every ref points to an 8-byte-aligned address inside the 48-bit address map.
3. **Header validity.** The first word of every live heap object is a valid 1-word header (`tag = 111`), a valid 2-word extended header (`hdr-sub = 11111`, `size = 0xFFFF`, Word 1 `tag = 111`), or a forwarding pointer (`GC bits = 0xFF`) during GC.
4. **No pointer forgery.** Hardware enforces pointer integrity across every Leviathan chiplet. Non-ref words, registers with `RAW_MASK = 1`, and user-mode immediates whose low 3 bits match `001`/`011`/`111` cannot be dereferenced. Capability descriptors (`hdr-sub = 10001`) are immutable to mutator writes. Every reference loaded from MegaPad's shared heap is hardware-checked against the installed shared-heap ranges ([05-memory-gc.md](05-memory-gc.md) § 12.8).
5. **GC visibility.** The collector determines precisely whether any root or heap slot contains a pointer: it skips registers with `RAW_MASK[i] = 1`, skips the untraced raw stack `[rsp_base, rsp_limit)`, walks heap objects by their 1-word or 2-word headers, and checks bit 0 and bits `[2:1]` on every traced word.

## 7. Rationale Notes

### Why bit-0 for fixnum?

Using a single bit gives fixnums 63-bit signed range and reduces `fixnump` to a single-bit test, benefiting the hot paths of Lisp and Uroko programs while `RAW_MASK` and `rsp` provide unboxed 64-bit wrapping arithmetic when exact modulo-$2^{64}$ semantics are needed.

### Why separate cons-ref?

Cons cells are common in Lisp workloads. A dedicated tag answers `consp` without loading the header and allows optional headerless cons cells in private heaps.

### Why metadata bits in refs?

Bits `[58:51]` avoid a dependent header load on the critical path of `CALL.IC` and `TST.SHAPE`, bits `[60:59]` filter same-generation writes in `ST.WB`, and bits `[63:61]` carry fast-path capability permissions and the bounded-descriptor flag without widening registers past 64 bits.

### Why not NaN-boxing?

NaN-boxing encodes non-double values inside the NaN payload of IEEE 754 binary64, penalizing integer arithmetic and pointer extraction. Low-bit tagging keeps fixnum operations and pointer dereferencing cheap, encodes binary32 as a special immediate, and boxes binary64 only when needed.
