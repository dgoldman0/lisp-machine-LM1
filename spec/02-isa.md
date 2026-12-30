<!-- SPDX-FileCopyrightText: 2026 Daniel Goldman -->
<!-- SPDX-License-Identifier: CC-BY-4.0 -->
# LM-1 Instruction Set Architecture

**Spec ID:** LM1-SPEC-02  
**Revision:** 0.2  
**Date:** 2026-12-28

---

## 1. Scope

This document specifies the LM-1 instruction set architecture. The ISA is organized into **8 required semantic instruction families** (including Family 8 hardware capabilities) mapping to dynamic-language operations, plus a **supplementary family** for untagged 64-bit scalar arithmetic, bounds-checked raw stacks, hardware control registers (`CTL.RD`/`CTL.WR`), and system control. Each family defines fast-path hardware behavior and slow-path traps to the runtime.

## 2. General Conventions

### 2.1 Registers and Per-Thread Architectural State

| Register | Count | Description |
|----------|:-----:|-------------|
| `r0`–`r31` | 32 | General-purpose 64-bit registers (all 32 writable; tracked uniformly by `RAW_MASK[31:0]`) |
| `sp` | 1 | GC-traced tagged stack pointer (alias `r30`) |
| `fp` | 1 | Frame pointer (alias `r29`) |
| `lr` | 1 | Link register (alias `r28`) |
| `tp` | 1 | Thread/tile pointer (alias `r27`) — points to per-thread/tile runtime state |
| `np` | 1 | Nursery pointer (alias `r26`) — current nursery bump pointer |
| `nl` | 1 | Nursery limit (alias `r25`) — end of nursery chunk |
| `pc` | 1 | Program counter (not directly addressable as a GPR) |
| `RAW_MASK` | 1 | 32-bit bitmask (`CTL_RAW_MASK`, bits `31:0`); bit `i = 1` marks `r[i]` as an untagged 64-bit raw value |
| `rsp`, `rsp_base`, `rsp_limit` | 3 | Untraced raw stack pointer and hardware bounds in tile SRAM (`CTL_RSP`, `CTL_RSP_BASE`, `CTL_RSP_LIMIT`) |
| `priv_mode` | 1 | Per-thread privilege level (`CTL_PRIV_MODE`): `0` = Supervisor, `1` = User/Capability |

Each hardware thread context holds all 32 GPRs, `pc`, `RAW_MASK`, `rsp`/`rsp_base`/`rsp_limit`, `priv_mode`, and trap state.

### 2.2 Operand Notation

```
Rd        — destination register
Rs, Rs1   — source register(s)
Rt        — target register (for stores: the value being stored)
imm       — immediate constant
field     — field index (unsigned immediate)
offset    — signed offset: in instructions from the instruction's own address for
            branches and calls, in bytes for raw loads/stores, in 8-byte slots for raw stack ops
tag       — tag constant for type testing
```

### 2.3 Traps and Slow Paths

When a fast-path condition fails or a protection rule is violated, the instruction raises a **synchronous trap** with a defined trap code (§ 12). Trap entry switches the thread to Supervisor mode (`priv_mode = 0`), saving the previous privilege level, and transfers control to the trap handler with:

- Trap code (`SYS_INFO 3` / `TRAP.CAUSE`)
- Saved PC (`SYS_INFO 4` / `TRAP.PC`): the faulting instruction's address for a fault (so `ERET` retries it) or the next instruction's address for an explicit `TRAP`; `ERET.NEXT` resumes at saved PC + 4 ([03-core.md](03-core.md) § 6.3)
- All register state (`r0`–`r31`, `RAW_MASK`, `rsp`) preserved intact

### 2.4 Condition Codes

LM-1 has no flags register. Comparisons write results into registers, and conditional branches test one register directly.

### 2.5 `RAW_MASK` Tracking and Privilege Modes

Every hardware thread runs in one of two privilege modes controlled by `CTL_PRIV_MODE` (`0x09`):

- **Supervisor mode (`0`):** Used by boot code, trap handlers, the garbage collector, the scheduler, and managed-data/tile-work runtime services. Permits privileged control registers (`CTL.RD`/`CTL.WR`), `MKCAP`, `IC.INSTALL`, movement-engine enqueueing (`ENQ.*`), deprecated setup traps (`TRAP 0x90..0x96`), raw address dereferencing, and direct `RAW_MASK` / `rsp` management.
- **User/Capability mode (`1`):** Used by sandbox jobs, Uroko tasks, and isolated user tasks. Enforces capability permissions and bounds on memory and call targets, prevents forging references through immediates or raw registers, restricts raw-stack access to bounds-checked raw-stack instructions, and traps `TRAP_PRIVILEGE` on any supervisor-only instruction or control register.

Hardware maintains the per-thread 32-bit `RAW_MASK` register across all 32 registers `r0`–`r31` according to five rules:

1. **Raw producers set `RAW_MASK[Rd] = 1`:** Raw 64-bit arithmetic and bitwise ops (`ADD`, `SUB`, `MUL`, `DIV`, `MOD`, `AND`, `OR`, `XOR`, `SHL`, `SHR`, `ASR`, `NOT`), raw memory loads (`LDR`, `LDB`, `LDH`, `LDW`), raw stack loads (`POP.RAW`, `LDR.RAW`), `FIX.UNTAG`, `CTL.RD`, and `SYS_INFO` set `RAW_MASK[Rd] = 1`.
2. **Tagged producers clear `RAW_MASK[Rd] = 0`:** Fixnum arithmetic (`ADD.FIX*`, `SUB.FIX`, `MUL.FIX`, `DIV.FIX`), allocation (`ALLOC*`), tagged loads (`LD`, `LD.CAR`, `LD.CDR`), type/comparison tests (`TST`, `TST.SHAPE`, `CMP.TAGGED`, `EQ`), queue receives (`RECV`, `TRY.RECV`), tagged atomics (`CAS.TAGGED`, `FAA`), tagged stack pops (`POP`, `POP.MULTI`), `FIX.TAG`, and capability operations (`MKCAP`, `NARROW`, `SEAL`, `UNSEAL`) clear `RAW_MASK[Rd] = 0`.
3. **Verbatim copy:** `MOV Rd, Rs` copies both the 64-bit word and `RAW_MASK[Rs]` verbatim to `Rd`.
4. **Immediate anti-forgery:** In user/capability mode, `LI`, `LUI`, and `LI32` inspect the resulting bits `[2:0]`; if they equal a pointer or header tag (`001`, `011`, `111`), hardware sets `RAW_MASK[Rd] = 1` automatically so user code cannot synthesize heap references. Fixnums (bit `0 = 0`) and special immediates (`101`: `nil`, `t`, characters, single-floats) leave `RAW_MASK[Rd] = 0`.
5. **Tagged consumers trap on `RAW_MASK = 1` in user/capability mode:** Hardware tracks `RAW_MASK` identically in both Supervisor and User modes so GC root scanning always knows which registers hold raw words, while Supervisor mode bypasses consumer traps so privileged runtime code can `LDR` tagged words from global or shared memory. In user/capability mode (`priv_mode = 1`), any fixnum-expecting operand with `RAW_MASK = 1` traps `TRAP_NOT_FIXNUM` (`ADD.FIX*`, `SUB.FIX`, `MUL.FIX`, `DIV.FIX`, `FIX.UNTAG`, `ALLOCV` length, `FAA` delta, `SEND`/`RECV`/`TRY.RECV` queue descriptor), and any tagged/ref/capability-expecting operand with `RAW_MASK = 1` traps `TRAP_NOT_REF` (`TST`, `TST.SHAPE`, `CMP.TAGGED`, `EQ`, `ALLOC.CONS` nonzero operands, `LD*`, `ST*`, `CALL.IC`, `TAILCALL.IC`, `CALL.CLOSURE`, `SEND` value, `CAS.TAGGED`, `FAA` address, `PUSH`/`PUSH.MULTI`, and Family 8 capability instructions). Raw arithmetic, bitwise, `PUSH.RAW`, `STR.RAW`, and `FIX.TAG` accept registers regardless of `RAW_MASK`.

---

## 3. Family 1: Tagged Arithmetic, Type Tests & Conversions

### 3.1 Type Test Instructions

#### `TST Rd, Rs, #tag`

Test whether `Rs` matches the given tag class. If `RAW_MASK[Rs] == 1`, trap `TRAP_NOT_REF`. Otherwise write `t` to `Rd` on match, `nil` on mismatch, and clear `RAW_MASK[Rd] = 0`.

| Tag Constant | Matches |
|:--:|:--|
| `TAG_FIXNUM` | `(Rs & 1) == 0` |
| `TAG_REF` | `(Rs & 3) == 1` |
| `TAG_CONS` | `(Rs & 7) == 3` |
| `TAG_SPECIAL` | `(Rs & 7) == 5` |
| `TAG_NIL` | `Rs == 0x05` |
| `TAG_CHAR` | `(Rs & 0xFF) == 0x35` |
| `TAG_SFLOAT` | `(Rs & 0xFF) == 0x3D` |
| `TAG_HEADER` | `(Rs & 7) == 7` |

**Cycles:** 1  
**Traps:** `TRAP_NOT_REF` (if `RAW_MASK[Rs] == 1`)

#### `TST.SHAPE Rd, Rs, #shape_id`

Test whether the object referenced by `Rs` has the given shape ID. In user/capability mode, if `RAW_MASK[Rs] == 1`, hardware traps `TRAP_NOT_REF`. If `Rs` is a tagged non-ref (fixnum or special immediate), `TST.SHAPE` writes `nil` to `Rd` and clears `RAW_MASK[Rd] = 0`. On a valid ref (requiring `PERM_R` and not sealed in capability mode; `TRAP_CAPABILITY_VIOLATION` on failure), hardware checks the shape-cache hint in ref bits `[58:51]`; on hint mismatch, it loads Word 0 of the object header and compares bits `[55:24]`. Writes `t` to `Rd` on match, `nil` on mismatch, and clears `RAW_MASK[Rd] = 0`.

**Cycles:** 1 (hint hit), 1 + memory latency (hint miss, header load)  
**Traps:** `TRAP_NOT_REF`, `TRAP_CAPABILITY_VIOLATION`, `TRAP_MEM_FAULT`

### 3.2 Fixnum Arithmetic

All fixnum arithmetic instructions check that both operands have `RAW_MASK == 0` and bit `0 == 0` (trapping `TRAP_NOT_FIXNUM` otherwise), perform signed 63-bit arithmetic, trap `TRAP_FIXNUM_OVERFLOW` on overflow, and clear `RAW_MASK[Rd] = 0`.

#### `ADD.FIX Rd, Rs1, Rs2`

```
if RAW_MASK[Rs1] or RAW_MASK[Rs2] or (Rs1 & 1) != 0 or (Rs2 & 1) != 0:
    trap TRAP_NOT_FIXNUM
result = Rs1 + Rs2    // tag bits cancel: (a<<1) + (b<<1) = (a+b)<<1
if signed_overflow(Rs1, Rs2):
    trap TRAP_FIXNUM_OVERFLOW
Rd = result; RAW_MASK[Rd] = 0
```

**Cycles:** 1  
**Traps:** `TRAP_NOT_FIXNUM`, `TRAP_FIXNUM_OVERFLOW`

#### `SUB.FIX Rd, Rs1, Rs2`

Same structure as `ADD.FIX` with subtraction.

#### `MUL.FIX Rd, Rs1, Rs2`

```
if RAW_MASK[Rs1] or RAW_MASK[Rs2] or (Rs1 & 1) != 0 or (Rs2 & 1) != 0:
    trap TRAP_NOT_FIXNUM
a = Rs1 >> 1          // arithmetic shift to untag
result = a * Rs2      // Rs2 remains shifted: result = (a*b) << 1
if overflow:
    trap TRAP_FIXNUM_OVERFLOW
Rd = result; RAW_MASK[Rd] = 0
```

**Cycles:** 3–5 (shared 64×64 signed multiplier)  
**Traps:** `TRAP_NOT_FIXNUM`, `TRAP_FIXNUM_OVERFLOW`

#### `DIV.FIX Rd, Rs1, Rs2`

```
if RAW_MASK[Rs1] or RAW_MASK[Rs2] or (Rs1 & 1) != 0 or (Rs2 & 1) != 0:
    trap TRAP_NOT_FIXNUM
if Rs2 == 0:
    trap TRAP_DIVIDE_BY_ZERO
a = Rs1 >> 1
b = Rs2 >> 1
if a == -2^62 and b == -1:
    trap TRAP_FIXNUM_OVERFLOW
Rd = (a / b) << 1; RAW_MASK[Rd] = 0
```

**Cycles:** 8–32 (iterative divider)  
**Traps:** `TRAP_NOT_FIXNUM`, `TRAP_FIXNUM_OVERFLOW`, `TRAP_DIVIDE_BY_ZERO`

#### `ADD.FIX.IMM Rd, Rs, #imm`

Immediate-operand variant. `imm` is a pre-tagged 16-bit signed fixnum constant (bit 0 = 0).

#### `CMP.TAGGED Rd, Rs1, Rs2`

Tagged comparison with type-aware rules. Traps `TRAP_NOT_REF` if either operand has `RAW_MASK == 1`. Writes a pre-tagged fixnum to `Rd` and clears `RAW_MASK[Rd] = 0`:

- Fixnum–fixnum: numeric order (`-2` if `Rs1 < Rs2`, `0` if equal, `+2` if `Rs1 > Rs2`).
- Two words sharing one other primary tag (bits `2:0`): identity comparison (`0` if equal, `+2` if distinct).
- Any other pair: `TRAP_TYPE_MISMATCH` (a general ref `001` and a cons ref `011` are distinct for `CMP.TAGGED`; `EQ` compares any two tagged words).

**Cycles:** 1–2  
**Traps:** `TRAP_NOT_REF`, `TRAP_TYPE_MISMATCH`

#### `EQ Rd, Rs1, Rs2`

Tagged word identity comparison. Traps `TRAP_NOT_REF` if either operand has `RAW_MASK == 1`. Writes `t` to `Rd` if `Rs1 == Rs2`, else `nil`, and clears `RAW_MASK[Rd] = 0`. (Raw 64-bit integer equality uses scalar `SUB`/`XOR` with `BR.EQ`.)

**Cycles:** 1  
**Traps:** `TRAP_NOT_REF`

### 3.3 Tagged / Raw Conversion and Verbatim Copy (`opcode = 000111`)

#### `FIX.TAG Rd, Rs` (`func = 00000`)

Convert a raw signed 64-bit integer in `Rs` to a tagged 63-bit fixnum.

```
if (int64_t)Rs < -2^62 or (int64_t)Rs > (2^62 - 1):
    trap TRAP_FIXNUM_OVERFLOW
Rd = Rs << 1
RAW_MASK[Rd] = 0
```

**Cycles:** 1  
**Traps:** `TRAP_FIXNUM_OVERFLOW`

#### `FIX.UNTAG Rd, Rs` (`func = 00001`)

Convert a tagged fixnum in `Rs` to a raw signed 64-bit wrapping integer in `Rd`.

```
if RAW_MASK[Rs] or (Rs & 1) != 0:
    trap TRAP_NOT_FIXNUM
Rd = (int64_t)Rs >> 1    // arithmetic right shift
RAW_MASK[Rd] = 1
```

**Cycles:** 1  
**Traps:** `TRAP_NOT_FIXNUM`

#### `MOV Rd, Rs` (`func = 00010`)

Copy the 64-bit value AND `RAW_MASK[Rs]` verbatim from `Rs` to `Rd`.

```
Rd = Rs
RAW_MASK[Rd] = RAW_MASK[Rs]
```

**Cycles:** 1  
**Traps:** None

---

## 4. Family 2: Allocation

All Family 2 allocation instructions clear `RAW_MASK[Rd] = 0` and return an unrestricted ref with `bits[63:61] = 000` (`CAP_BOUNDED = 0`, matching shared-heap refs with bits `[63:51] = 0`).

### 4.1 `ALLOC Rd, #words, #header_template`

Allocate a fixed-size object (`words` in `0..31`) in the tile's nursery.

```
size = words             // payload words, header excluded
if np + (size + 1) * 8 > nl:
    trap TRAP_NURSERY_OVERFLOW
*np = header_template with size field set to size
zero the size payload words at (np + 8) .. (np + size * 8)
Rd = np | TAG_REF | CAP_R_W_META
RAW_MASK[Rd] = 0
np = np + (size + 1) * 8
```

The payload is zeroed so every traced word holds fixnum `0` until initialized ([01-object-model.md](01-object-model.md) § 6).

**Cycles:** 1 (fast path)  
**Traps:** `TRAP_NURSERY_OVERFLOW`

### 4.2 `ALLOC.CONS Rd, Rs_car, Rs_cdr`

Allocate a cons cell holding two tagged registers' values.

```
car = nil if Rs_car field == 0 else Rs_car
cdr = nil if Rs_cdr field == 0 else Rs_cdr
if (Rs_car != 0 and RAW_MASK[Rs_car]) or (Rs_cdr != 0 and RAW_MASK[Rs_cdr]):
    trap TRAP_NOT_REF
if np + CONS_SIZE > nl:
    trap TRAP_NURSERY_OVERFLOW
*np = header_template[0] with size field set to 2
*(np + 8) = car
*(np + 16) = cdr
Rd = np | TAG_CONS_REF | CAP_R_W_META
RAW_MASK[Rd] = 0
np = np + 24
```

Both registers are read before `np` advances. A field encoding `0` yields `nil` rather than `r0`'s value. Headerless cons ([01-object-model.md](01-object-model.md) § 4.1) remains an implementation option outside the shared heap.

**Cycles:** 1 (fast path)  
**Traps:** `TRAP_NOT_REF`, `TRAP_NURSERY_OVERFLOW`

### 4.3 `ALLOCV Rd, Rs_length, #header_template`

Allocate a variable-length object (vector, string, or bytevector), emitting a 1-word header for `size ≤ 65,535` payload words and a **2-word extended header** ([01-object-model.md](01-object-model.md) § 3.5.1) for `size > 65,535` payload words.

```
if RAW_MASK[Rs_length] or (Rs_length & 1) != 0:
    trap TRAP_NOT_FIXNUM
len = (int64_t)Rs_length >> 1
if len < 0 or len > (2^48 - 2):
    trap TRAP_BAD_LENGTH
size = len + 1                              // payload words: length slot + elements
if size <= 65535:
    total_bytes = (size + 1) * 8            // 1-word header + payload
    if np + total_bytes > nl:
        trap TRAP_NURSERY_OVERFLOW
    *np = header_template with size field set to size
    zero payload words; *(np + 8) = Rs_length
else:
    total_bytes = (size + 2) * 8            // 2-word extended header + payload
    if np + total_bytes > nl:
        trap TRAP_NURSERY_OVERFLOW          // runtime allocates in cluster SRAM, LPDDR, or shared heap
    *np       = Word0(hdr-sub=11111, size=0xFFFF, shape=template.shape, gc=template.gc)
    *(np + 8) = Word1(tag=111, actual_hdr_sub=template.hdr_sub, rsvd=0, extended_size=size)
    zero payload words; *(np + 16) = Rs_length
Rd = np | TAG_REF | CAP_R_W_META
RAW_MASK[Rd] = 0
np = np + total_bytes
```

Because `total_bytes` for an extended-header object exceeds the `256 KiB` tile nursery, `ALLOCV` with `size > 65,535` naturally traps `TRAP_NURSERY_OVERFLOW` after validating `len` and `Rs_length`, allowing the runtime's overflow handler to allocate the 2-word-header object in cluster shared SRAM, private LPDDR4X/5, or the shared heap and return via `ERET.NEXT`.

**Cycles:** 2 (fast path)  
**Traps:** `TRAP_NOT_FIXNUM`, `TRAP_BAD_LENGTH`, `TRAP_NURSERY_OVERFLOW`

### 4.4 `ALLOC.CLOSURE Rd, Rs_code, #env_size`

Allocate a closure with a code entry point and `env_size` environment slots (`0..31`) using header template `1`.

```
size = 1 + env_size
if np + (size + 1) * 8 > nl:
    trap TRAP_NURSERY_OVERFLOW
*np = header_template[1] with size field set to size
zero payload words
*(np + 8) = Rs_code
Rd = np | TAG_REF | CAP_R_W_META
RAW_MASK[Rd] = 0
np = np + (size + 1) * 8
```

**Cycles:** 1–2 (fast path)  
**Traps:** `TRAP_NURSERY_OVERFLOW`

---

## 5. Family 3: Field Access with Barriers

All Family 3 instructions enforce:
1. **Ref and `RAW_MASK` check:** `Rs` MUST have `RAW_MASK[Rs] == 0` and ref tag (`001` or `011`; `011` for cons ops), trapping `TRAP_NOT_REF` / `TRAP_NOT_CONS` otherwise.
2. **Capability checks (REQUIRED):** Check permissions (`PERM_R` for loads; `PERM_W` for stores, plus `PERM_STORE_REF` when storing a ref), reject sealed capabilities, resolve `CAP_BOUNDED` descriptors (`hdr-sub = 10001`) and check bounds, and forbid mutator stores to `hdr-sub = 10001` objects (`TRAP_CAPABILITY_VIOLATION`).
3. **Extended-header offset adjustment:** When Word 0 at `base_addr` has `hdr-sub == 11111`, payload word `0` begins at `base_addr + 16` (`+8` bytes) rather than `base_addr + 8`.
4. **Shared-heap checks:** Loads from MegaPad's shared heap returning a ref outside shared-heap ranges trap `TRAP_SHARED_REF` ([05-memory-gc.md](05-memory-gc.md) § 12.8); stores into shared objects enforce shared-heap closure (`TRAP_SHARED_STORE`) and clear ref metadata bits `[63:51]` ([05-memory-gc.md](05-memory-gc.md) § 4.5).

### 5.1 `LD Rd, Rs, #field`

Load tagged word from object field `field` (`0..31`). Clears `RAW_MASK[Rd] = 0`. If `Rs` lacks `PERM_W` (read-only capability) and the loaded value is a ref, hardware clears `CAP_W` (`PERM_W` and `PERM_STORE_REF`) on `Rd` (read-only propagation). Accessing tagged fields beyond index `31` in large or extended-header vectors and records uses `NARROW` to shift a capability's `base_offset` to the target element followed by `LD #0` / `ST.WB #0` (while raw bytevectors and strings use capability-checked `LDR`/`LDW`/`LDH`/`LDB` and `STR`/`STW`/`STH`/`STB`).

```
base = resolve_cap_read(Rs, field)          // checks RAW_MASK, tag, PERM_R, seal, bounds
payload_base = base + (16 if is_ext_hdr(base) else 8)
val = *(payload_base + field * 8)
check_shared_load(base, val)                // TRAP_SHARED_REF if out-of-range shared ref
Rd = propagate_ro(Rs, val)
RAW_MASK[Rd] = 0
```

**Cycles:** 1 + memory latency  
**Traps:** `TRAP_NOT_REF`, `TRAP_CAPABILITY_VIOLATION`, `TRAP_SHARED_REF`, `TRAP_MEM_FAULT`

### 5.2 `LD.CAR Rd, Rs` / `LD.CDR Rd, Rs`

Specialized tagged loads for cons cells (field `0` / field `1`), enforcing `TAG_CONS`, `RAW_MASK`, capability read checks, read-only propagation, and shared-ref checks. Clear `RAW_MASK[Rd] = 0`.

**Cycles:** 1 + memory latency  
**Traps:** `TRAP_NOT_CONS`, `TRAP_NOT_REF`, `TRAP_CAPABILITY_VIOLATION`, `TRAP_SHARED_REF`, `TRAP_MEM_FAULT`

### 5.3 `ST Rs, #field, Rt`

Store tagged word `Rt` to object field `field` **without write barrier**. Traps `TRAP_NOT_REF` if `RAW_MASK[Rs] == 1` or `RAW_MASK[Rt] == 1`. Permitted only when initializing a newly allocated object before it becomes reachable or storing non-refs ([05-memory-gc.md](05-memory-gc.md) § 3 Invariant 3). Still enforces capability checks, `hdr-sub = 10001` immutability, and shared-heap store checks.

**Cycles:** 1  
**Traps:** `TRAP_NOT_REF`, `TRAP_CAPABILITY_VIOLATION`, `TRAP_SHARED_STORE`, `TRAP_MEM_FAULT`

### 5.4 `ST.WB Rs, #field, Rt`

Store tagged word `Rt` to object field `field` with **hardware write barrier**. This is the primary store instruction for mutating reachable objects.

```
if RAW_MASK[Rs] or RAW_MASK[Rt]:
    trap TRAP_NOT_REF
base = resolve_cap_write(Rs, field, Rt)     // checks tag, PERM_W, PERM_STORE_REF if is_ref(Rt), seal, bounds, not hdr-sub 10001
payload_base = base + (16 if is_ext_hdr(base) else 8)
addr = payload_base + field * 8
val_to_write = check_and_strip_shared_store(addr, Rt)
*(addr) = val_to_write

if is_ref(Rt) and cross_generation(Rs, Rt):
    card_mark(addr)
```

**Cycles:** 1–2 (fast path)  
**Traps:** `TRAP_NOT_REF`, `TRAP_CAPABILITY_VIOLATION`, `TRAP_BARRIER_OVERFLOW`, `TRAP_SHARED_STORE`, `TRAP_MEM_FAULT`

### 5.5 `ST.CAR Rs, Rt` / `ST.CDR Rs, Rt`

Barriered stores to cons cell fields `0` and `1`, equivalent to `ST.WB` with cons tag check.

---

## 6. Family 4: Dynamic Dispatch

Every call — `CALL.DIRECT`, `CALL.CLOSURE`, `CALL.REG`, and `CALL.IC` on a hit — pushes a 2-word frame onto the tagged stack (`sp`), and `RET` pops it:

```
push_frame(return_addr):
    *(sp - 8)  = lr
    *(sp - 16) = fp
    sp = sp - 16
    lr = return_addr      // pc + 4
    fp = sp
```

Tail calls jump without pushing a frame. In user/capability mode, `CALL.CLOSURE` and `CALL.IC` require `PERM_X` on executable targets; invoking a **sealed capability** with `PERM_X` performs an atomic entry transition that unseals the target closure/receiver inside the callee frame (`TRAP_CAPABILITY_VIOLATION` if `PERM_X` is absent).

### 6.1 `CALL.IC Rs_receiver`

Inline-cached dynamic dispatch keyed by `(pc, receiver_shape)`.

```
if RAW_MASK[Rs_receiver] or Rs_receiver is not a ref (tag 001 or 011):
    trap TRAP_NOT_REF
check_cap_dispatch(Rs_receiver)             // permits sealed entry cap with PERM_X
hdr = *(untag_ref(Rs_receiver))
shape = shape_id(hdr) if is_header(hdr) else 0
entry = ic_lookup(pc, shape)

if entry.valid:
    push_frame(pc + 4)
    pc = entry.code_entry
else:
    trap TRAP_IC_MISS
```

The hardware IC table is a per-core structure (16-entry CAM or 64-entry 2-way SRAM-backed cache; see [03-core.md](03-core.md) § 5.2). Each entry holds `call site` (48 bits), `shape` (32 bits), `code_entry` (48 bits), and `valid` (1 bit).

**Cycles:** 1 + memory latency (hit), full trap latency (miss)  
**Traps:** `TRAP_NOT_REF`, `TRAP_CAPABILITY_VIOLATION`, `TRAP_IC_MISS`, `TRAP_MEM_FAULT`

### 6.2 `IC.INSTALL Rs_site, Rs_receiver, Rs_entry`

Install or update an inline-cache entry. **Privileged (Supervisor mode only):** traps `TRAP_PRIVILEGE` in user/capability mode.

```
if priv_mode != 0:
    trap TRAP_PRIVILEGE
shape = shape_of(Rs_receiver)               // 0 if not a ref
ic_table[(Rs_site, shape)] = { Rs_entry, valid=1 }
```

**Cycles:** 1–2 (+ memory latency for header)  
**Traps:** `TRAP_PRIVILEGE`

### 6.3 `CALL.DIRECT #offset`

Direct PC-relative call (`offset` in instructions from this instruction, range ±128 KiB).

**Cycles:** 1  
**Traps:** None

### 6.4 `CALL.CLOSURE Rs_closure`

Call a closure (or sealed closure capability with `PERM_X`).

```
if RAW_MASK[Rs_closure] or Rs_closure is not a ref:
    trap TRAP_NOT_CLOSURE
target = resolve_cap_call(Rs_closure)       // checks PERM_X; performs sealed entry unseal if sealed
if hdr_sub(target) != 00100:
    trap TRAP_NOT_CLOSURE
code = *(payload_base(target) + 0)
push_frame(pc + 4)
pc = code
```

**Cycles:** 1 + memory latency  
**Traps:** `TRAP_NOT_CLOSURE`, `TRAP_CAPABILITY_VIOLATION`, `TRAP_MEM_FAULT`

### 6.5 `RET`

Return through `lr`, restoring `sp`, `fp`, and `lr` from the tagged stack frame.

**Cycles:** 1  
**Traps:** None

### 6.6 `TAILCALL.IC Rs_receiver`

Tail-call variant of `CALL.IC` without pushing a frame.

### 6.7 `TAILCALL.DIRECT #offset`

Tail-call variant of `CALL.DIRECT` without pushing a frame.

### 6.8 `CALL.REG Rs`

Call the address in `Rs`, pushing a frame. In user/capability mode, `Rs` MUST carry `PERM_X` (`TRAP_CAPABILITY_VIOLATION` otherwise).

**Cycles:** 1  
**Traps:** `TRAP_CAPABILITY_VIOLATION` (in user mode without `PERM_X`)

---

## 7. Family 5: Pointer Prefetch

### 7.1 `PREFETCH.REF Rs`

Non-blocking prefetch of the object header and first 64-byte line of `Rs` (no-op if `RAW_MASK[Rs] == 1`, non-ref, sealed, or unmapped).

**Cycles:** 1 (non-blocking)  
**Traps:** None

### 7.2 `PREFETCH.FIELD Rs, #field`

Non-blocking prefetch of field `field` of `Rs` (accounting for extended-header offset when known).

**Cycles:** 1 (non-blocking)  
**Traps:** None

### 7.3 `PREFETCH.CDR Rs`

Prefetch for list traversal: if `Rs` is a valid cons ref (`RAW_MASK[Rs] == 0`), loads `cdr` and issues a non-blocking prefetch for its referent.

**Cycles:** 1  
**Traps:** None

### 7.4 `GATHER.PREFETCH Rs_base, Rs_index_vec, #count` *(Optional)*

Batch prefetch of `count` elements from `Rs_base` indexed by `Rs_index_vec`.

**Cycles:** `count` (pipelined)  
**Traps:** None  
**Conformance:** OPTIONAL (LM-1 Scaled)

---

## 8. Family 6: Concurrency & Messaging

### 8.1 `SEND Rs_queue, Rt_value`

Enqueue a tagged word onto a hardware message queue.

```
if RAW_MASK[Rs_queue] or (Rs_queue & 1) != 0:
    trap TRAP_NOT_FIXNUM
if RAW_MASK[Rt_value]:
    trap TRAP_NOT_REF
qdesc = (int64_t)Rs_queue >> 1
tile = qdesc >> 2
if tile < 0 or tile >= 16:                  // 2 clusters × 8 tiles = tiles 0..15
    trap TRAP_NO_ROUTE
if queue_full(tile, qdesc & 3):
    trap TRAP_QUEUE_FULL
enqueue(tile, qdesc & 3, Rt_value)
```

Queue descriptors are fixnums encoding `tile × 4 + queue` across all **16 tiles (`0..15`)**: Cluster 0 owns tiles `0..7` and Cluster 1 owns tiles `8..15`. Messages targeting another tile in the same cluster travel across the cluster message router; messages targeting the other cluster travel over the 4-endpoint NoC (VC0 for mutator queues, VC1 for GC queue Q2). Only negative tile IDs or tile IDs `≥ 16` trap `TRAP_NO_ROUTE`. See [04-soc.md](04-soc.md) § 4.4 and § 6.4.

**Cycles:** 1 (local fast path); NoC latency for cross-cluster send  
**Traps:** `TRAP_NOT_FIXNUM`, `TRAP_NOT_REF`, `TRAP_NO_ROUTE`, `TRAP_QUEUE_FULL`

### 8.2 `RECV Rd, Rs_queue`

Dequeue a tagged word from a hardware message queue, stalling the thread (and handing the core to ready peer threads) while empty. Clears `RAW_MASK[Rd] = 0`. Validates `Rs_queue` identically to `SEND` (`tile` in `0..15`).

**Cycles:** 1 (if non-empty); stalls until arrival if empty  
**Traps:** `TRAP_NOT_FIXNUM`, `TRAP_NO_ROUTE`

### 8.3 `TRY.RECV Rd, Rd2, Rs_queue`

Non-blocking receive. Writes the dequeued word (or `nil`) to `Rd` and `t` (success) or `nil` (empty) to `Rd2`, clearing both `RAW_MASK[Rd]` and `RAW_MASK[Rd2]`.

**Cycles:** 1  
**Traps:** `TRAP_NOT_FIXNUM`, `TRAP_NO_ROUTE`

### 8.4 `CAS.TAGGED Rd, Rs_addr, Rs_expected, Rt_new`

Atomic compare-and-swap on a tagged word at the address's home (tile SRAM, Cluster 0/1 SRAM crossbar, private LPDDR controller, or MegaPad host link). Traps `TRAP_NOT_REF` if any operand has `RAW_MASK == 1`; enforces capability write/store-ref checks, shared-heap load/store checks, and write-barrier firing when storing a cross-generation ref. Writes `t` or `nil` to `Rd` and clears `RAW_MASK[Rd] = 0`.

```
old = atomic_cas_at_home(addr, Rs_expected, Rt_new)
Rd = t if (old == Rs_expected) else nil
RAW_MASK[Rd] = 0
```

The read, compare, and conditional store travel as a single request to the word's home controller, executing atomically under per-home sequential consistency ([05-memory-gc.md](05-memory-gc.md) § 6.2).

**Cycles:** Variable (home latency)  
**Traps:** `TRAP_NOT_REF`, `TRAP_CAPABILITY_VIOLATION`, `TRAP_SHARED_STORE`, `TRAP_SHARED_REF`, `TRAP_MEM_FAULT`

### 8.5 `FAA Rd, Rs_addr, Rs_delta`

Atomic fetch-and-add on a tagged fixnum at the address's home. Traps `TRAP_NOT_REF` if `RAW_MASK[Rs_addr] == 1`, and `TRAP_NOT_FIXNUM` if `RAW_MASK[Rs_delta] == 1`, `Rs_delta` is not a fixnum, or the loaded word is not a fixnum (writing nothing on trap). Clears `RAW_MASK[Rd] = 0`.

**Cycles:** Variable (home latency)  
**Traps:** `TRAP_NOT_REF`, `TRAP_NOT_FIXNUM`, `TRAP_FIXNUM_OVERFLOW`, `TRAP_CAPABILITY_VIOLATION`, `TRAP_MEM_FAULT`

### 8.6 `FENCE.GC`

Memory fence for GC phase coordination. Waits until the cluster's movement engines are idle (with all final writes acknowledged by their home controllers — Cluster SRAM, LPDDR, or MegaPad's link response) and all buffered card marks have drained across homes ([05-memory-gc.md](05-memory-gc.md) § 6.5).

**Cycles:** Variable  
**Traps:** None

---

## 9. Family 7: Region & Bulk Operations (Movement Engine)

These instructions enqueue asynchronous bulk work onto the cluster's **movement engines** ([04-soc.md](04-soc.md) § 5.3). Movement engines carry a **64-byte (8-word) burst path** across the 4-endpoint NoC and host link reaching Cluster 0 SRAM, Cluster 1 SRAM, private LPDDR4X/5, and MegaPad's shared heap, enforcing the four shared-heap movement rules of [05-memory-gc.md](05-memory-gc.md) § 12.3. All `ENQ.*` instructions are **privileged (Supervisor mode only)** and trap `TRAP_PRIVILEGE` in user/capability mode.

### 9.1 `ENQ.SCAN Rs_region, Rd_result`

Enqueue a region for pointer scanning. The scanner walks objects by 1-word and 2-word extended headers, skipping raw words by layout, and streams `(object, field, target_ref)` tuples to the cluster scanner FIFO.

**Cycles:** 1 (enqueue)  
**Traps:** `TRAP_PRIVILEGE`, `TRAP_ENGINE_BUSY`

### 9.2 `ENQ.COPY Rs_src_region, Rd_dst_region`

Enqueue region-to-region live-object evacuation with forwarding-pointer installation (preserving copy-then-flip order in the shared heap).

**Cycles:** 1 (enqueue)  
**Traps:** `TRAP_PRIVILEGE`, `TRAP_ENGINE_BUSY`

### 9.3 `ENQ.FIXUP Rs_pointer_list, Rs_forwarding_table`

Enqueue pointer fixup across a pointer list and forwarding table (stripping ref metadata bits `[63:51]` when writing into shared objects).

**Cycles:** 1 (enqueue)  
**Traps:** `TRAP_PRIVILEGE`, `TRAP_ENGINE_BUSY`

### 9.4 `ENQ.COMPACT Rs_region`

Enqueue compaction of a private-heap region.

**Cycles:** 1 (enqueue)  
**Traps:** `TRAP_PRIVILEGE`, `TRAP_ENGINE_BUSY`

### 9.5 `POLL.ENGINE Rd, Rs_descriptor`

Poll completion of an enqueued movement-engine operation (`t` = complete, `nil` = running, fixnum = error). Hardware reports completion (`t`) only after the engine's final write has been acknowledged by its home controller (Cluster SRAM, LPDDR controller, or MegaPad host-link response). Clears `RAW_MASK[Rd] = 0`.

**Cycles:** 1  
**Traps:** None

### 9.6 `AWAIT.ENGINE Rs_descriptor`

Block the calling hardware thread (yielding pipeline slots to ready peer threads) until the movement-engine operation completes and its final write has been acknowledged by its home controller.

**Cycles:** Variable  
**Traps:** None

---

## 10. Family 8: Capability / Safety Mode *(REQUIRED)*

**Conformance:** **REQUIRED** on every Leviathan chiplet (Decision 27 sandbox isolation). All five instructions share opcode `010101` ([07-encoding.md](07-encoding.md) § 5.9).

### 10.1 Capability Representation and Permissions

Capabilities preserve the 64-bit register width through two cooperating layers:

1. **Fast-path permission and descriptor bits in ref `[63:61]`** ([01-object-model.md](01-object-model.md) § 3.3):
   - Bit `61` (`CAP_R`): read permission
   - Bit `62` (`CAP_W`): write permission
   - Bit `63` (`CAP_BOUNDED`): when `1`, the ref's address names a hardware-checked **capability descriptor object** (`hdr-sub = 10001`; [01-object-model.md](01-object-model.md) § 4.8) holding `[target_ref, base_offset, length, perms_and_seal_type]`. Hardware caches active descriptors in a small per-thread capability cache and forbids all mutator writes to `hdr-sub = 10001`.
   - When `CAP_BOUNDED = 0`, `bits[62:61] = 00` is an unrestricted ref (`PERM_R | PERM_W | PERM_X | PERM_STORE_REF`, matching shared-heap refs with bits `[63:51] = 0`), `01` (`CAP_R = 1, CAP_W = 0`) is a fast-path read-only propagated ref (`PERM_R | PERM_X`), `10` is write-only (`PERM_W`), and `11` is explicit R+W (`PERM_R | PERM_W | PERM_X | PERM_STORE_REF`).
   - When `CAP_BOUNDED = 1` (unsealed), effective permissions intersect the descriptor mask with the handle's fast-path bits (`effective_r = ref[61] & desc.perms[0]`, `effective_w = ref[62] & desc.perms[1]`, `effective_store_ref = ref[62] & desc.perms[3]`, `effective_x = desc.perms[2]`, `effective_seal = desc.perms[4]`), so clearing `bit 62` propagates read-only transitively across bounded capabilities without heap allocation on loads.
2. **5-bit Permission Mask** (used by `MKCAP`, `CHKCAP`, and descriptor `perms_and_seal_type[4:0]`):

| Bit | Mask | Name | Authority |
|:---:|:----:|------|-----------|
| 0 | `0x01` | `PERM_R` | Read fields or raw bytes within bounds |
| 1 | `0x02` | `PERM_W` | Write fields or raw bytes within bounds |
| 2 | `0x04` | `PERM_X` | Call / execute target (`CALL.CLOSURE`, `CALL.IC`, `CALL.REG`) |
| 3 | `0x08` | `PERM_STORE_REF` | Store references through this capability (without it, only non-refs may be written) |
| 4 | `0x10` | `PERM_SEAL` | Seal or unseal capabilities using a matching type token |

**Read-only propagation:** Loading a ref through a capability lacking `PERM_W` clears `CAP_W`, `PERM_W`, and `PERM_STORE_REF` on the loaded ref (aligning with [05-memory-gc.md](05-memory-gc.md) § 12.8 so a task given read-only inputs cannot mutate any transitively reachable object).

**Anti-forgery:** Dereferencing a non-ref or any register with `RAW_MASK = 1` traps `TRAP_NOT_REF` (or `TRAP_CAPABILITY_VIOLATION` on raw loads/stores in user mode). User-mode immediate loads producing pointer or header tags automatically set `RAW_MASK = 1` (§ 2.5).

### 10.2 `MKCAP Rd, Rs_ref, Rs_bounds, Rs_perms` (`func = 00000`)

**Privileged (Supervisor mode only):** Create a bounded capability from `Rs_ref`, a packed bounds word in `Rs_bounds` (`base_offset` in bits `[31:0]`, `length` in bits `[63:32]`, measured in words for tagged objects or bytes for bytevectors/raw slices), and the 5-bit permission mask in `Rs_perms[4:0]`. Allocates/initializes a `hdr-sub = 10001` descriptor (or sets fast-path bits when unbounded) and returns a ref with `CAP_BOUNDED = 1`, `CAP_R = perms[0]`, `CAP_W = perms[1]`, clearing `RAW_MASK[Rd] = 0`.

**Traps:** `TRAP_PRIVILEGE` (in user mode), `TRAP_NOT_REF`, `TRAP_NURSERY_OVERFLOW`

### 10.3 `CHKCAP Rs_cap, #perm` (`func = 00001`)

Verify that `Rs_cap` is an unsealed ref/capability (`RAW_MASK[Rs_cap] == 0`) possessing every permission bit set in the 5-bit immediate mask `#perm`. Traps `TRAP_CAPABILITY_VIOLATION` on permission mismatch or sealed capability.

**Cycles:** 1 (fast path / descriptor cache hit)  
**Traps:** `TRAP_NOT_REF`, `TRAP_CAPABILITY_VIOLATION`

### 10.4 `NARROW Rd, Rs_cap, Rs_new_bounds [, #perm_clear]` (`func = 00010`)

Allowed in user/capability mode. Monotonically shrinks bounds and clears selected permission bits to derive a strictly weaker capability. `Rs_new_bounds` packs the new relative `base_offset` in bits `[31:0]` and new `length` in bits `[63:32]`; bits `5:1` of the instruction hold a 5-bit `#perm_clear` mask (default `00000`, clearing no permissions; bit `k = 1` clears permission bit `k` via `old_perms & ~perm_clear`). If `Rs_cap` is sealed, or if the new range extends outside `Rs_cap`'s existing bounds, traps `TRAP_CAPABILITY_VIOLATION`. Never expands bounds or restores cleared permissions. Clears `RAW_MASK[Rd] = 0`.

**Traps:** `TRAP_NOT_REF`, `TRAP_CAPABILITY_VIOLATION`, `TRAP_NURSERY_OVERFLOW`

### 10.5 `SEAL Rd, Rs_cap, Rs_type` (`func = 00011`)

Seal `Rs_cap` using the 32-bit type token in `Rs_type` (which MUST carry `PERM_SEAL` authority for that type or execute in Supervisor mode). Produces a sealed capability descriptor (`CAP_BOUNDED = 1`, `sealed = 1`, `seal_type = type`). A sealed capability is opaque to `LD`, `ST`, `ST.WB`, `TST.SHAPE`, `CHKCAP`, and `NARROW` (`TRAP_CAPABILITY_VIOLATION`), and may be invoked only through `CALL.CLOSURE` or `CALL.IC` entry transitions when `PERM_X` is set. Clears `RAW_MASK[Rd] = 0`.

**Traps:** `TRAP_NOT_REF`, `TRAP_CAPABILITY_VIOLATION`, `TRAP_NURSERY_OVERFLOW`

### 10.6 `UNSEAL Rd, Rs_cap, Rs_type` (`func = 00100`)

Unseal a sealed capability `Rs_cap` using matching type authority in `Rs_type` (`PERM_SEAL` required, and `Rs_cap.seal_type == Rs_type.type`). Returns an unsealed capability with the descriptor's bounds and permissions and clears `RAW_MASK[Rd] = 0`. Traps `TRAP_CAPABILITY_VIOLATION` if `Rs_cap` is not sealed, lacks matching type, or `Rs_type` lacks `PERM_SEAL`.

**Traps:** `TRAP_NOT_REF`, `TRAP_CAPABILITY_VIOLATION`

---

## 11. Supplementary: Scalar, Raw Stack, Control Registers & System

### 11.1 Arithmetic (Untagged 64-Bit Wrapping)

`ADD`, `SUB`, `MUL`, `DIV`, `MOD` — operate on raw 64-bit integers modulo $2^{64}$ with no overflow trap (`DIV`/`MOD` by zero trap `TRAP_DIVIDE_BY_ZERO`) and set `RAW_MASK[Rd] = 1`.

### 11.2 Bitwise

`AND`, `OR`, `XOR`, `SHL`, `SHR`, `ASR`, `NOT` — operate on raw 64-bit words and set `RAW_MASK[Rd] = 1`.

### 11.3 Load/Store (Raw)

`LDR Rd, [Rs, #offset]` — load raw 64-bit doubleword (`RAW_MASK[Rd] = 1`)  
`STR Rt, [Rs, #offset]` — store raw 64-bit doubleword  
`LDB`, `STB` — byte load (`RAW_MASK[Rd] = 1`) / store  
`LDH`, `STH` — halfword (16-bit) load (`RAW_MASK[Rd] = 1`) / store  
`LDW`, `STW` — word (32-bit) load (`RAW_MASK[Rd] = 1`) / store

The offset is a signed byte offset. Each access clears the low address bits below its natural alignment, and narrow loads zero-extend. A narrow store writes only its own bytes via byte enables, preserving sibling bytes in tile SRAM, cluster shared SRAM, private LPDDR, and MegaPad lent memory ([05-memory-gc.md](05-memory-gc.md) § 6.2). In user/capability mode, `Rs` MUST be an unsealed capability with `PERM_R` (loads) or `PERM_W` (stores) whose bounds cover the access (forbidding raw untagged pointers and writes to `hdr-sub = 10001`; `TRAP_CAPABILITY_VIOLATION`). Supervisor mode permits raw address bases.

### 11.4 Control Flow

`BR #offset` — unconditional branch  
`BR.T Rs, #offset` — branch if `Rs` is not `nil` and not fixnum `0`  
`BR.NIL Rs, #offset` — branch if `Rs` is `nil`  
`BR.FIX.LT Rs, #offset` — branch if `Rs` is a fixnum below zero (`RAW_MASK[Rs] == 0`)  
`BR.FIX.EQ Rs, #offset` — branch if `Rs` is fixnum zero (`RAW_MASK[Rs] == 0` and `Rs == 0`)  
`BR.FIX.GT Rs, #offset` — branch if `Rs` is a fixnum above zero (`RAW_MASK[Rs] == 0`)  
`BR.EQ Rs, #offset` — branch if `Rs == 0` (accepts raw or tagged registers)  
`JR Rs` — jump to the address in `Rs`, without a frame (requires `PERM_X` in user mode)

Every branch counts its signed `offset` in 32-bit instructions from its own address.

### 11.5 Tagged and Untraced Raw Stack Operations

#### Tagged Stack (`sp`)

`PUSH Rs` — decrements `sp` by 8 and stores tagged word `Rs` (traps `TRAP_NOT_REF` if `RAW_MASK[Rs] == 1`)  
`POP Rd` — loads `[sp]`, increments `sp` by 8, clears `RAW_MASK[Rd] = 0`  
`PUSH.MULTI #bank, #bitmask` — pushes selected tagged registers in bank `0` (`r0`–`r15`) or bank `1` (`r16`–`r31`) from lowest-numbered up  
`POP.MULTI #bank, #bitmask` — pops selected tagged registers from highest-numbered down, clearing `RAW_MASK` for each restored register

#### Untraced Raw Stack (`rsp`, `[rsp_base, rsp_limit)`)

Each hardware thread owns a hardware-bounds-checked untraced raw stack (`8 KiB` default in tile SRAM) for spilling full 64-bit wrapping integers without exposing a forgeable stack pointer to user/capability code and without the collector ever scanning `[rsp_base, rsp_limit)`:

| Instruction | Opcode / Func | Semantics | Traps |
|-------------|:-------------:|-----------|-------|
| `PUSH.RAW Rs` | `110110` / `00010` | `if rsp - 8 < rsp_base: trap`; `rsp -= 8`; `*rsp = Rs` | `TRAP_STACK_OVERFLOW` |
| `POP.RAW Rd` | `110110` / `00011` | `if rsp >= rsp_limit: trap`; `Rd = *rsp`; `rsp += 8`; `RAW_MASK[Rd] = 1` | `TRAP_STACK_UNDERFLOW` |
| `LDR.RAW Rd, #slot` | `001110` (Format I) | `addr = rsp + sign_ext(slot)*8`; check `[rsp_base, rsp_limit)`; `Rd = *addr`; `RAW_MASK[Rd] = 1` | `TRAP_STACK_OVERFLOW`, `TRAP_STACK_UNDERFLOW` |
| `STR.RAW Rs, #slot` | `001111` (Format I) | `addr = rsp + sign_ext(slot)*8`; check `[rsp_base, rsp_limit)`; `*addr = Rs` | `TRAP_STACK_OVERFLOW`, `TRAP_STACK_UNDERFLOW` |
| `ADJ.RSP #slots` | `010110` (Format I) | `new_rsp = rsp + sign_ext(slots)*8`; check `[rsp_base, rsp_limit]`; `rsp = new_rsp` | `TRAP_STACK_OVERFLOW`, `TRAP_STACK_UNDERFLOW` |

### 11.6 Hardware Control Registers (`CTL.RD` / `CTL.WR`) and System Instructions

`CTL.RD Rd, Rs_idx, #ctl_id` (`opcode = 001100`, Format I) reads control register `#ctl_id` (indexed by `Rs_idx`, using `r0` / `00000` for scalar registers) into `Rd` and sets `RAW_MASK[Rd] = 1`.  
`CTL.WR Rs_val, Rs_idx, #ctl_id` (`opcode = 001101`, Format I) writes `Rs_val` into control register `#ctl_id` (indexed by `Rs_idx`, `r0` for scalar).

Any undefined `ctl_id` traps `TRAP_UNIMPLEMENTED`. Accessing a privileged register or writing a read-only register from user/capability mode traps `TRAP_PRIVILEGE`.

| `ctl_id` | Name | Access | Indexed | Description |
|:--------:|------|:------:|:-------:|-------------|
| `0x00` | `CTL_TRAP_TABLE` | Priv R/W | No | Per-thread trap vector table base address |
| `0x01` | `CTL_TEMPLATE` | Priv R/W | `Rs_idx` | Fast hardware header-template table entry (`0..255`) |
| `0x02` | `CTL_CARD_BASE` | Priv R/W | No | Card table base address |
| `0x03` | `CTL_CARD_SHIFT` | Priv R/W | No | Card size $\log_2$ (reset `6` = 64-byte cards) |
| `0x04` | `CTL_GEN_BOUNDARY` | Priv R/W | No | Generation boundary address (addresses $\ge$ boundary are old) |
| `0x05` | `CTL_QUEUE_BASE` | Priv R/W | No | Message-queue backing base address |
| `0x06` | `CTL_THREAD_START` | Priv W | `Rs_idx` | Start halted thread (`Rs_idx`: local thread `0..3` or global `tile*4 + thread`, `0..63`) at PC `Rs_val` (routed over NoC VC2 for remote tiles) |
| `0x07` | `CTL_THREAD_ARG` | Priv R/W | `Rs_idx` | Initial argument register (`r1`) staged for thread `Rs_idx` |
| `0x08` | `CTL_THREAD_CTRL` | Priv R/W | `Rs_idx` | Thread control & status (halt / safepoint-pause / resume / state bits; routed over NoC VC2 for remote tiles) |
| `0x09` | `CTL_PRIV_MODE` | Priv R/W, User R | No | Per-thread privilege level (`0` = Supervisor, `1` = User/Capability); Supervisor writes also clear `in_trap` so handlers unwinding to Supervisor or User mode exit trap state cleanly |
| `0x0A` | `CTL_RAW_MASK` | Priv R/W, User R | No | Per-thread 32-bit `RAW_MASK` register (`r0`–`r31`) |
| `0x0B` | `CTL_RSP` | Priv R/W, User R | No | Per-thread untraced raw stack pointer `rsp` |
| `0x0C` | `CTL_RSP_BASE` | Priv R/W, User R | No | Inclusive lower bound `rsp_base` of raw stack in tile SRAM |
| `0x0D` | `CTL_RSP_LIMIT` | Priv R/W, User R | No | Exclusive upper bound `rsp_limit` of raw stack in tile SRAM |
| `0x0E` | `CTL_ICACHE_FLUSH` | Priv R/W | No | Write invalidates the tile's 8 KiB instruction cache (required after code modification or JIT patching); read returns `0` |
| `0x10` | `CTL_SHARED_BASE` | Priv R/W | `Rs_idx` | Base of MegaPad shared-heap range slot `Rs_idx` |
| `0x11` | `CTL_SHARED_LIMIT` | Priv R/W | `Rs_idx` | Exclusive limit of shared-heap range slot `Rs_idx` |
| `0x12` | `CTL_LEND_BASE` | Priv R/W | `Rs_idx` | Staged base of LM-1 lent-to-MegaPad range slot `Rs_idx` |
| `0x13` | `CTL_LEND_LIMIT` | Priv R/W | `Rs_idx` | Staged exclusive limit of lent range slot `Rs_idx` |
| `0x14` | `CTL_LEND_COMMIT` | Priv R/W | `Rs_idx` | Write commits `lend_write` (`1` install / `0` withdraw) to `lm1_link` lend port; read returns `[7:0]` `lend_ranges` and `[8]` port ready |
| `0x18` | `CTL_BOOT_ADDR` | Priv R | No | MegaPad sideband `boot_addr` |
| `0x19` | `CTL_BOOT_LEN` | Priv R | No | MegaPad sideband `boot_len` |
| `0x1A` | `CTL_BOOT_ARG` | Priv R | No | MegaPad sideband `boot_arg` (`CHIPCTRL` control block address) |
| `0x1B` | `CTL_LINK_STATUS` | Priv R/W | No | Host-link sideband control/status (`[0]` `runtime_ready` R/W, `[1]` `stop_req` R, `[2]` `runtime_stopped` R/W, `[3]` doorbell pending/status) |
| `0x1C` | `CTL_BIST_CMD` | Priv R/W | No | Trigger or configure LM-1 built-in self-test (BIST) |
| `0x1D` | `CTL_BIST_STATUS` | Priv R | No | Aggregated BIST completion and pass/fail bitmask |

#### System Instructions

`TRAP #code` — explicit synchronous trap (`code < 0x80` vectors through `CTL_TRAP_TABLE`)  
`ERET` — return from trap handler to saved PC, restoring saved privilege mode  
`ERET.NEXT` — return from trap handler to saved PC + 4, restoring saved privilege mode  
`HALT` — halt the current hardware thread  
`NOP` — no operation  
`TILE.ID Rd`, `THREAD.ID Rd`, `CYCLE Rd`, `INSTRET Rd` — `SYS_INFO` reads (set `RAW_MASK[Rd] = 1`)

**Deprecated supervisor compatibility aliases (`TRAP 0x90..0x96`):** Earlier bootstrap tests configured core controls via `TRAP 0x90..0x96` (`SET_TRAP_TABLE`, `SET_TEMPLATE`, `SET_CARD_BASE`, `SET_CARD_SHIFT`, `SET_GEN_BOUNDARY`, `SET_QUEUE_BASE`, `START_THREAD`). These codes remain as **deprecated supervisor-only compatibility aliases** for the corresponding `CTL.WR` registers (`0x00`–`0x06`) until Parts 8e/8f migrate existing callers; executing them in user/capability mode traps `TRAP_PRIVILEGE`. Every other trap code from `0x80` up traps `TRAP_UNIMPLEMENTED`. LM-1's production I/O travels exclusively across the MegaPad host link rather than emulator host-console traps.

#### `SYS_INFO Rd, #sub`

| Sub | Mnemonic | Reads |
|:---:|----------|-------|
| 0 | `TILE.ID` | The tile's global ID (`0..15`) |
| 1 | `THREAD.ID` | The running hardware thread's number in its core (`0..3`) |
| 2 | `CYCLE` | The core's cycle counter |
| 3 | `TRAP.CAUSE` | The code of the last trap taken |
| 4 | `TRAP.PC` | The PC the last trap saved |
| 5 | `CARD.BASE` | The card table's base (`CTL_CARD_BASE`) |
| 6 | `CARD.SHIFT` | The card shift (`CTL_CARD_SHIFT`) |
| 7 | `GEN.BOUNDARY` | The generation boundary (`CTL_GEN_BOUNDARY`) |
| 8 | `QUEUE.BASE` | The queue base (`CTL_QUEUE_BASE`) |
| 9 | `GC.STATUS` | `1` while a cluster movement engine is busy, else `0` |
| 10 | — | Performance counter selected by `imm16[4:0]` |
| 11 | — | Entry count in the cluster scanner result FIFO |
| 12 | — | Object address of the scanner FIFO's head entry |
| 13 | — | Field index of the scanner FIFO's head entry |
| 14 | — | Reference of the scanner FIFO's head entry (pops entry) |
| 15 | `INSTRET` | Instructions retired by the reading thread since reset |

Sub-codes `16..31` are reserved (`TRAP_UNIMPLEMENTED`).

`CYCLE` counts core clock cycles since reset (stopping when the tile clock-gates a halted core). `INSTRET` counts instructions retired by the reading thread (excluding the reading `SYS_INFO`, faults that do not retire, instructions completed via `ERET.NEXT`, and stalled `RECV` retries). The architectural timing table in `chiplet/src/timing.h` charges:

| Entry | Cycles | Scope |
|-------|:------:|-------|
| `ISSUE` | 1 | Base instruction issue |
| `MUL` | 3 | `MUL.FIX` and raw `MUL` |
| `DIV` | 8 | `DIV.FIX`, raw `DIV`, and `MOD` |
| `ALLOCV` | 2 | `ALLOCV` fast path |
| `MEMORY_LATENCY` | 4 | Data-memory reads (`LD*`, `LDR*`, header probes, `CAS.TAGGED`, `FAA`) |
| `BARRIER_MARK` | 1 | Card-mark store on barrier fire |
| `TRAP_ENTRY` | 3 | Trap detection to handler entry |

The RTL's multi-cycle state machine takes 4 clocks for simple instructions, 5–11 for typical instructions, and ~68 for division (`rtl/doc/03-core-pipeline.md`). `INSTRET` matches across RTL, the Python reference model, and the C++ chiplet module.

Performance counters read by `SYS_INFO 10`:

| # | Counts |
|:-:|--------|
| 0 | Completed allocations |
| 1 | Bytes allocated (headers included) |
| 2 | Write-barrier card marks fired |
| 3 | Write-barrier stores filtered |
| 4 | Inline-cache hits (`CALL.IC`, `TAILCALL.IC`) |
| 5 | Inline-cache misses |
| 6 | Cycles a cluster movement engine was active |
| 7 | Nursery overflows (`TRAP_NURSERY_OVERFLOW`) |
| 8 | Core memory stall cycles (zero while another ready thread executes) |
| 9 | Words transferred to/from MegaPad's shared heap across the host link (`PERF_EXTMEM`) |

Counters above `9` read `0`. Counters never reset or pause; software measures intervals by subtraction.

### 11.7 Immediate Loads

`LI Rd, #imm16` — `Rd = sign_ext(imm16)`  
`LUI Rd, #imm16` — `Rd = imm16 << 16` (other bits zero)  
`LI32 Rd, #imm32` — `Rd = zero_ext(imm32)` from the following 32-bit word (PC advances by 8)

None of these tags its value; fixnum constants are written pre-tagged. In user/capability mode, if the resulting bits `[2:0]` equal `001`, `011`, or `111`, hardware sets `RAW_MASK[Rd] = 1` automatically so immediates cannot forge references; fixnum and special (`101`) immediates leave `RAW_MASK[Rd] = 0`.

---

## 12. Trap Code Summary

A trap's code indexes the per-thread trap vector table configured by `CTL_TRAP_TABLE` (`0x00`; deprecated alias `TRAP 0x90`): entry `code` is the 64-bit handler address at `CTL_TRAP_TABLE + code × 8`. Codes `< 0x80` vector through this table, elevating to Supervisor mode (`priv_mode = 0`) and returning via `ERET` or `ERET.NEXT`. A thread trapping with a zero table base or zero entry halts with the trap cause standing. A second trap taken while the thread is already inside a trap handler (`in_trap = 1`) halts the faulting thread fail-closed without overwriting the original `trap_pc`, `trap_cause`, or `saved_priv_mode`.

| Code | Mnemonic | Source |
|:----:|----------|--------|
| `0x01` | `TRAP_NOT_FIXNUM` | Fixnum-expecting op on non-fixnum or register with `RAW_MASK = 1` |
| `0x02` | `TRAP_FIXNUM_OVERFLOW` | Fixnum arithmetic or `FIX.TAG` overflow outside $[-2^{62}, 2^{62}-1]$ |
| `0x03` | `TRAP_DIVIDE_BY_ZERO` | Division or modulo by zero |
| `0x04` | `TRAP_TYPE_MISMATCH` | `CMP.TAGGED` on incompatible primary tags |
| `0x05` | `TRAP_NOT_REF` | Ref/tagged-expecting op on non-ref or register with `RAW_MASK = 1` |
| `0x06` | `TRAP_NOT_CONS` | Cons-expecting op on non-cons |
| `0x07` | `TRAP_NOT_CLOSURE` | `CALL.CLOSURE` on non-closure |
| `0x10` | `TRAP_NURSERY_OVERFLOW` | Nursery allocation exceeds `nl` (including large extended-header `ALLOCV`) |
| `0x11` | `TRAP_BAD_LENGTH` | `ALLOCV` with negative length or length exceeding the 48-bit extended payload limit |
| `0x20` | `TRAP_IC_MISS` | Inline cache miss |
| `0x30` | `TRAP_QUEUE_FULL` | `SEND` to a full hardware message queue |
| `0x32` | `TRAP_NO_ROUTE` | Queue descriptor naming a tile outside `0..15` (§ 8.1) |
| `0x40` | `TRAP_ENGINE_BUSY` | Movement engine command queue full |
| `0x50` | `TRAP_BARRIER_OVERFLOW` | Write-barrier remembered-set buffer overflow |
| `0x51` | `TRAP_SHARED_STORE` | Store into a shared object of a ref outside shared-heap ranges ([05-memory-gc.md](05-memory-gc.md) § 4.5) |
| `0x60` | `TRAP_CAPABILITY_VIOLATION` | Missing permission, bounds violation, sealed-cap access, mutator write to `hdr-sub = 10001`, or forbidden user-mode raw pointer |
| `0x61` | `TRAP_SHARED_REF` | Tagged load from shared heap yielding a ref outside shared-heap ranges ([05-memory-gc.md](05-memory-gc.md) § 12.8) |
| `0x62` | `TRAP_PRIVILEGE` | Supervisor-only instruction (`MKCAP`, `IC.INSTALL`, `ENQ.*`, `TRAP 0x90..0x96`) or privileged/read-only `CTL.RD`/`CTL.WR` executed in user/capability mode |
| `0x63` | `TRAP_MEM_FAULT` | Access to unmapped/reserved address range (`0x0008_0000_0000`–`0xFFFF_FFFF_FFFF`), unpopulated aperture offset, or refused/error host-link response |
| `0x70` | `TRAP_STACK_OVERFLOW` | Untraced raw stack access (`PUSH.RAW`, `LDR.RAW`, `STR.RAW`, `ADJ.RSP`) below `rsp_base`, or explicit software check on `sp` |
| `0x71` | `TRAP_STACK_UNDERFLOW` | Untraced raw stack access (`POP.RAW`, `LDR.RAW`, `STR.RAW`, `ADJ.RSP`) at or above `rsp_limit` |
| `0x7E` | `TRAP_UNIMPLEMENTED` | Reserved encoding ([07-encoding.md](07-encoding.md) § 2), undefined `ctl_id`, reserved system trap code, or `ERET`/`ERET.NEXT` outside a handler |
| `0x7F` | `TRAP_USER` | Explicit user-program `TRAP` into the runtime |

---

## 13. Instruction Encoding Overview

All instructions are fixed-width **32 bits** (except `LI32`, which carries one 32-bit trailing immediate word). Canonical encodings appear in [07-encoding.md](07-encoding.md).

```
 31    26 25                                  0
┌────────┬────────────────────────────────────┐
│ opcode │        format-dependent fields     │
│ (6 bit)│                                    │
└────────┴────────────────────────────────────┘
```

---

## 14. Pseudocode for Key Operations

### 14.1 `(cons x y)` → `ALLOC.CONS`

```asm
    ALLOC.CONS r3, r1, r2      ; r3 = (cons x y), with x in r1 and y in r2
```

### 14.2 `(car x)` → `LD.CAR`

```asm
    LD.CAR r1, r0              ; r1 = (car r0); propagates read-only capability if r0 lacks PERM_W
```

### 14.3 `(+ a b)` where `a`, `b` might not be fixnums

```asm
    ADD.FIX r3, r1, r2         ; fast path: both fixnums, RAW_MASK = 0, no overflow
    ; TRAP_NOT_FIXNUM      -> runtime generic +
    ; TRAP_FIXNUM_OVERFLOW -> runtime bignum promotion
```

The handler computes the result, writes `r3` (clearing `RAW_MASK[3]`), and returns via `ERET.NEXT`.

### 14.4 Generic function call `(foo obj arg1 arg2)`

```asm
    CALL.IC r1                 ; receiver = r1; instruction PC is the call site
```

### 14.5 Write-barriered mutation `(set-car! pair new-val)`

```asm
    ST.WB r1, #0, r2           ; checks PERM_W/PERM_STORE_REF, bounds, shared closure, and card-mark
```

### 14.6 64-bit wrapping arithmetic inside a sandboxed task

```asm
    FIX.UNTAG r7, r1           ; r7 = raw signed 64-bit int, RAW_MASK[7] = 1
    FIX.UNTAG r8, r2           ; r8 = raw signed 64-bit int, RAW_MASK[8] = 1
    ADD       r9, r7, r8       ; wraps modulo 2^64, RAW_MASK[9] = 1 (invisible to GC)
    PUSH.RAW  r9               ; spill onto hardware-bounded untraced raw stack rsp
    ...
    POP.RAW   r9               ; reload with RAW_MASK[9] = 1
    FIX.TAG   r0, r9           ; re-tag into r0 (RAW_MASK[0] = 0), trapping if outside 63-bit range
```
