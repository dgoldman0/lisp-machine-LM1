; SPDX-FileCopyrightText: 2026 Daniel Goldman
; SPDX-License-Identifier: Apache-2.0
;
; LM-1 Bootable Lisp & Sandbox Runtime — Non-Blocking Multi-Class Control Loop,
; Borrowed Tile Work Client (CLASS_TILE = 4), Capability Sandbox (EXEC_CODE),
; Part 9c Sandbox Engine (CLASS_SANDBOX = 2) Raw-64 Primitives, and Service Loop.
;
; Memory map (fits strictly inside 512 KiB, 0x00000..0x80000):
;   [load_base .. image_end)  Runtime code, static tables, Lisp globals (< 96 KiB)
;   0x18000 .. 0x18800        Trap vector table (256 * 8 bytes)
;   0x18800 .. 0x19000        Runtime control state, queue pairs, sandbox/tile ctx
;   0x19000 .. 0x1A000        Supervisor raw stack (4 KiB)
;   0x1A000 .. 0x1F000        Supervisor tagged stack (20 KiB, sp top 0x1EFF8)
;   0x1F000 .. 0x23000        Lisp source input buffer (16 KiB)
;   0x23000 .. 0x27000        Interned symbol string pool (16 KiB)
;   0x27000 .. 0x28000        Symbol pool index (512 * 8 bytes)
;   0x28000 .. 0x2C000        User EXEC_CODE object (header + 16368 B code)
;   0x2C000 .. 0x2E000        User sandbox raw stack (8 KiB)
;   0x2E000 .. 0x34000        User sandbox tagged stack (24 KiB, sp top 0x33FF8)
;   0x34000 .. 0x34400        Staged host args & cancel rings (1 KiB)
;   0x35000 .. 0x37800        Borrowed Tile Work lent result buffer (10 KiB, 64 B aligned)
;   0x38000 .. 0x54000        Task nursery arena (112 KiB, reset per EVAL_LISP)
;   0x54000 .. 0x5C000        User EXEC_CODE nursery (32 KiB, reset per EXEC_CODE)
;   0x5C000 .. 0x70000        Part 9c Sandbox VM stacks, frames, & value arenas (80 KiB)
;   0x70000 .. 0x80000        Part 9c Sandbox guest linear memory (64 KiB)

.equ TRAP_TABLE_BASE,    0x18000
.equ RT_STATE_BASE,      0x18800
.equ CTRL_PAIR,          0x18800
.equ TASK_PAIR,          0x18880
.equ TASK_MEM_ADDR,      0x188D0
.equ TASK_MEM_LEN,       0x188D8
.equ TASK_READY,         0x188E0
.equ SBOX_PAIR,          0x18900
.equ SBOX_MEM_ADDR,      0x18950
.equ SBOX_MEM_LEN,       0x18958
.equ SBOX_READY,         0x18960
.equ TILE_PAIR,          0x18980
.equ TILE_MEM_ADDR,      0x189D0
.equ TILE_MEM_LEN,       0x189D8
.equ TILE_READY,         0x189E0
.equ TILE_NEXT_TAG,      0x189E8
.equ REQ_ENTRY,          0x18A00
.equ REP_ENTRY,          0x18A40
.equ TILE_REQ_ENTRY,     0x18A80
.equ TILE_REP_ENTRY,     0x18AC0
.equ SANDBOX_CTX,        0x18B00
.equ SBOX_SCRATCH,       0x18C00

; Offsets within a queue pair struct (CTRL_PAIR / TASK_PAIR / SBOX_PAIR / TILE_PAIR)
.equ QP_TO_RING,         0
.equ QP_TO_HEAD,         8
.equ QP_FROM_RING,       16
.equ QP_FROM_HEAD,       24
.equ QP_TO_CAP,          32
.equ QP_FROM_CAP,        40
.equ QP_NOTIFY,          48
.equ QP_TO_HEAD_LOC,     56
.equ QP_FROM_TAIL_LOC,   64
.equ QP_FROM_HEAD_CACHE, 72

; Offsets within SANDBOX_CTX
.equ SB_MODE,            0
.equ SB_SP,              8
.equ SB_FP,              16
.equ SB_LR,              24
.equ SB_NP,              32
.equ SB_NL,              40
.equ SB_R16,             48
.equ SB_R17,             56
.equ SB_R18,             64
.equ SB_R19,             72
.equ SB_R20,             80
.equ SB_R21,             88
.equ SB_R22,             96
.equ SB_R23,             104
.equ SB_R24,             112
.equ SB_EVAL_LEN,        120
.equ SB_EVAL_ARGC,       128
.equ SB_EVAL_ARG0,       136
.equ SB_CANCEL_IDX,      144
.equ SB_CANCEL_CNT,      152
.equ SB_SYM_BASE_CNT,    160
.equ SB_SYM_BASE_END,    168
.equ SB_SBOX_CANCEL_IDX, 176
.equ SB_SBOX_CANCEL_CNT, 184

.equ SUP_RSP_BASE,       0x19000
.equ SUP_RSP_LIMIT,      0x1A000
.equ SUP_SP_TOP,         0x1EFF8
.equ SRC_BUF_BASE,       0x1F000
.equ SRC_BUF_MAX,        0x4000
.equ SYM_POOL_BASE,      0x23000
.equ SYM_INDEX_BASE,     0x27000
.equ CODE_OBJ_BASE,      0x28000
.equ CODE_BUF_MAX,       0x3FF0
.equ USER_RSP_BASE,      0x2C000
.equ USER_RSP_LIMIT,     0x2E000
.equ USER_SP_TOP,        0x33FF8
.equ HOST_ARGS_BASE,     0x34000
.equ CANCEL_RING_BASE,   0x34100
.equ SBOX_CANCEL_BASE,   0x34200
.equ CANCEL_RING_SIZE,   16
.equ TILE_RES_BASE,      0x35000
.equ TILE_RES_LEN,       0x2800
.equ TILE_RES_LIMIT,     0x37800
.equ TILE_RES_I32_MAX,   2560
.equ TASK_NURSERY_BASE,  0x38000
.equ TASK_NURSERY_LIMIT, 0x54000
.equ USER_NURSERY_BASE,  0x54000
.equ USER_NURSERY_LIMIT, 0x5C000

; Wire protocol constants
.equ OP_CANCEL,          1
.equ OP_OFFER,           2
.equ OP_LEND,            3
.equ OP_ASK,             4
.equ CLASS_MANAGED,      1
.equ CLASS_SANDBOX,      2
.equ CLASS_TASK,         3
.equ CLASS_TILE,         4
.equ TASK_OP_EVAL_LISP,  0x100
.equ TASK_OP_EXEC_CODE,  0x101
.equ TASK_OP_PING,       0x102
.equ SBOX_OP_RUN,        0x100
.equ TILE_OP_RUN,        0x100
.equ ST_OK,              0
.equ ST_UNSUPPORTED,     1
.equ ST_CANCELLED,       2
.equ ST_FAILED,          3
.equ ST_REFUSED,         4

; ============================================================================
; Entry point at load_base (r1 = boot_arg = CHIPCTRL address)
; ============================================================================
_rt_entry:
    ; Save boot_arg in r16; fallback to CTL_BOOT_ARG if r1 == 0.
    MOV r16, r1
    BR.EQ r16, _rt_load_boot_arg
    BR _rt_have_boot_arg
_rt_load_boot_arg:
    CTL.RD r16, CTL_BOOT_ARG
_rt_have_boot_arg:

    ; Initialize supervisor stacks and nursery pointers.
    LI32 sp, SUP_SP_TOP
    LI fp, 0
    LI32 r9, SUP_RSP_BASE
    CTL.WR r9, CTL_RSP_BASE
    LI32 r9, SUP_RSP_LIMIT
    CTL.WR r9, CTL_RSP_LIMIT
    CTL.WR r9, CTL_RSP
    LI32 np, TASK_NURSERY_BASE
    LI32 nl, TASK_NURSERY_LIMIT

    ; Install hardware object header templates:
    ;   0: HDR_CONS     (sub=1,  size=2, shape=0) = 0x000000000000020F
    ;   1: HDR_CLOSURE  (sub=4,  size=0, shape=1) = 0x0000000001000027
    ;   2: HDR_VECTOR   (sub=2,  size=0, shape=2) = 0x0000000002000017
    ;   4: HDR_CAP_DESC (sub=17, size=4, shape=0) = 0x000000000000048F
    LI r10, 0
    LI32 r9, 0x0000020F
    CTL.WR r9, r10, CTL_TEMPLATE
    LI r10, 1
    LI32 r9, 0x01000027
    CTL.WR r9, r10, CTL_TEMPLATE
    LI r10, 2
    LI32 r9, 0x02000017
    CTL.WR r9, r10, CTL_TEMPLATE
    LI r10, 4
    LI32 r9, 0x0000048F
    CTL.WR r9, r10, CTL_TEMPLATE

    ; Install trap vector table at TRAP_TABLE_BASE:
    ;   entries 0x00..0x7E -> _trap_handler
    ;   entry   0x7F       -> _trap_return_ok
    LI32 r9, TRAP_TABLE_BASE
    LI32 r10, _trap_handler
    LI r11, 0
    LI r12, 0x7F
_rt_init_traps:
    STR r9, r10, 0
    LI r13, 8
    ADD r9, r9, r13
    LI r13, 1
    ADD r11, r11, r13
    EQ r13, r11, r12
    BR.NIL r13, _rt_init_traps
    LI32 r10, _trap_return_ok
    STR r9, r10, 0

    LI32 r9, TRAP_TABLE_BASE
    CTL.WR r9, CTL_TRAP_TABLE

    ; Clear runtime state flags, cancel counters, and tile tag counter.
    LI r10, 0
    LI32 r9, TASK_READY
    STR r9, r10, 0
    LI32 r9, SBOX_READY
    STR r9, r10, 0
    LI32 r9, TILE_READY
    STR r9, r10, 0
    LI32 r9, TILE_NEXT_TAG
    LI r11, 1
    STR r9, r11, 0
    LI32 r9, SANDBOX_CTX
    STR r9, r10, SB_MODE
    STR r9, r10, SB_CANCEL_IDX
    STR r9, r10, SB_CANCEL_CNT
    STR r9, r10, SB_SBOX_CANCEL_IDX
    STR r9, r10, SB_SBOX_CANCEL_CNT

    ; Populate pre-interned keyword/builtin symbol table in SYM_POOL_BASE.
    CALL.DIRECT _rt_populate_symbols

    ; Validate boot_arg != 0 and CHIPCTRL header at r16.
    BR.EQ r16, _rt_halt
    LDR r9, r16, 0
    ; Build MAGIC = "CHIPCTRL" = 0x4C52544350494843
    LI32 r10, 0x4C525443
    LI r11, 32
    SHL r10, r10, r11
    LI32 r11, 0x50494843
    OR r10, r10, r11
    EQ r11, r9, r10
    BR.NIL r11, _rt_halt

    ; Check VERSION[31:0] == 1
    LDR r9, r16, 8
    LI32 r10, 0xFFFFFFFF
    AND r9, r9, r10
    LI r10, 1
    EQ r11, r9, r10
    BR.NIL r11, _rt_halt

    ; Parse control queue pair at r16 + 0x10 into CTRL_PAIR.
    LI r10, 16
    ADD r1, r16, r10
    LI32 r2, CTRL_PAIR
    CALL.DIRECT _rt_read_pair

    ; ========================================================================
    ; Non-blocking multi-class startup: enqueue all control requests right away
    ; (control queue capacity >= 8, so 3..4 requests fit with zero blocking),
    ; ring CTRL_PAIR.NOTIFY once, then enter the main service loop!
    ; ========================================================================

    ; 1. If CTL_LINK_STATUS bit 4 (runtime=1 stand-in available):
    ;    OP_OFFER (2) for CLASS_MANAGED = 1, ver = 1, TAG = 1, ARG1 = 8, OUT_LEN = 0x10000
    CTL.RD r9, CTL_LINK_STATUS
    LI r10, 4
    SHR r9, r9, r10
    LI r10, 1
    AND r9, r9, r10
    BR.EQ r9, _rt_boot_offer_sbox

    LI32 r9, REP_ENTRY
    LI r10, OP_OFFER
    STR r9, r10, 0
    LI r10, 1
    STR r9, r10, 8            ; TAG = 1
    LI r10, 0
    STR r9, r10, 16           ; IN_ADDR = 0
    STR r9, r10, 24           ; IN_LEN = 0
    STR r9, r10, 32           ; OUT_ADDR = 0
    LI32 r10, 0x10000
    STR r9, r10, 40           ; OUT_LEN = 64 KiB heap block
    LI r10, 1
    LI r11, 32
    SHL r10, r10, r11
    LI r11, CLASS_MANAGED
    OR r10, r10, r11
    STR r9, r10, 48           ; ARG0 = (1 << 32) | 1
    LI r10, 8
    STR r9, r10, 56           ; ARG1 = 8
    LI32 r1, CTRL_PAIR
    LI32 r2, REP_ENTRY
    CALL.DIRECT _rt_queue_enqueue

_rt_boot_offer_sbox:
    ; 2. OP_OFFER (2) for CLASS_SANDBOX = 2, ver = 1, TAG = 2, ARG1 = 8, OUT_LEN = 65536
    LI32 r9, REP_ENTRY
    LI r10, OP_OFFER
    STR r9, r10, 0
    LI r10, 2
    STR r9, r10, 8            ; TAG = 2
    LI r10, 0
    STR r9, r10, 16
    STR r9, r10, 24
    STR r9, r10, 32
    LI32 r10, 65536
    STR r9, r10, 40           ; OUT_LEN = 65536
    LI r10, 1
    LI r11, 32
    SHL r10, r10, r11
    LI r11, CLASS_SANDBOX
    OR r10, r10, r11
    STR r9, r10, 48           ; ARG0 = (1 << 32) | 2
    LI r10, 8
    STR r9, r10, 56           ; ARG1 = 8
    LI32 r1, CTRL_PAIR
    LI32 r2, REP_ENTRY
    CALL.DIRECT _rt_queue_enqueue

    ; 3. OP_OFFER (2) for CLASS_TASK = 3, ver = 1, TAG = 3, ARG1 = 8, OUT_LEN = 16384
    LI32 r9, REP_ENTRY
    LI r10, OP_OFFER
    STR r9, r10, 0
    LI r10, 3
    STR r9, r10, 8            ; TAG = 3
    LI r10, 0
    STR r9, r10, 16
    STR r9, r10, 24
    STR r9, r10, 32
    LI32 r10, 16384
    STR r9, r10, 40           ; OUT_LEN = 16384
    LI r10, 1
    LI r11, 32
    SHL r10, r10, r11
    LI r11, CLASS_TASK
    OR r10, r10, r11
    STR r9, r10, 48           ; ARG0 = (1 << 32) | 3
    LI r10, 8
    STR r9, r10, 56           ; ARG1 = 8
    LI32 r1, CTRL_PAIR
    LI32 r2, REP_ENTRY
    CALL.DIRECT _rt_queue_enqueue

    ; 4. OP_ASK (4) for CLASS_TILE = 4, ver = 1, TAG = 4, ARG1 = 8, OUT_LEN = 16384
    LI32 r9, REP_ENTRY
    LI r10, OP_ASK
    STR r9, r10, 0
    LI r10, 4
    STR r9, r10, 8            ; TAG = 4
    LI r10, 0
    STR r9, r10, 16
    STR r9, r10, 24
    STR r9, r10, 32
    LI32 r10, 16384
    STR r9, r10, 40           ; OUT_LEN = 16384
    LI r10, 1
    LI r11, 32
    SHL r10, r10, r11
    LI r11, CLASS_TILE
    OR r10, r10, r11
    STR r9, r10, 48           ; ARG0 = (1 << 32) | 4
    LI r10, 8
    STR r9, r10, 56           ; ARG1 = 8
    LI32 r1, CTRL_PAIR
    LI32 r2, REP_ENTRY
    CALL.DIRECT _rt_queue_enqueue

    ; Ring MegaPad CTRL_PAIR.NOTIFY core ONCE via SEND to Q1.
    LI32 r1, CTRL_PAIR
    CALL.DIRECT _rt_ring_pair

; ============================================================================
; Main service loop
; ============================================================================
_rt_service_loop:
    ; Check stop_req (CTL_LINK_STATUS bit 1).
    CTL.RD r9, CTL_LINK_STATUS
    LI r10, 2
    AND r9, r9, r10
    BR.EQ r9, _rt_svc_poll_ctrl
    BR _rt_wait_doorbell

_rt_svc_poll_ctrl:
    ; 1. Drain all CTRL_PAIR.TO_RING replies (TAG 1..5 in any order).
    CALL.DIRECT _rt_drain_ctrl

    ; 2. If TASK_READY == 1, try to take and serve one TASK_PAIR entry.
    LI32 r9, TASK_READY
    LDR r9, r9, 0
    BR.EQ r9, _rt_svc_poll_sbox
    LI32 r1, TASK_PAIR
    LI32 r2, REQ_ENTRY
    CALL.DIRECT _rt_queue_try_take
    BR.EQ r1, _rt_svc_poll_sbox
    CALL.DIRECT _rt_handle_task_entry
    BR _rt_service_loop

_rt_svc_poll_sbox:
    ; 3. If SBOX_READY == 1, try to take and serve one SBOX_PAIR entry.
    LI32 r9, SBOX_READY
    LDR r9, r9, 0
    BR.EQ r9, _rt_drain_q0
    LI32 r1, SBOX_PAIR
    LI32 r2, REQ_ENTRY
    CALL.DIRECT _rt_queue_try_take
    BR.EQ r1, _rt_drain_q0
    CALL.DIRECT _rt_handle_sbox_entry
    BR _rt_service_loop

_rt_drain_q0:
    ; Drain any already-queued doorbells from Q0, then re-check ALL queues
    ; once before blocking in RECV (eliminates missed/spurious wakeups).
    LI r9, 0                  ; queue descriptor tag_fixnum(0) = 0
_rt_drain_q0_loop:
    TRY.RECV r10, r11, r9
    BR.T r11, _rt_drain_q0_loop

    ; Re-check CTRL_PAIR.
    CALL.DIRECT _rt_drain_ctrl
    BR.EQ r1, _rt_recheck_task
    BR _rt_service_loop

_rt_recheck_task:
    LI32 r9, TASK_READY
    LDR r9, r9, 0
    BR.EQ r9, _rt_recheck_sbox
    LI32 r1, TASK_PAIR
    LI32 r2, REQ_ENTRY
    CALL.DIRECT _rt_queue_try_take
    BR.EQ r1, _rt_recheck_sbox
    CALL.DIRECT _rt_handle_task_entry
    BR _rt_service_loop

_rt_recheck_sbox:
    LI32 r9, SBOX_READY
    LDR r9, r9, 0
    BR.EQ r9, _rt_wait_doorbell
    LI32 r1, SBOX_PAIR
    LI32 r2, REQ_ENTRY
    CALL.DIRECT _rt_queue_try_take
    BR.EQ r1, _rt_wait_doorbell
    CALL.DIRECT _rt_handle_sbox_entry
    BR _rt_service_loop

_rt_wait_doorbell:
    LI r9, 0                  ; Q0 descriptor = tag_fixnum(0) = 0
    RECV r10, r9              ; blocks cleanly until MegaPad rings
    BR _rt_service_loop

_rt_halt:
    HALT

; ============================================================================
; Asynchronous CTRL_PAIR.TO_RING drainer -> returns r1 = count of entries handled
; Handles replies TAG 1..5 in any arrival order; replies UNSUPPORTED to stray
; non-CANCEL requests.
; ============================================================================
_rt_drain_ctrl:
    PUSH r16
    PUSH r17
    LI r16, 0                 ; handled count
_rt_dc_loop:
    LI32 r1, CTRL_PAIR
    LI32 r2, REQ_ENTRY
    CALL.DIRECT _rt_queue_try_take
    BR.EQ r1, _rt_dc_done
    LI r9, 1
    ADD r16, r16, r9

    LI32 r9, REQ_ENTRY
    LDR r10, r9, 0            ; HEADER
    ; Check REPLY bit (bit 16)
    LI r11, 16
    SHR r11, r10, r11
    LI r12, 1
    AND r11, r11, r12
    BR.EQ r11, _rt_dc_non_reply

    ; It's a reply: extract status = HEADER >> 32, tag = [8], in_addr = [16].
    LI r11, 32
    SHR r11, r10, r11         ; status
    BR.EQ r11, _rt_dc_reply_ok
    ; REFUSED / UNSUPPORTED / FAILED -> leave *_READY = 0 cleanly!
    BR _rt_dc_loop

_rt_dc_reply_ok:
    LDR r12, r9, 8            ; TAG
    LDR r17, r9, 16           ; IN_ADDR (grant record addr)

    ; TAG == 1 (Managed Data)
    LI r13, 1
    EQ r14, r12, r13
    BR.T r14, _rt_dc_tag1

    ; TAG == 2 (Sandbox)
    LI r13, 2
    EQ r14, r12, r13
    BR.T r14, _rt_dc_tag2

    ; TAG == 3 (Tasks)
    LI r13, 3
    EQ r14, r12, r13
    BR.T r14, _rt_dc_tag3

    ; TAG == 4 (Tile Work OP_ASK)
    LI r13, 4
    EQ r14, r12, r13
    BR.T r14, _rt_dc_tag4

    ; TAG == 5 (Tile Work OP_LEND confirmation)
    LI r13, 5
    EQ r14, r12, r13
    BR.T r14, _rt_dc_tag5
    BR _rt_dc_loop

_rt_dc_tag1:
    CTL.WR r17, CTL_MANAGED_GRANT
    BR _rt_dc_loop

_rt_dc_tag2:
    MOV r1, r17
    LI32 r2, SBOX_PAIR
    CALL.DIRECT _rt_read_pair
    LDR r9, r17, 48
    LI32 r10, SBOX_MEM_ADDR
    STR r10, r9, 0
    LDR r9, r17, 56
    LI32 r10, SBOX_MEM_LEN
    STR r10, r9, 0
    LI r9, 1
    LI32 r10, SBOX_READY
    STR r10, r9, 0
    BR _rt_dc_loop

_rt_dc_tag3:
    MOV r1, r17
    LI32 r2, TASK_PAIR
    CALL.DIRECT _rt_read_pair
    LDR r9, r17, 48
    LI32 r10, TASK_MEM_ADDR
    STR r10, r9, 0
    LDR r9, r17, 56
    LI32 r10, TASK_MEM_LEN
    STR r10, r9, 0
    LI r9, 1
    LI32 r10, TASK_READY
    STR r10, r9, 0
    BR _rt_dc_loop

_rt_dc_tag4:
    ; Parse TILE_PAIR + TILE_MEM_ADDR/TILE_MEM_LEN from grant record at r17.
    MOV r1, r17
    LI32 r2, TILE_PAIR
    CALL.DIRECT _rt_read_pair
    LDR r9, r17, 48
    LI32 r10, TILE_MEM_ADDR
    STR r10, r9, 0
    LDR r9, r17, 56
    LI32 r10, TILE_MEM_LEN
    STR r10, r9, 0

    ; Program LM-1 hardware lend range slot 0 for [TILE_RES_BASE, TILE_RES_BASE + TILE_RES_LEN).
    LI r10, 0
    LI32 r9, TILE_RES_BASE
    CTL.WR r9, r10, CTL_LEND_BASE
    LI32 r9, TILE_RES_LIMIT
    CTL.WR r9, r10, CTL_LEND_LIMIT
    LI r9, 1
    CTL.WR r9, r10, CTL_LEND_COMMIT

    ; Send OP_LEND (3) on CTRL_PAIR.FROM_RING:
    ;   TAG = 5, IN_ADDR = TILE_RES_BASE, IN_LEN = TILE_RES_LEN, ARG0 = (4 << 32) | 2
    LI32 r9, REP_ENTRY
    LI r10, OP_LEND
    STR r9, r10, 0
    LI r10, 5
    STR r9, r10, 8            ; TAG = 5
    LI32 r10, TILE_RES_BASE
    STR r9, r10, 16           ; IN_ADDR
    LI32 r10, TILE_RES_LEN
    STR r9, r10, 24           ; IN_LEN
    LI r10, 0
    STR r9, r10, 32           ; OUT_ADDR = 0
    STR r9, r10, 40           ; OUT_LEN = 0
    LI r10, CLASS_TILE
    LI r11, 32
    SHL r10, r10, r11
    LI r11, 2                 ; write right (2)
    OR r10, r10, r11
    STR r9, r10, 48           ; ARG0 = (4 << 32) | 2
    LI r10, 0
    STR r9, r10, 56           ; ARG1 = 0
    LI32 r1, CTRL_PAIR
    LI32 r2, REP_ENTRY
    CALL.DIRECT _rt_queue_send
    BR _rt_dc_loop

_rt_dc_tag5:
    LI r9, 1
    LI32 r10, TILE_READY
    STR r10, r9, 0
    BR _rt_dc_loop

_rt_dc_non_reply:
    LI32 r11, 0xFFFF
    AND r10, r10, r11
    LI r11, OP_CANCEL
    EQ r11, r10, r11
    BR.T r11, _rt_dc_loop
    LI32 r1, CTRL_PAIR
    LI r2, ST_UNSUPPORTED
    LI r3, 0
    LI r4, 0
    CALL.DIRECT _rt_send_reply
    BR _rt_dc_loop

_rt_dc_done:
    MOV r1, r16
    POP r17
    POP r16
    RET

; ============================================================================
; Handle one sandbox work queue entry (in REQ_ENTRY on SBOX_PAIR)
; ============================================================================
_rt_handle_sbox_entry:
    LI32 r9, REQ_ENTRY
    LDR r10, r9, 0            ; HEADER
    ; Ignore replies (bit 16 set)
    LI r11, 16
    SHR r11, r10, r11
    LI r12, 1
    AND r11, r11, r12
    BR.EQ r11, _rt_sbox_is_req
    RET

_rt_sbox_is_req:
    LI32 r11, 0xFFFF
    AND r10, r10, r11         ; op = HEADER & 0xFFFF

    ; Check OP_CANCEL (1): record tag in SBOX cancel ring.
    LI r11, OP_CANCEL
    EQ r12, r10, r11
    BR.T r12, _rt_do_sbox_cancel

    ; Check whether REQ_ENTRY.TAG was previously cancelled.
    LDR r1, r9, 8             ; TAG
    PUSH r10
    CALL.DIRECT _rt_check_sbox_cancelled
    POP r10
    BR.EQ r1, _rt_sbox_not_cancelled
    LI32 r1, SBOX_PAIR
    LI r2, ST_CANCELLED
    LI r3, 0
    LI r4, 0
    CALL.DIRECT _rt_send_reply
    RET

_rt_sbox_not_cancelled:
    LI r11, SBOX_OP_RUN
    EQ r12, r10, r11
    BR.T r12, _rt_do_sbox_run

    ; Unknown op -> UNSUPPORTED (1)
    LI32 r1, SBOX_PAIR
    LI r2, ST_UNSUPPORTED
    LI r3, 0
    LI r4, 0
    CALL.DIRECT _rt_send_reply
    RET

_rt_do_sbox_cancel:
    LI32 r9, REQ_ENTRY
    LDR r10, r9, 8
    LI32 r11, SANDBOX_CTX
    LDR r12, r11, SB_SBOX_CANCEL_IDX
    LI r13, 3
    SHL r13, r12, r13
    LI32 r14, SBOX_CANCEL_BASE
    ADD r14, r14, r13
    STR r14, r10, 0
    LI r13, 1
    ADD r12, r12, r13
    LI r13, 15
    AND r12, r12, r13
    STR r11, r12, SB_SBOX_CANCEL_IDX
    LDR r12, r11, SB_SBOX_CANCEL_CNT
    LI r13, CANCEL_RING_SIZE
    EQ r14, r12, r13
    BR.T r14, _rt_sbox_cancel_done
    LI r13, 1
    ADD r12, r12, r13
    STR r11, r12, SB_SBOX_CANCEL_CNT
_rt_sbox_cancel_done:
    RET

_rt_check_sbox_cancelled:
    LI32 r11, SANDBOX_CTX
    LDR r12, r11, SB_SBOX_CANCEL_CNT
    BR.EQ r12, _rt_schk_not_found
    LI r13, 0
    LI32 r14, SBOX_CANCEL_BASE
_rt_schk_loop:
    LDR r9, r14, 0
    EQ r10, r9, r1
    BR.T r10, _rt_schk_found
    LI r9, 8
    ADD r14, r14, r9
    LI r9, 1
    ADD r13, r13, r9
    EQ r10, r13, r12
    BR.NIL r10, _rt_schk_loop
_rt_schk_not_found:
    LI r1, 0
    RET
_rt_schk_found:
    LI r9, 0
    STR r14, r9, 0
    LI r1, 1
    RET

; ============================================================================
; SBOX_OP_RUN (0x100): Part 9c Sandbox Engine dispatch into sandbox.lisp
; ============================================================================
_rt_do_sbox_run:
    ; Save supervisor context and arm SANDBOX_MODE = 3 (SBOX_OP_RUN fault recovery).
    LI32 r9, SANDBOX_CTX
    STR r9, sp, SB_SP
    STR r9, fp, SB_FP
    STR r9, lr, SB_LR
    STR r9, np, SB_NP
    STR r9, nl, SB_NL
    STR r9, r16, SB_R16
    STR r9, r17, SB_R17
    STR r9, r18, SB_R18
    STR r9, r19, SB_R19
    STR r9, r20, SB_R20
    STR r9, r21, SB_R21
    STR r9, r22, SB_R22
    STR r9, r23, SB_R23
    STR r9, r24, SB_R24
    LI r10, 3
    STR r9, r10, SB_MODE

    ; Call compiled sandbox engine:
    ;   sbx-run-request(tag_fixnum(in_addr), tag_fixnum(in_len),
    ;                   tag_fixnum(out_addr), tag_fixnum(out_len))
    ; Returns r1 = tag_fixnum(total_bytes) if >= 0 (written SBXRES01 at out_addr),
    ;         or negative fixnum (queue failure status).
    LI32 r9, REQ_ENTRY
    LDR r1, r9, 16            ; IN_ADDR
    FIX.TAG r1, r1
    LDR r2, r9, 24            ; IN_LEN
    FIX.TAG r2, r2
    LDR r3, r9, 32            ; OUT_ADDR
    FIX.TAG r3, r3
    LDR r4, r9, 40            ; OUT_LEN
    FIX.TAG r4, r4
    CALL.DIRECT _fn_sbx_run_request

    ; Disarm fault recovery.
    LI32 r9, SANDBOX_CTX
    LI r10, 0
    STR r9, r10, SB_MODE

    FIX.UNTAG r10, r1         ; total_bytes or < 0 on bad envelope
    LI r11, 63
    SHR r11, r10, r11
    BR.EQ r11, _rt_sbox_reply_ok
    ; Negative return -> ST_FAILED
    LI32 r1, SBOX_PAIR
    LI r2, ST_FAILED
    LI r3, 0
    LI r4, 0
    CALL.DIRECT _rt_send_reply
    RET

_rt_sbox_reply_ok:
    ; Build reply on SBOX_PAIR with OUT_ADDR = req.OUT_ADDR, OUT_LEN = total_bytes,
    ; ARG0 = total_bytes, ARG1 = result_class (read from [out_addr + 16]).
    LI32 r9, REQ_ENTRY
    LDR r11, r9, 0            ; req HEADER
    LI32 r12, 0xFFFF
    AND r11, r11, r12         ; op
    LI32 r12, 0x10000         ; REPLY bit (status = ST_OK = 0)
    OR r11, r11, r12
    LI32 r12, REP_ENTRY
    STR r12, r11, 0           ; HEADER
    LDR r11, r9, 8            ; req TAG
    STR r12, r11, 8           ; TAG
    LI r11, 0
    STR r12, r11, 16          ; IN_ADDR = 0
    STR r12, r11, 24          ; IN_LEN = 0
    LDR r13, r9, 32           ; req OUT_ADDR
    STR r12, r13, 32          ; OUT_ADDR
    STR r12, r10, 40          ; OUT_LEN = total_bytes
    STR r12, r10, 48          ; ARG0 = total_bytes
    LDR r14, r13, 16          ; result CLASS from SBXRES01+0x10
    STR r12, r14, 56          ; ARG1 = result CLASS
    LI32 r1, SBOX_PAIR
    MOV r2, r12
    TAILCALL.DIRECT _rt_queue_send

_sbox_run_fault:
    LI32 r1, SBOX_PAIR
    LI r2, ST_FAILED
    LI r3, 4                  ; trap
    LI r4, 0
    CALL.DIRECT _rt_send_reply
    RET

; ============================================================================
; Handle one task work queue entry (in REQ_ENTRY on TASK_PAIR)
; ============================================================================
_rt_handle_task_entry:
    LI32 r9, REQ_ENTRY
    LDR r10, r9, 0            ; HEADER
    ; Ignore replies (bit 16 set)
    LI r11, 16
    SHR r11, r10, r11
    LI r12, 1
    AND r11, r11, r12
    BR.EQ r11, _rt_task_is_req
    RET

_rt_task_is_req:
    LI32 r11, 0xFFFF
    AND r10, r10, r11         ; op = HEADER & 0xFFFF

    ; Check OP_CANCEL (1): record tag in cancel ring, no reply of its own.
    LI r11, OP_CANCEL
    EQ r12, r10, r11
    BR.T r12, _rt_do_cancel

    ; Check whether REQ_ENTRY.TAG was previously cancelled.
    LDR r1, r9, 8             ; TAG
    PUSH r10
    CALL.DIRECT _rt_check_cancelled
    POP r10
    BR.EQ r1, _rt_not_cancelled
    LI32 r1, TASK_PAIR
    LI r2, ST_CANCELLED
    LI r3, 0
    LI r4, 0
    CALL.DIRECT _rt_send_reply
    RET

_rt_not_cancelled:
    ; Dispatch on op:
    LI r11, TASK_OP_PING
    EQ r12, r10, r11
    BR.T r12, _rt_do_ping

    LI r11, TASK_OP_EVAL_LISP
    EQ r12, r10, r11
    BR.T r12, _rt_do_eval_lisp

    LI r11, TASK_OP_EXEC_CODE
    EQ r12, r10, r11
    BR.T r12, _rt_do_exec_code

    ; Unknown op -> UNSUPPORTED (1)
    LI32 r1, TASK_PAIR
    LI r2, ST_UNSUPPORTED
    LI r3, 0
    LI r4, 0
    CALL.DIRECT _rt_send_reply
    RET

_rt_do_cancel:
    LI32 r9, REQ_ENTRY
    LDR r10, r9, 8            ; cancelled tag
    LI32 r11, SANDBOX_CTX
    LDR r12, r11, SB_CANCEL_IDX
    LI r13, 3
    SHL r13, r12, r13         ; idx * 8
    LI32 r14, CANCEL_RING_BASE
    ADD r14, r14, r13
    STR r14, r10, 0
    LI r13, 1
    ADD r12, r12, r13
    LI r13, 15                ; mod 16
    AND r12, r12, r13
    STR r11, r12, SB_CANCEL_IDX
    LDR r12, r11, SB_CANCEL_CNT
    LI r13, CANCEL_RING_SIZE
    EQ r14, r12, r13
    BR.T r14, _rt_cancel_done
    LI r13, 1
    ADD r12, r12, r13
    STR r11, r12, SB_CANCEL_CNT
_rt_cancel_done:
    RET

; Check if tag in r1 is in CANCEL_RING_BASE; returns r1 = 1 (and clears slot) or 0.
_rt_check_cancelled:
    LI32 r11, SANDBOX_CTX
    LDR r12, r11, SB_CANCEL_CNT
    BR.EQ r12, _rt_chk_not_found
    LI r13, 0
    LI32 r14, CANCEL_RING_BASE
_rt_chk_loop:
    LDR r9, r14, 0
    EQ r10, r9, r1
    BR.T r10, _rt_chk_found
    LI r9, 8
    ADD r14, r14, r9
    LI r9, 1
    ADD r13, r13, r9
    EQ r10, r13, r12
    BR.NIL r10, _rt_chk_loop
_rt_chk_not_found:
    LI r1, 0
    RET
_rt_chk_found:
    LI r9, 0
    STR r14, r9, 0
    LI r1, 1
    RET

; ============================================================================
; TASK_OP_PING (0x102): reply OK, ARG0 = req.ARG0, ARG1 = 0x4C4D3100
; ============================================================================
_rt_do_ping:
    LI32 r9, REQ_ENTRY
    LDR r3, r9, 48            ; req.ARG0
    LI32 r4, 0x4C4D3100       ; "LM1\0"
    LI32 r1, TASK_PAIR
    LI r2, ST_OK
    CALL.DIRECT _rt_send_reply
    RET

; ============================================================================
; TASK_OP_EVAL_LISP (0x100): copy source, stage OUT_ADDR args, run on-chip
; Lisp reader + evaluator with trap/OOM protection and nursery reset.
; ============================================================================
_rt_do_eval_lisp:
    LI32 r9, REQ_ENTRY
    LDR r10, r9, 16           ; r10 = IN_ADDR
    LDR r11, r9, 24           ; r11 = IN_LEN
    LDR r12, r9, 32           ; r12 = OUT_ADDR
    LDR r13, r9, 48           ; r13 = ARG0
    LDR r14, r9, 56           ; r14 = ARG1 (argc)

    ; Validate IN_LEN <= SRC_BUF_MAX (0x4000).
    LI32 r15, SRC_BUF_MAX
    EQ r2, r11, r15
    BR.T r2, _rt_eval_len_ok
    LI r2, 14
    SHR r2, r11, r2
    BR.EQ r2, _rt_eval_len_ok
    ; Source exceeds buffer -> FAILED (5 = OOM)
    LI32 r1, TASK_PAIR
    LI r2, ST_FAILED
    LI r3, 5
    LI r4, 0
    CALL.DIRECT _rt_send_reply
    RET

_rt_eval_len_ok:
    ; Validate argc (ARG1) <= 8.
    LI r2, 3
    SHR r2, r14, r2
    LI r3, 8
    EQ r4, r14, r3
    BR.T r4, _rt_eval_argc_ok
    BR.EQ r2, _rt_eval_argc_ok
    ; Bad arity -> FAILED (3)
    LI32 r1, TASK_PAIR
    LI r2, ST_FAILED
    LI r3, 3
    LI r4, 0
    CALL.DIRECT _rt_send_reply
    RET

_rt_eval_argc_ok:
    ; Save eval request metadata into SANDBOX_CTX.
    LI32 r15, SANDBOX_CTX
    STR r15, r11, SB_EVAL_LEN
    STR r15, r14, SB_EVAL_ARGC
    STR r15, r13, SB_EVAL_ARG0

    ; Copy IN_LEN bytes from IN_ADDR (r10) across host link to SRC_BUF_BASE.
    BR.EQ r11, _rt_eval_copy_done
    LI32 r2, SRC_BUF_BASE
    LI r3, 0
_rt_eval_copy_loop:
    ADD r4, r10, r3
    LDB r5, r4, 0
    ADD r6, r2, r3
    STB r6, r5, 0
    LI r4, 1
    ADD r3, r3, r4
    EQ r4, r3, r11
    BR.NIL r4, _rt_eval_copy_loop
_rt_eval_copy_done:

    ; If argc >= 2, copy argc tagged 64-bit words from OUT_ADDR (r12) into HOST_ARGS_BASE.
    LI r2, 2
    SUB r3, r14, r2
    LI r4, 63
    SHR r3, r3, r4            ; 1 if argc < 2 else 0
    BR.EQ r3, _rt_eval_stage_args
    BR _rt_eval_args_done
_rt_eval_stage_args:
    LI32 r2, HOST_ARGS_BASE
    LI r3, 0
_rt_eval_stage_loop:
    LI r4, 3
    SHL r5, r3, r4            ; i * 8
    ADD r6, r12, r5
    LDR r7, r6, 0             ; read tagged arg word across host link
    ADD r6, r2, r5
    STR r6, r7, 0
    LI r4, 1
    ADD r3, r3, r4
    EQ r4, r3, r14
    BR.NIL r4, _rt_eval_stage_loop
_rt_eval_args_done:

    ; Save supervisor context and arm SANDBOX_MODE = 2 (EVAL_LISP fault recovery).
    LI32 r9, SANDBOX_CTX
    STR r9, sp, SB_SP
    STR r9, fp, SB_FP
    STR r9, lr, SB_LR
    STR r9, np, SB_NP
    STR r9, nl, SB_NL
    STR r9, r16, SB_R16
    STR r9, r17, SB_R17
    STR r9, r18, SB_R18
    STR r9, r19, SB_R19
    STR r9, r20, SB_R20
    STR r9, r21, SB_R21
    STR r9, r22, SB_R22
    STR r9, r23, SB_R23
    STR r9, r24, SB_R24
    LI r10, 2
    STR r9, r10, SB_MODE

    ; Reset task nursery arena cleanly for this request.
    LI32 np, TASK_NURSERY_BASE
    LI32 nl, TASK_NURSERY_LIMIT

    ; Call compiled Lisp evaluator:
    ;   rt-eval-request(tag_fixnum(src_len), arg0, tag_fixnum(argc)) -> r1 = result
    LDR r1, r9, SB_EVAL_LEN
    FIX.TAG r1, r1
    LDR r2, r9, SB_EVAL_ARG0
    LDR r3, r9, SB_EVAL_ARGC
    FIX.TAG r3, r3
    CALL.DIRECT _fn_rt_eval_request

    ; Disarm fault recovery and restore supervisor nursery bounds.
    LI32 r9, SANDBOX_CTX
    LI r10, 0
    STR r9, r10, SB_MODE
    LI32 np, TASK_NURSERY_BASE
    LI32 nl, TASK_NURSERY_LIMIT

    ; Check _var_rt_error (tagged fixnum 0 = OK, 1..5 = error code).
    LI32 r10, _var_rt_error
    LDR r10, r10, 0
    BR.EQ r10, _rt_eval_ok
    FIX.UNTAG r3, r10
    LI32 r1, TASK_PAIR
    LI r2, ST_FAILED
    LI r4, 0
    CALL.DIRECT _rt_send_reply
    RET

_rt_eval_ok:
    MOV r3, r1                ; tagged result in ARG0
    LI32 r1, TASK_PAIR
    LI r2, ST_OK
    LI r4, 0
    CALL.DIRECT _rt_send_reply
    RET

_eval_lisp_fault:
    ; Entered from _trap_handler with supervisor context already restored;
    ; r1 = error code (4 = trap, 5 = OOM).
    MOV r3, r1
    LI32 r1, TASK_PAIR
    LI r2, ST_FAILED
    LI r4, 0
    CALL.DIRECT _rt_send_reply
    RET

; ============================================================================
; TASK_OP_EXEC_CODE (0x101): capability-sandboxed User-mode code execution
; ============================================================================
_rt_do_exec_code:
    LI32 r9, REQ_ENTRY
    LDR r10, r9, 16           ; IN_ADDR
    LDR r11, r9, 24           ; IN_LEN

    ; Validate IN_LEN > 0, IN_LEN % 4 == 0, IN_LEN <= CODE_BUF_MAX (0x3FF0).
    BR.EQ r11, _rt_exec_bad_len
    LI r12, 3
    AND r12, r11, r12
    BR.EQ r12, _rt_exec_align_ok
    BR _rt_exec_bad_len
_rt_exec_align_ok:
    LI r12, 14
    SHR r12, r11, r12
    BR.EQ r12, _rt_exec_range_chk
    BR _rt_exec_bad_len
_rt_exec_range_chk:
    LI32 r12, CODE_BUF_MAX
    SUB r12, r12, r11
    LI r13, 63
    SHR r12, r12, r13         ; 1 if CODE_BUF_MAX < IN_LEN else 0
    BR.EQ r12, _rt_exec_len_ok
_rt_exec_bad_len:
    LI32 r1, TASK_PAIR
    LI r2, ST_FAILED
    LI r3, 3                  ; invalid length
    LI r4, 0
    CALL.DIRECT _rt_send_reply
    RET

_rt_exec_len_ok:
    ; Write HDR_BYTEVEC header at CODE_OBJ_BASE (sub=3, size=2046, shape=0).
    LI32 r12, CODE_OBJ_BASE
    LI32 r13, 0x0007FE1F
    STR r12, r13, 0

    ; Copy IN_LEN bytes from IN_ADDR (r10) to CODE_OBJ_BASE + 8.
    LI r13, 8
    ADD r12, r12, r13
    LI r13, 0
_rt_exec_copy_loop:
    ADD r14, r10, r13
    LDB r15, r14, 0
    ADD r14, r12, r13
    STB r14, r15, 0
    LI r14, 1
    ADD r13, r13, r14
    EQ r14, r13, r11
    BR.NIL r14, _rt_exec_copy_loop

    ; Flush I-cache so patched code in CODE_OBJ_BASE is fetched fresh on RTL.
    CTL.WR r0, CTL_ICACHE_FLUSH

    ; Save supervisor context into SANDBOX_CTX and arm SANDBOX_MODE = 1.
    LI32 r9, SANDBOX_CTX
    STR r9, sp, SB_SP
    STR r9, fp, SB_FP
    STR r9, lr, SB_LR
    STR r9, np, SB_NP
    STR r9, nl, SB_NL
    STR r9, r16, SB_R16
    STR r9, r17, SB_R17
    STR r9, r18, SB_R18
    STR r9, r19, SB_R19
    STR r9, r20, SB_R20
    STR r9, r21, SB_R21
    STR r9, r22, SB_R22
    STR r9, r23, SB_R23
    STR r9, r24, SB_R24
    LI r10, 1
    STR r9, r10, SB_MODE

    ; Switch nursery to dedicated user sandbox nursery and build MKCAP.
    LI32 np, USER_NURSERY_BASE
    LI32 nl, USER_NURSERY_LIMIT

    ; MKCAP r10, target_ref=(CODE_OBJ_BASE | 1), bounds=((IN_LEN << 32) | 8),
    ;       perms=(PERM_R | PERM_X)
    LI32 r12, CODE_OBJ_BASE
    LI r13, 1
    OR r12, r12, r13          ; target_ref (TAG_REF)
    LI r13, 32
    SHL r13, r11, r13         ; IN_LEN << 32
    LI r14, 8
    OR r13, r13, r14          ; base = 8 (past header word)
    LI r14, PERM_R | PERM_X   ; 0x05
    MKCAP r10, r12, r13, r14

    ; Configure isolated user stacks.
    LI32 r12, USER_RSP_BASE
    CTL.WR r12, CTL_RSP_BASE
    LI32 r12, USER_RSP_LIMIT
    CTL.WR r12, CTL_RSP_LIMIT
    CTL.WR r12, CTL_RSP
    LI32 sp, USER_SP_TOP
    LI fp, 0

    ; Load arguments r1 = req.ARG0, r2 = req.ARG1; clear other regs so no
    ; supervisor pointers leak into User mode.
    LI32 r9, REQ_ENTRY
    LDR r1, r9, 48
    LDR r2, r9, 56
    LI r0, 0
    LI r3, 0
    LI r4, 0
    LI r5, 0
    LI r6, 0
    LI r7, 0
    LI r8, 0
    LI r9, 0
    LI r12, 0
    LI r13, 0
    LI r14, 0
    LI r15, 0
    LI r16, 0
    LI r17, 0
    LI r18, 0
    LI r19, 0
    LI r20, 0
    LI r21, 0
    LI r22, 0
    LI r23, 0
    LI r24, 0

    ; Clear RAW_MASK so tagged arguments in r1/r2 and capability in r10 are usable.
    LI r11, 0
    CTL.WR r11, CTL_RAW_MASK

    ; Enter User/Capability mode (priv_mode = 1), clear r11, and invoke code capability!
    LI r11, 1
    CTL.WR r11, CTL_PRIV_MODE
    LI r11, 0
    CALL.REG r10
    TRAP 0x7F
_sandbox_after_trap:
    HALT                      ; unreachable

_exec_code_ok:
    ; r1 = return value from User code
    MOV r3, r1
    LI32 r1, TASK_PAIR
    LI r2, ST_OK
    LI r4, 0
    CALL.DIRECT _rt_send_reply
    RET

_exec_code_fault:
    ; r1 = trap_cause, r2 = trap_pc
    MOV r3, r1
    MOV r4, r2
    LI32 r1, TASK_PAIR
    LI r2, ST_FAILED
    CALL.DIRECT _rt_send_reply
    RET

; ============================================================================
; Supervisor Trap Handlers (entries 0x00..0x7E -> _trap_handler,
;                           entry  0x7F       -> _trap_return_ok)
; ============================================================================
_trap_return_ok:
    ; Verify TRAP.PC == _sandbox_after_trap (prevents forged TRAP 0x7F from user code).
    MOV r9, r1                ; preserve user return value
    TRAP.PC r11
    LI32 r12, _sandbox_after_trap
    EQ r13, r11, r12
    BR.NIL r13, _trap_forged_7f

    ; Confirm we are returning from SANDBOX_MODE == 1.
    LI32 r10, SANDBOX_CTX
    LDR r11, r10, SB_MODE
    LI r12, 1
    EQ r13, r11, r12
    BR.NIL r13, _rt_halt

    ; Disarm sandbox and restore supervisor context.
    LI r11, 0
    STR r10, r11, SB_MODE
    LDR sp, r10, SB_SP
    LDR fp, r10, SB_FP
    LDR lr, r10, SB_LR
    LDR np, r10, SB_NP
    LDR nl, r10, SB_NL
    LDR r16, r10, SB_R16
    LDR r17, r10, SB_R17
    LDR r18, r10, SB_R18
    LDR r19, r10, SB_R19
    LDR r20, r10, SB_R20
    LDR r21, r10, SB_R21
    LDR r22, r10, SB_R22
    LDR r23, r10, SB_R23
    LDR r24, r10, SB_R24
    LI32 r11, SUP_RSP_BASE
    CTL.WR r11, CTL_RSP_BASE
    LI32 r11, SUP_RSP_LIMIT
    CTL.WR r11, CTL_RSP_LIMIT
    CTL.WR r11, CTL_RSP
    ; Explicitly exit trap-handler state while remaining in Supervisor mode.
    LI r11, 0
    CTL.WR r11, CTL_PRIV_MODE
    MOV r1, r9
    BR _exec_code_ok

_trap_forged_7f:
    ; User code executed TRAP 0x7F directly: report fault at trap_pc - 4.
    LI r12, 4
    SUB r12, r11, r12
    LI r11, 0x7F
    BR _trap_dispatch_fault

_trap_handler:
    TRAP.CAUSE r11
    TRAP.PC r12
_trap_dispatch_fault:
    LI32 r10, SANDBOX_CTX
    LDR r13, r10, SB_MODE
    BR.EQ r13, _rt_halt       ; unexpected supervisor trap outside sandbox/eval

    ; Disarm and restore supervisor context.
    LI r14, 0
    STR r10, r14, SB_MODE
    LDR sp, r10, SB_SP
    LDR fp, r10, SB_FP
    LDR lr, r10, SB_LR
    LDR np, r10, SB_NP
    LDR nl, r10, SB_NL
    LDR r16, r10, SB_R16
    LDR r17, r10, SB_R17
    LDR r18, r10, SB_R18
    LDR r19, r10, SB_R19
    LDR r20, r10, SB_R20
    LDR r21, r10, SB_R21
    LDR r22, r10, SB_R22
    LDR r23, r10, SB_R23
    LDR r24, r10, SB_R24
    LI32 r14, SUP_RSP_BASE
    CTL.WR r14, CTL_RSP_BASE
    LI32 r14, SUP_RSP_LIMIT
    CTL.WR r14, CTL_RSP_LIMIT
    CTL.WR r14, CTL_RSP
    ; Explicitly exit trap-handler state while remaining in Supervisor mode.
    LI r14, 0
    CTL.WR r14, CTL_PRIV_MODE

    ; Mode 1 = EXEC_CODE, Mode 2 = EVAL_LISP, Mode 3 = SBOX_OP_RUN.
    LI r14, 1
    EQ r15, r13, r14
    BR.T r15, _trap_to_exec
    LI r14, 3
    EQ r15, r13, r14
    BR.T r15, _sbox_run_fault
    ; Mode 2 (EVAL_LISP): map TRAP_NURSERY_OVERFLOW (0x10) -> 5 (OOM), else 4 (trap).
    LI r14, 0x10
    EQ r15, r11, r14
    BR.T r15, _trap_eval_oom
    LI r1, 4
    BR _eval_lisp_fault
_trap_eval_oom:
    LI r1, 5
    BR _eval_lisp_fault
_trap_to_exec:
    MOV r1, r11
    MOV r2, r12
    BR _exec_code_fault

; ============================================================================
; Queue Helpers
; ============================================================================

; _rt_read_pair(r1 = host pair record addr, r2 = local pair struct addr)
_rt_read_pair:
    LDR r9, r1, 0             ; TO_RING
    STR r2, r9, QP_TO_RING
    LDR r9, r1, 8             ; TO_HEAD
    STR r2, r9, QP_TO_HEAD
    LDR r9, r1, 16            ; FROM_RING
    STR r2, r9, QP_FROM_RING
    LDR r9, r1, 24            ; FROM_HEAD
    STR r2, r9, QP_FROM_HEAD
    LDR r9, r1, 32            ; CAPACITIES
    LI32 r10, 0xFFFFFFFF
    AND r11, r9, r10          ; TO_CAP
    STR r2, r11, QP_TO_CAP
    LI r10, 32
    SHR r11, r9, r10          ; FROM_CAP
    STR r2, r11, QP_FROM_CAP
    LDR r9, r1, 40            ; NOTIFY
    LI r10, 0xFF
    AND r9, r9, r10
    STR r2, r9, QP_NOTIFY
    LI r9, 0
    STR r2, r9, QP_TO_HEAD_LOC
    STR r2, r9, QP_FROM_TAIL_LOC
    STR r2, r9, QP_FROM_HEAD_CACHE
    RET

; _rt_queue_try_take(r1 = pair struct, r2 = 64-byte dest buf) -> r1 = 1 if took else 0
_rt_queue_try_take:
    LDR r9, r1, QP_TO_RING
    LDR r10, r9, 0            ; host TAIL
    LDR r11, r1, QP_TO_HEAD_LOC
    EQ r12, r10, r11
    BR.NIL r12, _rt_qtt_have
    LI r1, 0
    RET
_rt_qtt_have:
    ; slot = TO_RING + 64 + ((to_head & (to_cap - 1)) << 6)
    LDR r12, r1, QP_TO_CAP
    LI r13, 1
    SUB r12, r12, r13
    AND r12, r11, r12
    LI r13, 6
    SHL r12, r12, r13
    LI r13, 64
    ADD r12, r12, r13
    ADD r12, r9, r12          ; r12 = slot addr in host ring
    ; Copy 8 words to dest buf (r2).
    LDR r13, r12, 0
    STR r2, r13, 0
    LDR r13, r12, 8
    STR r2, r13, 8
    LDR r13, r12, 16
    STR r2, r13, 16
    LDR r13, r12, 24
    STR r2, r13, 24
    LDR r13, r12, 32
    STR r2, r13, 32
    LDR r13, r12, 40
    STR r2, r13, 40
    LDR r13, r12, 48
    STR r2, r13, 48
    LDR r13, r12, 56
    STR r2, r13, 56
    ; Advance TO_HEAD locally and write to host TO_HEAD word.
    LI r13, 1
    ADD r11, r11, r13
    STR r1, r11, QP_TO_HEAD_LOC
    LDR r14, r1, QP_TO_HEAD
    STR r14, r11, 0
    LI r1, 1
    RET

; _rt_ring_pair(r1 = pair struct): ring NOTIFY core via SEND to Q1.
_rt_ring_pair:
    LDR r13, r1, QP_NOTIFY
    FIX.TAG r13, r13
    LI r14, 2                 ; tag_fixnum(1) = tile 0, queue 1
    SEND r14, r13
    RET

; _rt_queue_enqueue(r1 = pair struct, r2 = 64-byte src buf)
; Enqueues entry onto FROM_RING without ringing NOTIFY (caller rings once).
_rt_queue_enqueue:
    LDR r9, r1, QP_FROM_TAIL_LOC
    LDR r10, r1, QP_FROM_CAP
_rt_qe_check_room:
    LDR r11, r1, QP_FROM_HEAD_CACHE
    SUB r12, r9, r11
    SUB r13, r12, r10         ; < 0 iff (tail - head) < cap
    LI r14, 63
    SHR r13, r13, r14
    BR.EQ r13, _rt_qe_refresh_head
    BR _rt_qe_write
_rt_qe_refresh_head:
    LDR r11, r1, QP_FROM_HEAD
    LDR r11, r11, 0           ; re-read host FROM_HEAD
    STR r1, r11, QP_FROM_HEAD_CACHE
    SUB r12, r9, r11
    SUB r13, r12, r10
    LI r14, 63
    SHR r13, r13, r14
    BR.EQ r13, _rt_qe_wait
    BR _rt_qe_write
_rt_qe_wait:
    ; Ring host first so it can drain if full, then wait on Q0.
    LDR r13, r1, QP_NOTIFY
    FIX.TAG r13, r13
    LI r14, 2
    SEND r14, r13
    LI r13, 0
    RECV r14, r13
    BR _rt_qe_refresh_head
_rt_qe_write:
    ; slot = FROM_RING + 64 + ((from_tail & (from_cap - 1)) << 6)
    LDR r11, r1, QP_FROM_RING
    LI r12, 1
    SUB r12, r10, r12
    AND r12, r9, r12
    LI r13, 6
    SHL r12, r12, r13
    LI r13, 64
    ADD r12, r12, r13
    ADD r12, r11, r12         ; r12 = slot addr
    ; Copy 8 words from src buf (r2) to slot.
    LDR r13, r2, 0
    STR r12, r13, 0
    LDR r13, r2, 8
    STR r12, r13, 8
    LDR r13, r2, 16
    STR r12, r13, 16
    LDR r13, r2, 24
    STR r12, r13, 24
    LDR r13, r2, 32
    STR r12, r13, 32
    LDR r13, r2, 40
    STR r12, r13, 40
    LDR r13, r2, 48
    STR r12, r13, 48
    LDR r13, r2, 56
    STR r12, r13, 56
    ; Advance FROM_RING.TAIL locally and in host ring word 0.
    LI r13, 1
    ADD r9, r9, r13
    STR r1, r9, QP_FROM_TAIL_LOC
    STR r11, r9, 0
    RET

; _rt_queue_send(r1 = pair struct, r2 = 64-byte src buf)
_rt_queue_send:
    PUSH r16
    MOV r16, r1
    CALL.DIRECT _rt_queue_enqueue
    MOV r1, r16
    POP r16
    TAILCALL.DIRECT _rt_ring_pair

; _rt_send_reply(r1 = pair struct, r2 = status, r3 = arg0, r4 = arg1)
; Builds reply in REP_ENTRY from REQ_ENTRY op & tag and sends it on pair r1.
_rt_send_reply:
    LI32 r9, REQ_ENTRY
    LDR r10, r9, 0            ; req HEADER
    LI32 r11, 0xFFFF
    AND r10, r10, r11         ; op
    LI32 r11, 0x10000         ; REPLY bit
    OR r10, r10, r11
    LI r11, 32
    SHL r11, r2, r11          ; status << 32
    OR r10, r10, r11
    LI32 r12, REP_ENTRY
    STR r12, r10, 0           ; HEADER
    LDR r10, r9, 8            ; req TAG
    STR r12, r10, 8           ; TAG
    LI r10, 0
    STR r12, r10, 16          ; IN_ADDR = 0
    STR r12, r10, 24          ; IN_LEN = 0
    STR r12, r10, 32          ; OUT_ADDR = 0
    STR r12, r10, 40          ; OUT_LEN = 0
    STR r12, r3, 48           ; ARG0
    STR r12, r4, 56           ; ARG1
    MOV r2, r12
    TAILCALL.DIRECT _rt_queue_send

; ============================================================================
; Borrowed Tile Work Client Helpers (called from eval.lisp)
; ============================================================================

; (rt-tile-ready?) -> T if TILE_READY != 0 else NIL
_fn_rt_tile_ready_p:
    LI32 r9, TILE_READY
    LDR r9, r9, 0
    BR.EQ r9, _tile_rdy_no
    LI r1, 13                 ; T
    RET
_tile_rdy_no:
    LI r1, 5                  ; NIL
    RET

; (rt-tile-mem-clear len-fix) -> T if cleared, NIL if not ready or bad len
_fn_rt_tile_mem_clear:
    LI32 r9, TILE_READY
    LDR r9, r9, 0
    BR.EQ r9, _tile_clr_fail
    FIX.UNTAG r10, r1         ; len
    LI r11, 63
    SHR r11, r10, r11         ; sign bit
    BR.EQ r11, _tile_clr_nonneg
    LI r1, 5                  ; NIL
    RET
_tile_clr_nonneg:
    LI32 r9, TILE_MEM_LEN
    LDR r11, r9, 0            ; max_len
    ; clamp len = min(len, max_len): if max_len < len then len = max_len
    SUB r12, r11, r10
    LI r13, 63
    SHR r12, r12, r13
    BR.EQ r12, _tile_clr_go
    MOV r10, r11
_tile_clr_go:
    BR.EQ r10, _tile_clr_ok
    LI32 r9, TILE_MEM_ADDR
    LDR r9, r9, 0             ; dst
    LI r11, 0                 ; i
    LI r12, 0                 ; zero byte
_tile_clr_loop:
    ADD r13, r9, r11
    STB r13, r12, 0
    LI r13, 1
    ADD r11, r11, r13
    EQ r13, r11, r10
    BR.NIL r13, _tile_clr_loop
_tile_clr_ok:
    LI r1, 13                 ; T
    RET
_tile_clr_fail:
    LI r1, 5                  ; NIL
    RET

; (rt-tile-put-byte off-fix val-fix) -> val-fix on OK, NIL on bounds/not-ready error
_fn_rt_tile_put_byte:
    LI32 r9, TILE_READY
    LDR r9, r9, 0
    BR.EQ r9, _tile_pb_fail
    FIX.UNTAG r10, r1         ; off
    LI r11, 63
    SHR r11, r10, r11
    BR.EQ r11, _tile_pb_nonneg
    BR _tile_pb_fail
_tile_pb_nonneg:
    LI32 r9, TILE_MEM_LEN
    LDR r11, r9, 0
    ; need off < TILE_MEM_LEN -> (off - len) has bit 63 == 1
    SUB r12, r10, r11
    LI r13, 63
    SHR r12, r12, r13
    BR.EQ r12, _tile_pb_fail
    LI32 r9, TILE_MEM_ADDR
    LDR r9, r9, 0
    ADD r9, r9, r10
    FIX.UNTAG r12, r2
    LI r13, 0xFF
    AND r12, r12, r13
    STB r9, r12, 0
    MOV r1, r2
    RET
_tile_pb_fail:
    LI r1, 5                  ; NIL
    RET

; (rt-tile-put-word off-fix val-fix) -> val-fix on OK, NIL on bounds/not-ready error
; Writes untagged 64-bit little-endian word at TILE_MEM_ADDR + off (unaligned-safe!).
_fn_rt_tile_put_word:
    LI32 r9, TILE_READY
    LDR r9, r9, 0
    BR.EQ r9, _tile_pw_fail
    FIX.UNTAG r10, r1         ; off
    LI r11, 63
    SHR r11, r10, r11
    BR.EQ r11, _tile_pw_nonneg
    BR _tile_pw_fail
_tile_pw_nonneg:
    LI32 r9, TILE_MEM_LEN
    LDR r11, r9, 0
    ; check off + 8 <= TILE_MEM_LEN (first ensure len >= 8 and off <= len - 8)
    LI r12, 8
    SUB r13, r11, r12
    LI r14, 63
    SHR r15, r13, r14
    BR.EQ r15, _tile_pw_len_ge8
    BR _tile_pw_fail
_tile_pw_len_ge8:
    SUB r13, r13, r10         ; (len - 8) - off >= 0
    SHR r15, r13, r14
    BR.EQ r15, _tile_pw_inbounds
    BR _tile_pw_fail
_tile_pw_inbounds:
    LI32 r9, TILE_MEM_ADDR
    LDR r9, r9, 0
    ADD r9, r9, r10
    FIX.UNTAG r11, r2         ; untagged 64-bit val
    LI r12, 7
    AND r12, r9, r12
    BR.EQ r12, _tile_pw_aligned
    ; Unaligned byte-by-byte little-endian store
    LI r12, 0
    LI r13, 8
_tile_pw_bloop:
    LI r14, 0xFF
    AND r14, r11, r14
    ADD r15, r9, r12
    STB r15, r14, 0
    LI r14, 8
    SHR r11, r11, r14
    LI r14, 1
    ADD r12, r12, r14
    EQ r14, r12, r13
    BR.NIL r14, _tile_pw_bloop
    MOV r1, r2
    RET
_tile_pw_aligned:
    STR r9, r11, 0
    MOV r1, r2
    RET
_tile_pw_fail:
    LI r1, 5                  ; NIL
    RET

; (rt-tile-score kid-fix count-fix in-len-fix) -> images (fixnum >= 0) or -status (< 0)
_fn_rt_tile_score:
    PUSH r16
    PUSH r17
    LI32 r9, TILE_READY
    LDR r9, r9, 0
    BR.EQ r9, _tile_sc_not_ready

    ; Allocate next tag
    LI32 r9, TILE_NEXT_TAG
    LDR r16, r9, 0            ; r16 = tag
    LI r10, 1
    ADD r10, r16, r10
    STR r9, r10, 0

    ; Build TILE_OP_RUN (0x100) in TILE_REQ_ENTRY
    LI32 r9, TILE_REQ_ENTRY
    LI r10, TILE_OP_RUN
    STR r9, r10, 0            ; HEADER
    STR r9, r16, 8            ; TAG
    LI32 r10, TILE_MEM_ADDR
    LDR r10, r10, 0
    STR r9, r10, 16           ; IN_ADDR = TILE_MEM_ADDR
    FIX.UNTAG r10, r3
    STR r9, r10, 24           ; IN_LEN = in-len
    LI32 r10, TILE_RES_BASE
    STR r9, r10, 32           ; OUT_ADDR = TILE_RES_BASE
    LI32 r10, TILE_RES_LEN
    STR r9, r10, 40           ; OUT_LEN = TILE_RES_LEN
    FIX.UNTAG r10, r1
    STR r9, r10, 48           ; ARG0 = kid
    FIX.UNTAG r10, r2
    STR r9, r10, 56           ; ARG1 = count

    ; Send on TILE_PAIR.FROM_RING and ring TILE_PAIR.NOTIFY
    LI32 r1, TILE_PAIR
    LI32 r2, TILE_REQ_ENTRY
    CALL.DIRECT _rt_queue_send

    ; Wait sub-loop for matching TAG reply on TILE_PAIR.TO_RING
_tile_sc_wait_loop:
    ; Drain any stray CTRL_PAIR replies without blocking
    CALL.DIRECT _rt_drain_ctrl

    LI32 r1, TILE_PAIR
    LI32 r2, TILE_REP_ENTRY
    CALL.DIRECT _rt_queue_try_take
    BR.EQ r1, _tile_sc_empty

    ; Check REPLY bit (bit 16) and matching TAG (r16)
    LI32 r9, TILE_REP_ENTRY
    LDR r10, r9, 0            ; HEADER
    LI r11, 16
    SHR r11, r10, r11
    LI r12, 1
    AND r11, r11, r12
    BR.EQ r11, _tile_sc_wait_loop
    LDR r11, r9, 8            ; TAG
    EQ r12, r11, r16
    BR.NIL r12, _tile_sc_wait_loop

    ; Matched reply! Extract status = HEADER >> 32.
    LI r11, 32
    SHR r11, r10, r11
    BR.EQ r11, _tile_sc_ok
    ; Error -> return -status as tagged fixnum
    LI r12, 0
    SUB r12, r12, r11
    FIX.TAG r1, r12
    POP r17
    POP r16
    RET

_tile_sc_ok:
    LDR r12, r9, 48           ; ARG0 = images
    FIX.TAG r1, r12
    POP r17
    POP r16
    RET

_tile_sc_empty:
    ; Drain Q0 and re-check TILE_PAIR once before blocking in RECV Q0
    LI r9, 0
_tile_sc_drain_q0:
    TRY.RECV r10, r11, r9
    BR.T r11, _tile_sc_drain_q0

    ; Re-check TILE_PAIR
    LI32 r1, TILE_PAIR
    LI32 r2, TILE_REP_ENTRY
    CALL.DIRECT _rt_queue_try_take
    BR.EQ r1, _tile_sc_sleep
    ; Got entry on re-check: verify reply & tag
    LI32 r9, TILE_REP_ENTRY
    LDR r10, r9, 0
    LI r11, 16
    SHR r11, r10, r11
    LI r12, 1
    AND r11, r11, r12
    BR.EQ r11, _tile_sc_wait_loop
    LDR r11, r9, 8
    EQ r12, r11, r16
    BR.NIL r12, _tile_sc_wait_loop
    LI r11, 32
    SHR r11, r10, r11
    BR.EQ r11, _tile_sc_ok
    LI r12, 0
    SUB r12, r12, r11
    FIX.TAG r1, r12
    POP r17
    POP r16
    RET

_tile_sc_sleep:
    ; Check stop_req cleanly (still block on Q0 until resumed/woken)
    LI r9, 0
    RECV r10, r9
    BR _tile_sc_wait_loop

_tile_sc_not_ready:
    LI r1, -8                 ; tag_fixnum(-4 = -ST_REFUSED)
    POP r17
    POP r16
    RET

; (rt-tile-get-i32 idx-fix) -> sign-extended 32-bit int as tagged fixnum, or NIL on OOB
_fn_rt_tile_get_i32:
    FIX.UNTAG r10, r1         ; idx
    LI r11, 63
    SHR r11, r10, r11
    BR.EQ r11, _tile_gi_nonneg
    LI r1, 5                  ; NIL
    RET
_tile_gi_nonneg:
    LI32 r11, TILE_RES_I32_MAX
    SUB r12, r10, r11
    LI r13, 63
    SHR r12, r12, r13
    BR.EQ r12, _tile_gi_oob
    LI r11, 2
    SHL r10, r10, r11         ; idx * 4
    LI32 r9, TILE_RES_BASE
    ADD r9, r9, r10
    LDW r10, r9, 0            ; little-endian unsigned 32-bit load
    LI r11, 32
    SHL r10, r10, r11         ; sign-extend bit 31 -> bits 63..32
    ASR r10, r10, r11
    FIX.TAG r1, r10
    RET
_tile_gi_oob:
    LI r1, 5                  ; NIL
    RET

; ============================================================================
; Part 9c Sandbox Raw-64 & Fast ALU/Loop Helpers (called from sandbox.lisp)
; All Lisp arguments and return values are tagged fixnums (or T=13 / NIL=5).
; ============================================================================

; (sbx-check-magic-req addr-fix) -> T iff u64 at addr == "SBXREQ01" (0x5342585245513031)
_fn_sbx_check_magic_req:
    FIX.UNTAG r9, r1
    LDR r10, r9, 0
    LI32 r11, 0x53425852
    LI r12, 32
    SHL r11, r11, r12
    LI32 r12, 0x45513031
    OR r11, r11, r12
    EQ r1, r10, r11
    RET

; (sbx-store-magic-res addr-fix) -> writes "SBXRES01" (0x5342585245533031) at addr
_fn_sbx_store_magic_res:
    FIX.UNTAG r9, r1
    LI32 r11, 0x53425852
    LI r12, 32
    SHL r11, r11, r12
    LI32 r12, 0x45533031
    OR r11, r11, r12
    STR r9, r11, 0
    LI r1, 13
    RET

; (sbx-u64-to-fix addr-fix) -> reads LE u64 (unaligned-safe):
;   if bit 63 set (negative i64) -> fixnum(-1)
;   if >= 0x2000000000000000     -> fixnum(0x1FFFFFFFFFFFFFFF)
;   else                         -> fixnum(val)
_fn_sbx_u64_to_fix:
    FIX.UNTAG r9, r1
    CALL.DIRECT _sbx_raw_load_u64_r9_to_r10
    ; Check bit 63 (negative)
    LI r11, 63
    SHR r11, r10, r11
    BR.EQ r11, _sbx_utf_nonneg
    LI r1, -2                 ; tag_fixnum(-1)
    RET
_sbx_utf_nonneg:
    ; Check bits 63..61 == 0 (val < 2^61)
    LI r11, 61
    SHR r11, r10, r11
    BR.EQ r11, _sbx_utf_fits
    ; Clamp to max safe positive fixnum: 0x1FFFFFFFFFFFFFFF
    LI r10, 1
    LI r11, 61
    SHL r10, r10, r11
    LI r11, 1
    SUB r10, r10, r11
_sbx_utf_fits:
    FIX.TAG r1, r10
    RET

; Internal: load LE u64 from raw address r9 -> r10 (unaligned-safe; clobbers r11..r15)
_sbx_raw_load_u64_r9_to_r10:
    LI r11, 7
    AND r11, r9, r11
    BR.EQ r11, _sbx_rlu64_aligned
    LI r10, 0
    LI r11, 0                 ; byte idx 0..7
    LI r12, 8
_sbx_rlu64_loop:
    ADD r13, r9, r11
    LDB r14, r13, 0
    LI r15, 3
    SHL r15, r11, r15         ; idx * 8
    SHL r14, r14, r15
    OR r10, r10, r14
    LI r13, 1
    ADD r11, r11, r13
    EQ r13, r11, r12
    BR.NIL r13, _sbx_rlu64_loop
    RET
_sbx_rlu64_aligned:
    LDR r10, r9, 0
    RET

; Internal: store LE u64 from r10 to raw address r9 (unaligned-safe; clobbers r11..r15)
_sbx_raw_store_u64_r10_to_r9:
    LI r11, 7
    AND r11, r9, r11
    BR.EQ r11, _sbx_rsu64_aligned
    MOV r14, r10
    LI r11, 0
    LI r12, 8
_sbx_rsu64_loop:
    LI r13, 0xFF
    AND r13, r14, r13
    ADD r15, r9, r11
    STB r15, r13, 0
    LI r13, 8
    SHR r14, r14, r13
    LI r13, 1
    ADD r11, r11, r13
    EQ r13, r11, r12
    BR.NIL r13, _sbx_rsu64_loop
    RET
_sbx_rsu64_aligned:
    STR r9, r10, 0
    RET

; (sbx-load-u16 addr-fix) -> byte-wise LE u16 as fixnum
_fn_sbx_load_u16:
    FIX.UNTAG r9, r1
    LDB r10, r9, 0
    LI r11, 1
    ADD r9, r9, r11
    LDB r11, r9, 0
    LI r12, 8
    SHL r11, r11, r12
    OR r10, r10, r11
    FIX.TAG r1, r10
    RET

; (sbx-load-u32 addr-fix) -> byte-wise LE u32 as fixnum
_fn_sbx_load_u32:
    FIX.UNTAG r9, r1
    LDB r10, r9, 0
    LI r12, 1
    ADD r9, r9, r12
    LDB r11, r9, 0
    LI r13, 8
    SHL r11, r11, r13
    OR r10, r10, r11
    ADD r9, r9, r12
    LDB r11, r9, 0
    LI r13, 16
    SHL r11, r11, r13
    OR r10, r10, r11
    ADD r9, r9, r12
    LDB r11, r9, 0
    LI r13, 24
    SHL r11, r11, r13
    OR r10, r10, r11
    FIX.TAG r1, r10
    RET

; (sbx-store-u32 addr-fix val-fix) -> byte-wise LE u32 store
_fn_sbx_store_u32:
    FIX.UNTAG r9, r1
    FIX.UNTAG r10, r2
    LI r11, 0xFF
    LI r12, 8
    LI r13, 1
    AND r14, r10, r11
    STB r9, r14, 0
    ADD r9, r9, r13
    SHR r10, r10, r12
    AND r14, r10, r11
    STB r9, r14, 0
    ADD r9, r9, r13
    SHR r10, r10, r12
    AND r14, r10, r11
    STB r9, r14, 0
    ADD r9, r9, r13
    SHR r10, r10, r12
    AND r14, r10, r11
    STB r9, r14, 0
    LI r1, 13
    RET

; (sbx-store-u64-fix addr-fix val-fix) -> untags val-fix and stores LE u64 (unaligned-safe)
_fn_sbx_store_u64_fix:
    FIX.UNTAG r9, r1
    FIX.UNTAG r10, r2
    CALL.DIRECT _sbx_raw_store_u64_r10_to_r9
    LI r1, 13
    RET

; (sbx-copy-u64 src-fix dst-fix) -> copies 8 raw bytes (unaligned-safe)
_fn_sbx_copy_u64:
    FIX.UNTAG r9, r1
    CALL.DIRECT _sbx_raw_load_u64_r9_to_r10
    FIX.UNTAG r9, r2
    CALL.DIRECT _sbx_raw_store_u64_r10_to_r9
    LI r1, 13
    RET

; (sbx-copy-bytes src-fix dst-fix len-fix) -> overlap-safe byte copy (memmove)
_fn_sbx_copy_bytes:
    FIX.UNTAG r9, r1          ; src
    FIX.UNTAG r10, r2         ; dst
    FIX.UNTAG r11, r3         ; len
    BR.EQ r11, _sbx_cb_done
    EQ r12, r9, r10
    BR.T r12, _sbx_cb_done
    ; If dst > src and dst < src + len: copy backwards
    SUB r12, r10, r9          ; dst - src
    LI r13, 63
    SHR r14, r12, r13         ; 1 if dst < src
    BR.EQ r14, _sbx_cb_check_ov
    BR _sbx_cb_fwd
_sbx_cb_check_ov:
    ; dst > src: check (dst - src) < len
    SUB r14, r12, r11
    SHR r14, r14, r13         ; 1 if (dst - src) < len
    BR.EQ r14, _sbx_cb_fwd
    ; Backwards copy: i = len - 1 down to 0
    LI r13, 1
_sbx_cb_bwd:
    SUB r11, r11, r13
    ADD r14, r9, r11
    LDB r15, r14, 0
    ADD r14, r10, r11
    STB r14, r15, 0
    BR.EQ r11, _sbx_cb_done
    BR _sbx_cb_bwd
_sbx_cb_fwd:
    LI r12, 0
    LI r13, 1
_sbx_cb_floop:
    ADD r14, r9, r12
    LDB r15, r14, 0
    ADD r14, r10, r12
    STB r14, r15, 0
    ADD r12, r12, r13
    EQ r14, r12, r11
    BR.NIL r14, _sbx_cb_floop
_sbx_cb_done:
    LI r1, 13
    RET

; (sbx-zero-bytes dst-fix len-fix)
_fn_sbx_zero_bytes:
    LI r3, 0                  ; tag_fixnum(0)
    TAILCALL.DIRECT _fn_sbx_fill_bytes

; (sbx-fill-bytes dst-fix len-fix byte-fix)
_fn_sbx_fill_bytes:
    FIX.UNTAG r9, r1          ; dst
    FIX.UNTAG r10, r2         ; len
    FIX.UNTAG r11, r3         ; byte
    LI r12, 0xFF
    AND r11, r11, r12
    BR.EQ r10, _sbx_fb_done
    LI r12, 0
    LI r13, 1
_sbx_fb_loop:
    ADD r14, r9, r12
    STB r14, r11, 0
    ADD r12, r12, r13
    EQ r14, r12, r10
    BR.NIL r14, _sbx_fb_loop
_sbx_fb_done:
    LI r1, 13
    RET

; (sbx-u64-is-zero addr-fix) -> T iff raw u64 at addr == 0
_fn_sbx_u64_is_zero:
    FIX.UNTAG r9, r1
    CALL.DIRECT _sbx_raw_load_u64_r9_to_r10
    LI r11, 0
    EQ r1, r10, r11
    RET

; (sbx-u64-is-bool addr-fix) -> T iff raw u64 at addr is 0 or -1 (0xFFFFFFFFFFFFFFFF)
_fn_sbx_u64_is_bool:
    FIX.UNTAG r9, r1
    CALL.DIRECT _sbx_raw_load_u64_r9_to_r10
    BR.EQ r10, _sbx_ib_true
    LI r11, -1
    EQ r1, r10, r11
    RET
_sbx_ib_true:
    LI r1, 13
    RET

; (sbx-u64-eq addr-a-fix addr-b-fix) -> T iff raw u64 at a == raw u64 at b
_fn_sbx_u64_eq:
    FIX.UNTAG r9, r1
    LDR r10, r9, 0
    FIX.UNTAG r9, r2
    LDR r11, r9, 0
    EQ r1, r10, r11
    RET

; (sbx-handle-decode addr-fix) -> fixnum:
;   0 if invalid
;   +1..+256 for input handle
;   -1..-256 for output handle (bit 63 set)
_fn_sbx_handle_decode:
    FIX.UNTAG r9, r1
    CALL.DIRECT _sbx_raw_load_u64_r9_to_r10
    BR.EQ r10, _sbx_hd_bad
    LI r11, 63
    SHR r12, r10, r11         ; bit 63: 0=input, 1=output
    ; Extract low 63 bits: mask = ~(1 << 63)
    LI r13, 1
    SHL r13, r13, r11
    NOT r13, r13
    AND r10, r10, r13         ; idx = h & 0x7FFF_FFFF_FFFF_FFFF
    BR.EQ r10, _sbx_hd_bad
    ; Check idx <= 256 (i.e. (idx - 257) has bit 63 == 1)
    LI r13, 257
    SUB r13, r10, r13
    SHR r13, r13, r11
    BR.EQ r13, _sbx_hd_bad
    BR.EQ r12, _sbx_hd_in
    ; Output handle -> return -idx as fixnum
    LI r13, 0
    SUB r10, r13, r10
_sbx_hd_in:
    FIX.TAG r1, r10
    RET
_sbx_hd_bad:
    LI r1, 0                  ; tag_fixnum(0)
    RET

; (sbx-handle-encode addr-fix h-fix) -> writes raw 64-bit handle to addr
;   h > 0  -> h
;   h < 0  -> 0x8000000000000000 | (-h)
;   h == 0 -> 0
_fn_sbx_handle_encode:
    FIX.UNTAG r9, r1          ; addr
    FIX.UNTAG r10, r2         ; h
    LI r11, 63
    SHR r12, r10, r11
    BR.EQ r12, _sbx_he_write  ; h >= 0
    ; h < 0: raw = (1 << 63) | (-h)
    LI r13, 0
    SUB r10, r13, r10
    LI r13, 1
    SHL r13, r13, r11
    OR r10, r10, r13
_sbx_he_write:
    CALL.DIRECT _sbx_raw_store_u64_r10_to_r9
    LI r1, 13
    RET

; (sbx-load-instr instr-addr-fix out-buf-fix)
; Reads 32-byte plan.f decoded instruction at instr_addr and writes into out_buf:
;   +0:  opcode (fixnum)
;   +8:  pop    (fixnum)
;   +16: push   (fixnum)
;   +24: cost   (fixnum)
;   +32: operand (fixnum)
;   +40: cell2   (RAW 64-bit word! LIT.I64 literal or CALL callee word)
;   +48: callee_start  (fixnum: cell2 & 0xFFFFFFFF)
;   +56: callee_locals (fixnum: (cell2 >> 32) & 0xFFFF)
_fn_sbx_load_instr:
    FIX.UNTAG r9, r1          ; instr_addr
    FIX.UNTAG r10, r2         ; out_buf
    LDR r11, r9, 0            ; cell0
    ; opcode = cell0 & 0xFF
    LI r12, 0xFF
    AND r13, r11, r12
    FIX.TAG r13, r13
    STR r10, r13, 0
    ; pop = (cell0 >> 8) & 0xFFFF
    LI r12, 8
    SHR r13, r11, r12
    LI32 r12, 0xFFFF
    AND r13, r13, r12
    FIX.TAG r13, r13
    STR r10, r13, 8
    ; push = (cell0 >> 24) & 0xFFFF
    LI r12, 24
    SHR r13, r11, r12
    LI32 r12, 0xFFFF
    AND r13, r13, r12
    FIX.TAG r13, r13
    STR r10, r13, 16
    ; cost = cell0 >> 40
    LI r12, 40
    SHR r13, r11, r12
    FIX.TAG r13, r13
    STR r10, r13, 24
    ; operand = cell1 (low 32 bits as fixnum)
    LDR r11, r9, 8
    LI32 r12, 0xFFFFFFFF
    AND r11, r11, r12
    FIX.TAG r11, r11
    STR r10, r11, 32
    ; cell2 = raw 64-bit word
    LDR r11, r9, 16
    STR r10, r11, 40
    ; callee_start = cell2 & 0xFFFFFFFF
    AND r13, r11, r12
    FIX.TAG r13, r13
    STR r10, r13, 48
    ; callee_locals = (cell2 >> 32) & 0xFFFF
    LI r12, 32
    SHR r13, r11, r12
    LI32 r12, 0xFFFF
    AND r13, r13, r12
    FIX.TAG r13, r13
    STR r10, r13, 56
    LI r1, 13
    RET

; (sbx-alu-preflight op-fix top-ptr-fix) -> fixnum trap code (0 = OK, 8/9/10 = trap)
; Checks DIV-S/REM-S/DIVMOD-S (0x23..0x25) and SHL/SHR-U (0x3D..0x3E) BEFORE charging!
_fn_sbx_alu_preflight:
    FIX.UNTAG r9, r1          ; op
    FIX.UNTAG r10, r2         ; top_ptr (&operands[n-1])

    ; Check 0x23..0x25 (DIV-S, REM-S, DIVMOD-S)
    LI r11, 0x23
    EQ r12, r9, r11
    BR.T r12, _sbx_ap_div
    LI r11, 0x24
    EQ r12, r9, r11
    BR.T r12, _sbx_ap_div
    LI r11, 0x25
    EQ r12, r9, r11
    BR.T r12, _sbx_ap_div

    ; Check 0x3D..0x3E (SHL, SHR-U)
    LI r11, 0x3D
    EQ r12, r9, r11
    BR.T r12, _sbx_ap_shift
    LI r11, 0x3E
    EQ r12, r9, r11
    BR.T r12, _sbx_ap_shift

    LI r1, 0                  ; tag_fixnum(0) = OK
    RET

_sbx_ap_div:
    LDR r11, r10, 0           ; b (divisor)
    BR.EQ r11, _sbx_ap_div0
    LI r12, -1
    EQ r13, r11, r12
    BR.NIL r13, _sbx_ap_ok
    ; b == -1: check a == INT64_MIN (1 << 63)
    LI r12, 8
    SUB r12, r10, r12
    LDR r11, r12, 0           ; a (dividend)
    LI r12, 1
    LI r13, 63
    SHL r12, r12, r13         ; 0x8000000000000000
    EQ r13, r11, r12
    BR.T r13, _sbx_ap_divov
_sbx_ap_ok:
    LI r1, 0
    RET
_sbx_ap_div0:
    LI r1, 16                 ; tag_fixnum(8 = TRAP_DIVIDE_BY_ZERO)
    RET
_sbx_ap_divov:
    LI r1, 18                 ; tag_fixnum(9 = TRAP_DIVIDE_OVERFLOW)
    RET

_sbx_ap_shift:
    LDR r11, r10, 0           ; shift count
    ; Valid iff unsigned shift < 64 -> (shift >> 6) == 0
    LI r12, 6
    SHR r11, r11, r12
    BR.EQ r11, _sbx_ap_ok
    LI r1, 20                 ; tag_fixnum(10 = TRAP_SHIFT_RANGE)
    RET

; (sbx-alu-exec op-fix top-ptr-fix) -> executes 0x20..0x3E in exact 64-bit arithmetic!
; Unary opcodes modify [top_ptr]; binary opcodes write result to [top_ptr - 8];
; DIVMOD-S (0x25) writes rem to [top_ptr - 8] and quot to [top_ptr].
; Caller adjusts operand_n by (push - pop).
_fn_sbx_alu_exec:
    PUSH r16
    PUSH r17
    PUSH r18
    FIX.UNTAG r9, r1          ; op (0x20..0x3E)
    FIX.UNTAG r10, r2         ; top_ptr (&operands[n-1])
    LI r11, 8
    SUB r16, r10, r11         ; r16 = top_ptr - 8 (&a for binary)
    LDR r17, r10, 0           ; r17 = [top_ptr] (b for binary, n for unary)

    ; Dispatch via jump table _sbx_alu_jt[op - 0x20]
    LI r11, 0x20
    SUB r11, r9, r11
    LI r12, 3
    SHL r11, r11, r12         ; (op - 0x20) * 8
    LI32 r12, _sbx_alu_jt
    ADD r12, r12, r11
    LDR r12, r12, 0
    JR r12

; Helper: exact 64-bit signed LT.S(r11=a, r12=b) -> r13 = -1 if a < b else 0
;   ((a & ~b) | ((a | ~b) & (a - b))) >>_arith 63
_sbx_lts_fn:
    NOT r14, r12              ; ~b
    AND r13, r11, r14         ; a & ~b
    OR r14, r11, r14          ; a | ~b
    SUB r15, r11, r12         ; a - b
    AND r14, r14, r15
    OR r13, r13, r14
    LI r14, 63
    ASR r13, r13, r14
    RET

; Helper: exact 64-bit unsigned LT.U(r11=a, r12=b) -> r13 = -1 if a < b else 0
;   ((~a & b) | ((~a | b) & (a - b))) >>_arith 63
_sbx_ltu_fn:
    NOT r14, r11              ; ~a
    AND r13, r14, r12         ; ~a & b
    OR r14, r14, r12          ; ~a | b
    SUB r15, r11, r12         ; a - b
    AND r14, r14, r15
    OR r13, r13, r14
    LI r14, 63
    ASR r13, r13, r14
    RET

; Helper: exact 64-bit signed truncated-toward-zero divmod(r11=a, r12=b)
;   -> r13 = quotient, r14 = remainder (b != 0 and not INT64_MIN/-1 already checked)
_sbx_sdivmod_fn:
    LI r15, 63
    SHR r18, r11, r15         ; neg_a (0 or 1)
    BR.EQ r18, _sbx_sdm_apos
    LI r13, 0
    SUB r11, r13, r11         ; ua = -a (works even for INT64_MIN = 2^63!)
_sbx_sdm_apos:
    SHR r15, r12, r15         ; neg_b (0 or 1)
    BR.EQ r15, _sbx_sdm_bpos
    LI r13, 0
    SUB r12, r13, r12         ; ub = -b
_sbx_sdm_bpos:
    DIV r13, r11, r12         ; uq = ua / ub
    MOD r14, r11, r12         ; ur = ua % ub
    XOR r15, r18, r15         ; neg_q = neg_a ^ neg_b
    BR.EQ r15, _sbx_sdm_qok
    LI r11, 0
    SUB r13, r11, r13         ; q = -uq
_sbx_sdm_qok:
    BR.EQ r18, _sbx_sdm_rok
    LI r11, 0
    SUB r14, r11, r14         ; r = -ur
_sbx_sdm_rok:
    RET

_sbx_op_add:
    LDR r11, r16, 0
    ADD r11, r11, r17
    STR r16, r11, 0
    BR _sbx_alu_done
_sbx_op_sub:
    LDR r11, r16, 0
    SUB r11, r11, r17
    STR r16, r11, 0
    BR _sbx_alu_done
_sbx_op_mul:
    LDR r11, r16, 0
    MUL r11, r11, r17
    STR r16, r11, 0
    BR _sbx_alu_done
_sbx_op_div_s:
    LDR r11, r16, 0
    MOV r12, r17
    CALL.DIRECT _sbx_sdivmod_fn
    STR r16, r13, 0
    BR _sbx_alu_done
_sbx_op_rem_s:
    LDR r11, r16, 0
    MOV r12, r17
    CALL.DIRECT _sbx_sdivmod_fn
    STR r16, r14, 0
    BR _sbx_alu_done
_sbx_op_divmod_s:
    LDR r11, r16, 0
    MOV r12, r17
    CALL.DIRECT _sbx_sdivmod_fn
    STR r16, r14, 0           ; TOS-1 = remainder
    STR r10, r13, 0           ; TOS   = quotient
    BR _sbx_alu_done
_sbx_op_neg:
    LI r11, 0
    SUB r11, r11, r17
    STR r10, r11, 0
    BR _sbx_alu_done
_sbx_op_abs:
    LI r11, 63
    ASR r12, r17, r11         ; m = 0 or -1
    XOR r13, r17, r12
    SUB r13, r13, r12
    STR r10, r13, 0
    BR _sbx_alu_done
_sbx_op_min_s:
    LDR r11, r16, 0
    MOV r12, r17
    CALL.DIRECT _sbx_lts_fn   ; r13 = -1 if a < b else 0
    AND r14, r11, r13
    NOT r13, r13
    AND r15, r12, r13
    OR r14, r14, r15
    STR r16, r14, 0
    BR _sbx_alu_done
_sbx_op_max_s:
    MOV r11, r17              ; b
    LDR r12, r16, 0           ; a
    CALL.DIRECT _sbx_lts_fn   ; r13 = -1 if b < a else 0
    AND r14, r12, r13         ; a if b < a
    NOT r13, r13
    AND r15, r11, r13         ; b otherwise
    OR r14, r14, r15
    STR r16, r14, 0
    BR _sbx_alu_done
_sbx_op_inc:
    LI r11, 1
    ADD r11, r17, r11
    STR r10, r11, 0
    BR _sbx_alu_done
_sbx_op_dec:
    LI r11, 1
    SUB r11, r17, r11
    STR r10, r11, 0
    BR _sbx_alu_done
_sbx_op_eq:
    LDR r11, r16, 0
    EQ r12, r11, r17
    BR.T r12, _sbx_bin_true
    LI r13, 0
    STR r16, r13, 0
    BR _sbx_alu_done
_sbx_op_ne:
    LDR r11, r16, 0
    EQ r12, r11, r17
    BR.NIL r12, _sbx_bin_true
    LI r13, 0
    STR r16, r13, 0
    BR _sbx_alu_done
_sbx_bin_true:
    LI r13, -1
    STR r16, r13, 0
    BR _sbx_alu_done
_sbx_op_lt_s:
    LDR r11, r16, 0
    MOV r12, r17
    CALL.DIRECT _sbx_lts_fn
    STR r16, r13, 0
    BR _sbx_alu_done
_sbx_op_le_s:
    MOV r11, r17              ; b
    LDR r12, r16, 0           ; a
    CALL.DIRECT _sbx_lts_fn   ; b < a
    NOT r13, r13              ; !(b < a) == a <= b
    STR r16, r13, 0
    BR _sbx_alu_done
_sbx_op_gt_s:
    MOV r11, r17              ; b
    LDR r12, r16, 0           ; a
    CALL.DIRECT _sbx_lts_fn   ; b < a == a > b
    STR r16, r13, 0
    BR _sbx_alu_done
_sbx_op_ge_s:
    LDR r11, r16, 0
    MOV r12, r17
    CALL.DIRECT _sbx_lts_fn   ; a < b
    NOT r13, r13              ; !(a < b) == a >= b
    STR r16, r13, 0
    BR _sbx_alu_done
_sbx_op_lt_u:
    LDR r11, r16, 0
    MOV r12, r17
    CALL.DIRECT _sbx_ltu_fn
    STR r16, r13, 0
    BR _sbx_alu_done
_sbx_op_le_u:
    MOV r11, r17
    LDR r12, r16, 0
    CALL.DIRECT _sbx_ltu_fn
    NOT r13, r13
    STR r16, r13, 0
    BR _sbx_alu_done
_sbx_op_gt_u:
    MOV r11, r17
    LDR r12, r16, 0
    CALL.DIRECT _sbx_ltu_fn
    STR r16, r13, 0
    BR _sbx_alu_done
_sbx_op_ge_u:
    LDR r11, r16, 0
    MOV r12, r17
    CALL.DIRECT _sbx_ltu_fn
    NOT r13, r13
    STR r16, r13, 0
    BR _sbx_alu_done
_sbx_op_zero_p:
    BR.EQ r17, _sbx_un_true
    LI r13, 0
    STR r10, r13, 0
    BR _sbx_alu_done
_sbx_un_true:
    LI r13, -1
    STR r10, r13, 0
    BR _sbx_alu_done
_sbx_op_neg_p:
    LI r11, 63
    ASR r13, r17, r11
    STR r10, r13, 0
    BR _sbx_alu_done
_sbx_op_pos_p:
    ; a > 0 iff (~a & (0 - a)) has bit 63 set
    NOT r11, r17
    LI r12, 0
    SUB r12, r12, r17
    AND r11, r11, r12
    LI r12, 63
    ASR r13, r11, r12
    STR r10, r13, 0
    BR _sbx_alu_done
_sbx_op_and:
    LDR r11, r16, 0
    AND r11, r11, r17
    STR r16, r11, 0
    BR _sbx_alu_done
_sbx_op_or:
    LDR r11, r16, 0
    OR r11, r11, r17
    STR r16, r11, 0
    BR _sbx_alu_done
_sbx_op_xor:
    LDR r11, r16, 0
    XOR r11, r11, r17
    STR r16, r11, 0
    BR _sbx_alu_done
_sbx_op_not:
    NOT r11, r17
    STR r10, r11, 0
    BR _sbx_alu_done
_sbx_op_shl:
    LDR r11, r16, 0
    SHL r11, r11, r17
    STR r16, r11, 0
    BR _sbx_alu_done
_sbx_op_shr_u:
    LDR r11, r16, 0
    SHR r11, r11, r17
    STR r16, r11, 0
_sbx_alu_done:
    LI r1, 13
    POP r18
    POP r17
    POP r16
    RET

    .align 8
_sbx_alu_jt:
    .word _sbx_op_add         ; 0x20
    .word _sbx_op_sub         ; 0x21
    .word _sbx_op_mul         ; 0x22
    .word _sbx_op_div_s       ; 0x23
    .word _sbx_op_rem_s       ; 0x24
    .word _sbx_op_divmod_s    ; 0x25
    .word _sbx_op_neg         ; 0x26
    .word _sbx_op_abs         ; 0x27
    .word _sbx_op_min_s       ; 0x28
    .word _sbx_op_max_s       ; 0x29
    .word _sbx_op_inc         ; 0x2A
    .word _sbx_op_dec         ; 0x2B
    .word _sbx_op_eq          ; 0x2C
    .word _sbx_op_ne          ; 0x2D
    .word _sbx_op_lt_s        ; 0x2E
    .word _sbx_op_le_s        ; 0x2F
    .word _sbx_op_gt_s        ; 0x30
    .word _sbx_op_ge_s        ; 0x31
    .word _sbx_op_lt_u        ; 0x32
    .word _sbx_op_le_u        ; 0x33
    .word _sbx_op_gt_u        ; 0x34
    .word _sbx_op_ge_u        ; 0x35
    .word _sbx_op_zero_p      ; 0x36
    .word _sbx_op_neg_p       ; 0x37
    .word _sbx_op_pos_p       ; 0x38
    .word _sbx_op_and         ; 0x39
    .word _sbx_op_or          ; 0x3A
    .word _sbx_op_xor         ; 0x3B
    .word _sbx_op_not         ; 0x3C
    .word _sbx_op_shl         ; 0x3D
    .word _sbx_op_shr_u       ; 0x3E

; (sbx-loop-step index-addr-fix limit-addr-fix step-addr-fix next-out-fix)
; If step-addr-fix == 0: uses constant step = +1 (for LOOP.NEXT).
; Returns fixnum:
;   24 = TRAP_LOOP_ZERO_STEP
;   25 = TRAP_LOOP_ARITHMETIC_OVERFLOW
;   1  = continue (new index written to next_out)
;   0  = loop finished
_fn_sbx_loop_step:
    FIX.UNTAG r9, r1          ; &index
    LDR r10, r9, 0            ; index (raw i64)
    FIX.UNTAG r9, r2          ; &limit
    LDR r12, r9, 0            ; limit (raw i64)
    FIX.UNTAG r9, r3          ; &step (or 0 => step = 1)
    BR.EQ r9, _sbx_ls_step1
    LDR r11, r9, 0            ; step (raw i64)
    BR.EQ r11, _sbx_ls_zero
    BR _sbx_ls_have_step
_sbx_ls_step1:
    LI r11, 1
_sbx_ls_have_step:
    ; next = index + step; signed overflow iff ((index ^ next) & (step ^ next)) < 0
    ADD r13, r10, r11         ; next
    XOR r14, r10, r13
    XOR r15, r11, r13
    AND r14, r14, r15
    LI r15, 63
    SHR r14, r14, r15
    BR.EQ r14, _sbx_ls_no_ov
    LI r1, 50                 ; tag_fixnum(25 = TRAP_LOOP_ARITHMETIC_OVERFLOW)
    RET
_sbx_ls_zero:
    LI r1, 48                 ; tag_fixnum(24 = TRAP_LOOP_ZERO_STEP)
    RET
_sbx_ls_no_ov:
    ; Store next into next_out
    FIX.UNTAG r9, r4
    STR r9, r13, 0
    ; Continue iff (step > 0 ? next < limit : next > limit)
    SHR r14, r11, r15         ; 1 if step < 0 else 0
    BR.EQ r14, _sbx_ls_pos
    ; step < 0: continue iff limit < next
    MOV r11, r12              ; limit
    MOV r12, r13              ; next
    CALL.DIRECT _sbx_lts_fn   ; r13 = -1 if limit < next else 0
    BR _sbx_ls_ret
_sbx_ls_pos:
    ; step > 0: continue iff next < limit
    MOV r11, r13              ; next
    ; r12 already = limit
    CALL.DIRECT _sbx_lts_fn   ; r13 = -1 if next < limit else 0
_sbx_ls_ret:
    BR.EQ r13, _sbx_ls_done
    LI r1, 2                  ; tag_fixnum(1 = continue)
    RET
_sbx_ls_done:
    LI r1, 0                  ; tag_fixnum(0 = finished)
    RET

; (sbx-poll-cancel) -> T iff SBOX_PAIR.TO_RING head is OP_CANCEL for active REQ_ENTRY.TAG
_fn_sbx_poll_cancel:
    LI32 r9, SBOX_PAIR
    LDR r10, r9, QP_TO_RING
    LDR r11, r10, 0           ; host TAIL
    LDR r12, r9, QP_TO_HEAD_LOC
    EQ r13, r11, r12
    BR.T r13, _sbx_pc_no
    ; Peek slot = TO_RING + 64 + ((head & (to_cap - 1)) << 6)
    LDR r13, r9, QP_TO_CAP
    LI r14, 1
    SUB r13, r13, r14
    AND r13, r12, r13
    LI r14, 6
    SHL r13, r13, r14
    LI r14, 64
    ADD r13, r13, r14
    ADD r13, r10, r13         ; slot addr
    LDR r14, r13, 0           ; HEADER
    ; Check REPLY bit == 0 and op == OP_CANCEL (1)
    LI r15, 16
    SHR r15, r14, r15
    LI r10, 1
    AND r15, r15, r10
    BR.EQ r15, _sbx_pc_is_req
    BR _sbx_pc_no
_sbx_pc_is_req:
    LI32 r15, 0xFFFF
    AND r14, r14, r15
    LI r15, OP_CANCEL
    EQ r15, r14, r15
    BR.NIL r15, _sbx_pc_no
    ; Check TAG matches active REQ_ENTRY[8]
    LDR r14, r13, 8
    LI32 r15, REQ_ENTRY
    LDR r15, r15, 8
    EQ r14, r14, r15
    BR.NIL r14, _sbx_pc_no
    ; Consume cancel entry and return T!
    LI r14, 1
    ADD r12, r12, r14
    STR r9, r12, QP_TO_HEAD_LOC
    LDR r14, r9, QP_TO_HEAD
    STR r14, r12, 0
    LI r1, 13                 ; T
    RET
_sbx_pc_no:
    LI r1, 5                  ; NIL
    RET

; ============================================================================
; Pre-interned symbol table loader
; Copies length-prefixed symbol names from _rt_preintern_table into
; SYM_POOL_BASE and records tag_fixnum(ptr) in SYM_INDEX_BASE[id].
; ============================================================================
_rt_populate_symbols:
    LI32 r9, _rt_preintern_table
    LI32 r10, SYM_POOL_BASE
    LI32 r11, SYM_INDEX_BASE
    LI r12, 0                 ; sym_count
_rt_ps_next:
    LDB r13, r9, 0            ; length byte (0 terminates table)
    BR.EQ r13, _rt_ps_done
    ; Store tag_fixnum(pool_ptr) at SYM_INDEX_BASE[sym_count]
    FIX.TAG r14, r10
    STR r11, r14, 0
    LI r14, 8
    ADD r11, r11, r14
    ; Copy length byte + r13 char bytes into SYM_POOL_BASE
    STB r10, r13, 0
    LI r14, 1
    ADD r9, r9, r14
    ADD r10, r10, r14
    LI r15, 0
_rt_ps_char:
    LDB r14, r9, 0
    STB r10, r14, 0
    LI r14, 1
    ADD r9, r9, r14
    ADD r10, r10, r14
    ADD r15, r15, r14
    EQ r14, r15, r13
    BR.NIL r14, _rt_ps_char
    LI r14, 1
    ADD r12, r12, r14
    BR _rt_ps_next
_rt_ps_done:
    ; Save base count and base pool end as tagged fixnums in SANDBOX_CTX.
    LI32 r9, SANDBOX_CTX
    FIX.TAG r12, r12
    STR r9, r12, SB_SYM_BASE_CNT
    FIX.TAG r10, r10
    STR r9, r10, SB_SYM_BASE_END
    RET

; Pre-interned symbol table (IDs 0..50 in exact order matching eval.lisp):
;   0=quote 1=if 2=cond 3=let 4=let* 5=and 6=or 7=while 8=progn 9=begin
;   10=defun 11=lambda 12=funcall 13=set! 14=setq 15=when 16=unless
;   17=+ 18=- 19=* 20=/ 21=mod 22=rem 23== 24=eq 25=< 26=> 27=<= 28=>=
;   29=null 30=not 31=cons 32=car 33=cdr 34=set-car! 35=set-cdr!
;   36=fixnump 37=consp 38=atom 39=list
;   40=bit-and 41=bit-or 42=bit-xor 43=shl 44=shr
;   45=tile-ready? 46=tile-mem-clear 47=tile-put-byte 48=tile-put-word
;   49=tile-score 50=tile-get-i32
    .align 8
_rt_preintern_table:
    .byte 5, 113, 117, 111, 116, 101                                        ; 0:  quote
    .byte 2, 105, 102                                                       ; 1:  if
    .byte 4, 99, 111, 110, 100                                              ; 2:  cond
    .byte 3, 108, 101, 116                                                  ; 3:  let
    .byte 4, 108, 101, 116, 42                                              ; 4:  let*
    .byte 3, 97, 110, 100                                                   ; 5:  and
    .byte 2, 111, 114                                                       ; 6:  or
    .byte 5, 119, 104, 105, 108, 101                                        ; 7:  while
    .byte 5, 112, 114, 111, 103, 110                                        ; 8:  progn
    .byte 5, 98, 101, 103, 105, 110                                         ; 9:  begin
    .byte 5, 100, 101, 102, 117, 110                                        ; 10: defun
    .byte 6, 108, 97, 109, 98, 100, 97                                      ; 11: lambda
    .byte 7, 102, 117, 110, 99, 97, 108, 108                                ; 12: funcall
    .byte 4, 115, 101, 116, 33                                              ; 13: set!
    .byte 4, 115, 101, 116, 113                                             ; 14: setq
    .byte 4, 119, 104, 101, 110                                             ; 15: when
    .byte 6, 117, 110, 108, 101, 115, 115                                   ; 16: unless
    .byte 1, 43                                                             ; 17: +
    .byte 1, 45                                                             ; 18: -
    .byte 1, 42                                                             ; 19: *
    .byte 1, 47                                                             ; 20: /
    .byte 3, 109, 111, 100                                                  ; 21: mod
    .byte 3, 114, 101, 109                                                  ; 22: rem
    .byte 1, 61                                                             ; 23: =
    .byte 2, 101, 113                                                       ; 24: eq
    .byte 1, 60                                                             ; 25: <
    .byte 1, 62                                                             ; 26: >
    .byte 2, 60, 61                                                         ; 27: <=
    .byte 2, 62, 61                                                         ; 28: >=
    .byte 4, 110, 117, 108, 108                                             ; 29: null
    .byte 3, 110, 111, 116                                                  ; 30: not
    .byte 4, 99, 111, 110, 115                                              ; 31: cons
    .byte 3, 99, 97, 114                                                    ; 32: car
    .byte 3, 99, 100, 114                                                   ; 33: cdr
    .byte 8, 115, 101, 116, 45, 99, 97, 114, 33                             ; 34: set-car!
    .byte 8, 115, 101, 116, 45, 99, 100, 114, 33                            ; 35: set-cdr!
    .byte 7, 102, 105, 120, 110, 117, 109, 112                              ; 36: fixnump
    .byte 5, 99, 111, 110, 115, 112                                         ; 37: consp
    .byte 4, 97, 116, 111, 109                                              ; 38: atom
    .byte 4, 108, 105, 115, 116                                             ; 39: list
    .byte 7, 98, 105, 116, 45, 97, 110, 100                                 ; 40: bit-and
    .byte 6, 98, 105, 116, 45, 111, 114                                     ; 41: bit-or
    .byte 7, 98, 105, 116, 45, 120, 111, 114                                ; 42: bit-xor
    .byte 3, 115, 104, 108                                                  ; 43: shl
    .byte 3, 115, 104, 114                                                  ; 44: shr
    .byte 11, 116, 105, 108, 101, 45, 114, 101, 97, 100, 121, 63            ; 45: tile-ready?
    .byte 14, 116, 105, 108, 101, 45, 109, 101, 109, 45, 99, 108, 101, 97, 114 ; 46: tile-mem-clear
    .byte 13, 116, 105, 108, 101, 45, 112, 117, 116, 45, 98, 121, 116, 101  ; 47: tile-put-byte
    .byte 13, 116, 105, 108, 101, 45, 112, 117, 116, 45, 119, 111, 114, 100 ; 48: tile-put-word
    .byte 10, 116, 105, 108, 101, 45, 115, 99, 111, 114, 101                ; 49: tile-score
    .byte 12, 116, 105, 108, 101, 45, 103, 101, 116, 45, 105, 51, 50        ; 50: tile-get-i32
    .byte 0                                                                 ; terminator
    .align 8
