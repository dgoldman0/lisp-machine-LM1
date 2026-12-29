; SPDX-FileCopyrightText: 2026 Daniel Goldman
; SPDX-License-Identifier: Apache-2.0
;
; LM-1 Bootable Lisp Runtime — Bootstrap, Host-Link Protocol, Trap Recovery,
; Capability Sandbox (TASK_OP_EXEC_CODE), and Service Loop.
;
; Memory map (fits inside 512 KiB, 0x00000..0x80000):
;   [load_base .. image_end)  Runtime code, static tables, Lisp globals
;   0x10000 .. 0x10800        Trap vector table (256 * 8 bytes)
;   0x10800 .. 0x11000        Runtime control state & sandbox recovery context
;   0x11000 .. 0x12000        Supervisor raw stack (4 KiB)
;   0x12000 .. 0x17000        Supervisor tagged stack (20 KiB, sp top 0x16FF8)
;   0x17000 .. 0x1B000        Lisp source input buffer (16 KiB)
;   0x1B000 .. 0x1F000        Interned symbol string pool (16 KiB)
;   0x1F000 .. 0x20000        Symbol pool index (512 * 8 bytes)
;   0x20000 .. 0x24000        Sandbox code object (header + 16368 B code)
;   0x24000 .. 0x26000        User sandbox raw stack (8 KiB)
;   0x26000 .. 0x2C000        User sandbox tagged stack (24 KiB, sp top 0x2BFF8)
;   0x2C000 .. 0x2C200        Staged host args (8 words) & cancel ring
;   0x30000 .. 0x70000        Task nursery arena (256 KiB, reset per request)
;   0x70000 .. 0x80000        User sandbox nursery (64 KiB, reset per EXEC_CODE)

.equ TRAP_TABLE_BASE,    0x10000
.equ RT_STATE_BASE,      0x10800
.equ CTRL_PAIR,          0x10800
.equ TASK_PAIR,          0x10880
.equ TASK_MEM_ADDR,      0x108D0
.equ TASK_MEM_LEN,       0x108D8
.equ REQ_ENTRY,          0x10900
.equ REP_ENTRY,          0x10940
.equ SANDBOX_CTX,        0x10A00

; Offsets within a queue pair struct (CTRL_PAIR / TASK_PAIR)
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

.equ SUP_RSP_BASE,       0x11000
.equ SUP_RSP_LIMIT,      0x12000
.equ SUP_SP_TOP,         0x16FF8
.equ SRC_BUF_BASE,       0x17000
.equ SRC_BUF_MAX,        0x4000
.equ SYM_POOL_BASE,      0x1B000
.equ SYM_INDEX_BASE,     0x1F000
.equ CODE_OBJ_BASE,      0x20000
.equ CODE_BUF_MAX,       0x3FF0
.equ USER_RSP_BASE,      0x24000
.equ USER_RSP_LIMIT,     0x26000
.equ USER_SP_TOP,        0x2BFF8
.equ HOST_ARGS_BASE,     0x2C000
.equ CANCEL_RING_BASE,   0x2C100
.equ CANCEL_RING_SIZE,   16
.equ TASK_NURSERY_BASE,  0x30000
.equ TASK_NURSERY_LIMIT, 0x70000
.equ USER_NURSERY_BASE,  0x70000
.equ USER_NURSERY_LIMIT, 0x80000

; Wire protocol constants
.equ OP_CANCEL,          1
.equ OP_OFFER,           2
.equ CLASS_MANAGED,      1
.equ CLASS_TASK,         3
.equ TASK_OP_EVAL_LISP,  0x100
.equ TASK_OP_EXEC_CODE,  0x101
.equ TASK_OP_PING,       0x102
.equ ST_OK,              0
.equ ST_UNSUPPORTED,     1
.equ ST_CANCELLED,       2
.equ ST_FAILED,          3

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

    ; Clear runtime state region (SANDBOX_CTX, cancel counters).
    LI32 r9, SANDBOX_CTX
    LI r10, 0
    STR r9, r10, SB_MODE
    STR r9, r10, SB_CANCEL_IDX
    STR r9, r10, SB_CANCEL_CNT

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

    ; Check CTL_LINK_STATUS bit 4 (runtime=1 stand-in managed data available).
    CTL.RD r9, CTL_LINK_STATUS
    LI r10, 4
    SHR r9, r9, r10
    LI r10, 1
    AND r9, r9, r10
    BR.EQ r9, _rt_offer_task

    ; Offer CLASS_MANAGED = 1, ver = 1 (TAG = 1, entries = 8, heap = 0x10000).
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
    STR r9, r10, 56           ; ARG1 = 8 entries

    LI32 r1, CTRL_PAIR
    LI32 r2, REP_ENTRY
    CALL.DIRECT _rt_queue_send

    ; Wait for TAG == 1 reply on control queue.
    LI r1, 1
    CALL.DIRECT _rt_wait_ctrl_reply
    ; r1 = status, r2 = IN_ADDR (grant record address)
    BR.EQ r1, _rt_managed_ok
    BR _rt_offer_task
_rt_managed_ok:
    ; Hand Class-1 grant record address to managed.cpp stand-in.
    CTL.WR r2, CTL_MANAGED_GRANT

_rt_offer_task:
    ; Offer CLASS_TASK = 3, ver = 1 (TAG = 2, entries = 8, working mem = 16384).
    LI32 r9, REP_ENTRY
    LI r10, OP_OFFER
    STR r9, r10, 0
    LI r10, 2
    STR r9, r10, 8            ; TAG = 2
    LI r10, 0
    STR r9, r10, 16           ; IN_ADDR = 0
    STR r9, r10, 24           ; IN_LEN = 0
    STR r9, r10, 32           ; OUT_ADDR = 0
    LI32 r10, 16384
    STR r9, r10, 40           ; OUT_LEN = 16384 working memory bytes
    LI r10, 1
    LI r11, 32
    SHL r10, r10, r11
    LI r11, CLASS_TASK
    OR r10, r10, r11
    STR r9, r10, 48           ; ARG0 = (1 << 32) | 3
    LI r10, 8
    STR r9, r10, 56           ; ARG1 = 8 entries

    LI32 r1, CTRL_PAIR
    LI32 r2, REP_ENTRY
    CALL.DIRECT _rt_queue_send

    ; Wait for TAG == 2 reply on control queue.
    LI r1, 2
    CALL.DIRECT _rt_wait_ctrl_reply
    ; r1 = status, r2 = IN_ADDR (64-byte GRANT record)
    BR.EQ r1, _rt_task_grant_ok
    BR _rt_halt

_rt_task_grant_ok:
    ; Parse GRANT record at r2: +0x00..+0x28 = TASK_PAIR, +0x30 = MEM_ADDR, +0x38 = MEM_LEN.
    MOV r17, r2
    MOV r1, r17
    LI32 r2, TASK_PAIR
    CALL.DIRECT _rt_read_pair
    LDR r9, r17, 48
    LI32 r10, TASK_MEM_ADDR
    STR r10, r9, 0
    LDR r9, r17, 56
    LI32 r10, TASK_MEM_LEN
    STR r10, r9, 0

; ============================================================================
; Main service loop
; ============================================================================
_rt_service_loop:
    ; Check stop_req (CTL_LINK_STATUS bit 1).
    CTL.RD r9, CTL_LINK_STATUS
    LI r10, 2
    AND r9, r9, r10
    BR.EQ r9, _rt_check_task_queue
    BR _rt_wait_doorbell

_rt_check_task_queue:
    ; Try to take one entry from TASK_PAIR.
    LI32 r1, TASK_PAIR
    LI32 r2, REQ_ENTRY
    CALL.DIRECT _rt_queue_try_take
    BR.EQ r1, _rt_check_ctrl_idle
    ; Got an entry in REQ_ENTRY -> handle it and immediately check for more.
    CALL.DIRECT _rt_handle_task_entry
    BR _rt_service_loop

_rt_check_ctrl_idle:
    ; Also drain any stray requests on CTRL_PAIR (reply UNSUPPORTED).
    LI32 r1, CTRL_PAIR
    LI32 r2, REQ_ENTRY
    CALL.DIRECT _rt_queue_try_take
    BR.EQ r1, _rt_drain_q0
    LI32 r9, REQ_ENTRY
    LDR r10, r9, 0
    ; Ignore replies and CANCEL
    LI r11, 16
    SHR r11, r10, r11
    LI r12, 1
    AND r11, r11, r12
    BR.EQ r11, _rt_ctrl_non_reply
    BR _rt_service_loop
_rt_ctrl_non_reply:
    LI32 r11, 0xFFFF
    AND r10, r10, r11
    LI r11, OP_CANCEL
    EQ r11, r10, r11
    BR.T r11, _rt_service_loop
    ; Reply UNSUPPORTED on CTRL_PAIR
    LI32 r1, CTRL_PAIR
    LI r2, ST_UNSUPPORTED
    LI r3, 0
    LI r4, 0
    CALL.DIRECT _rt_send_reply
    BR _rt_service_loop

_rt_drain_q0:
    ; Drain any already-queued doorbells from Q0, then re-check TASK_PAIR
    ; once before blocking in RECV (eliminates missed/spurious wakeups).
    LI r9, 0                  ; queue descriptor tag_fixnum(0) = 0
_rt_drain_q0_loop:
    TRY.RECV r10, r11, r9
    BR.T r11, _rt_drain_q0_loop
    ; Re-check TASK_PAIR once after draining Q0.
    LI32 r1, TASK_PAIR
    LI32 r2, REQ_ENTRY
    CALL.DIRECT _rt_queue_try_take
    BR.EQ r1, _rt_wait_doorbell
    CALL.DIRECT _rt_handle_task_entry
    BR _rt_service_loop

_rt_wait_doorbell:
    LI r9, 0                  ; Q0 descriptor = tag_fixnum(0) = 0
    RECV r10, r9              ; blocks cleanly until MegaPad rings
    BR _rt_service_loop

_rt_halt:
    HALT

; ============================================================================
; Handle one task work queue entry (in REQ_ENTRY)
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

    ; Mode 1 = EXEC_CODE, Mode 2 = EVAL_LISP.
    LI r14, 1
    EQ r15, r13, r14
    BR.T r15, _trap_to_exec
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

; _rt_queue_send(r1 = pair struct, r2 = 64-byte src buf)
_rt_queue_send:
    LDR r9, r1, QP_FROM_TAIL_LOC
    LDR r10, r1, QP_FROM_CAP
_rt_qs_check_room:
    LDR r11, r1, QP_FROM_HEAD_CACHE
    SUB r12, r9, r11
    SUB r13, r12, r10         ; < 0 iff (tail - head) < cap
    LI r14, 63
    SHR r13, r13, r14
    BR.EQ r13, _rt_qs_refresh_head
    BR _rt_qs_write
_rt_qs_refresh_head:
    LDR r11, r1, QP_FROM_HEAD
    LDR r11, r11, 0           ; re-read host FROM_HEAD
    STR r1, r11, QP_FROM_HEAD_CACHE
    SUB r12, r9, r11
    SUB r13, r12, r10
    LI r14, 63
    SHR r13, r13, r14
    BR.EQ r13, _rt_qs_wait
    BR _rt_qs_write
_rt_qs_wait:
    LI r13, 0                 ; wait on Q0 doorbell for space
    RECV r14, r13
    BR _rt_qs_refresh_head
_rt_qs_write:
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
    ; Ring NOTIFY core via SEND to Q1 (queue descriptor = tag_fixnum(1) = 2).
    LDR r13, r1, QP_NOTIFY
    FIX.TAG r13, r13
    LI r14, 2                 ; tag_fixnum(1) = tile 0, queue 1
    SEND r14, r13
    RET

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

; _rt_wait_ctrl_reply(r1 = expected_tag) -> r1 = status, r2 = IN_ADDR
_rt_wait_ctrl_reply:
    PUSH r18
    MOV r18, r1               ; expected tag
_rt_wcr_loop:
    LI32 r1, CTRL_PAIR
    LI32 r2, REQ_ENTRY
    CALL.DIRECT _rt_queue_try_take
    BR.EQ r1, _rt_wcr_wait
    LI32 r9, REQ_ENTRY
    LDR r10, r9, 0            ; HEADER
    ; Check REPLY bit (bit 16)
    LI r11, 16
    SHR r11, r10, r11
    LI r12, 1
    AND r11, r11, r12
    BR.EQ r11, _rt_wcr_non_reply
    LDR r11, r9, 8            ; TAG
    EQ r12, r11, r18
    BR.NIL r12, _rt_wcr_loop
    ; Matched reply!
    LI r11, 32
    SHR r1, r10, r11          ; status
    LDR r2, r9, 16            ; IN_ADDR
    POP r18
    RET
_rt_wcr_non_reply:
    LI32 r11, 0xFFFF
    AND r10, r10, r11
    LI r11, OP_CANCEL
    EQ r12, r10, r11
    BR.T r12, _rt_wcr_loop
    LI32 r1, CTRL_PAIR
    LI r2, ST_UNSUPPORTED
    LI r3, 0
    LI r4, 0
    CALL.DIRECT _rt_send_reply
    BR _rt_wcr_loop
_rt_wcr_wait:
    LI r9, 0                  ; Q0 descriptor
    RECV r10, r9
    BR _rt_wcr_loop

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

; Pre-interned symbol table (IDs 0..39 in exact order matching eval.lisp):
;   0=quote 1=if 2=cond 3=let 4=let* 5=and 6=or 7=while 8=progn 9=begin
;   10=defun 11=lambda 12=funcall 13=set! 14=setq 15=when 16=unless
;   17=+ 18=- 19=* 20=/ 21=mod 22=rem 23== 24=eq 25=< 26=> 27=<= 28=>=
;   29=null 30=not 31=cons 32=car 33=cdr 34=set-car! 35=set-cdr!
;   36=fixnump 37=consp 38=atom 39=list
    .align 8
_rt_preintern_table:
    .byte 5, 113, 117, 111, 116, 101                    ; 0:  quote
    .byte 2, 105, 102                                   ; 1:  if
    .byte 4, 99, 111, 110, 100                          ; 2:  cond
    .byte 3, 108, 101, 116                              ; 3:  let
    .byte 4, 108, 101, 116, 42                          ; 4:  let*
    .byte 3, 97, 110, 100                               ; 5:  and
    .byte 2, 111, 114                                   ; 6:  or
    .byte 5, 119, 104, 105, 108, 101                    ; 7:  while
    .byte 5, 112, 114, 111, 103, 110                    ; 8:  progn
    .byte 5, 98, 101, 103, 105, 110                     ; 9:  begin
    .byte 5, 100, 101, 102, 117, 110                    ; 10: defun
    .byte 6, 108, 97, 109, 98, 100, 97                  ; 11: lambda
    .byte 7, 102, 117, 110, 99, 97, 108, 108            ; 12: funcall
    .byte 4, 115, 101, 116, 33                          ; 13: set!
    .byte 4, 115, 101, 116, 113                         ; 14: setq
    .byte 4, 119, 104, 101, 110                         ; 15: when
    .byte 6, 117, 110, 108, 101, 115, 115               ; 16: unless
    .byte 1, 43                                         ; 17: +
    .byte 1, 45                                         ; 18: -
    .byte 1, 42                                         ; 19: *
    .byte 1, 47                                         ; 20: /
    .byte 3, 109, 111, 100                              ; 21: mod
    .byte 3, 114, 101, 109                              ; 22: rem
    .byte 1, 61                                         ; 23: =
    .byte 2, 101, 113                                   ; 24: eq
    .byte 1, 60                                         ; 25: <
    .byte 1, 62                                         ; 26: >
    .byte 2, 60, 61                                     ; 27: <=
    .byte 2, 62, 61                                     ; 28: >=
    .byte 4, 110, 117, 108, 108                         ; 29: null
    .byte 3, 110, 111, 116                              ; 30: not
    .byte 4, 99, 111, 110, 115                          ; 31: cons
    .byte 3, 99, 97, 114                                ; 32: car
    .byte 3, 99, 100, 114                               ; 33: cdr
    .byte 8, 115, 101, 116, 45, 99, 97, 114, 33         ; 34: set-car!
    .byte 8, 115, 101, 116, 45, 99, 100, 114, 33        ; 35: set-cdr!
    .byte 7, 102, 105, 120, 110, 117, 109, 112          ; 36: fixnump
    .byte 5, 99, 111, 110, 115, 112                     ; 37: consp
    .byte 4, 97, 116, 111, 109                          ; 38: atom
    .byte 4, 108, 105, 115, 116                         ; 39: list
    .byte 0                                             ; terminator
    .align 8
