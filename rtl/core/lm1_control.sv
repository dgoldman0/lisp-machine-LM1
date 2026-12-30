// SPDX-FileCopyrightText: 2026 Daniel Goldman
// SPDX-License-Identifier: Apache-2.0
// ============================================================================
// LM-1 Control Unit — Multi-Cycle FSM
//
// Orchestrates the fetch-decode-execute cycle for the LM-1 processor.
// Multi-cycle design: each instruction takes 2+ cycles.
//
// Architecture:
//   - All state register updates in a single always_ff block
//   - All next-state / output computation in a single always_comb
//   - Bridge via *_nxt signals: comb computes, ff latches
// ============================================================================
module lm1_control
    import lm1_pkg::*;
(
    input  logic                clk,
    input  logic                rst_n,

    // -- Decoded instruction (from decoder, active one cycle after ifetch) --
    input  decoded_t            dec_in,
    input  logic [XLEN-1:0]    imm_sext_in,

    // -- Register-file ports --
    input  logic [XLEN-1:0]    rf_rd1_data,   // read port 1 data
    input  logic [XLEN-1:0]    rf_rd2_data,   // read port 2 data
    output logic                rf_we,
    output logic [FULL_REG_W-1:0] rf_w_addr,
    output logic [XLEN-1:0]    rf_w_data,
    output logic [FULL_REG_W-1:0] rf_rd1_addr,  // read port 1 address
    output logic [FULL_REG_W-1:0] rf_rd2_addr,  // read port 2 address

    // -- ALU interface --
    output opcode_t             alu_op,
    output logic [FUNC_W-1:0]  alu_func,
    output logic [XLEN-1:0]    alu_a,
    output logic [XLEN-1:0]    alu_b,
    output logic                alu_start,
    input  logic [XLEN-1:0]    alu_result,
    input  logic                alu_valid,
    input  logic                alu_trap,
    input  logic [7:0]         alu_trap_code,

    // -- Branch unit interface --
    output logic [XLEN-1:0]    br_pc,
    output logic [XLEN-1:0]    br_val,
    output logic [REG_IDX_W-1:0] br_cond,
    output logic [IMM16_W-1:0] br_offset,
    output logic                br_is_br,
    output logic                br_is_cond,
    input  logic [XLEN-1:0]    br_target,
    input  logic                br_taken,

    // -- LSU interface --
    // A request is taken when lsu_ready is high with it; its answer comes
    // with lsu_valid in a later cycle, which the waiting states take
    // (lsu_take).  lsu_remote: the running thread's access is in flight at
    // the cluster; lsu_answered: threads whose cluster answer has come.
    output logic                lsu_req,
    output logic [3:0]         lsu_op,
    output logic [XLEN-1:0]    lsu_addr,
    output logic [XLEN-1:0]    lsu_wdata,
    output logic [XLEN-1:0]    lsu_cmp,           // CAS.TAGGED's expected value
    output logic [THREAD_IDX_W-1:0] lsu_thread,   // the thread the access is for
    input  logic                lsu_ready,
    input  logic                lsu_valid,
    input  logic [XLEN-1:0]    lsu_rdata,
    input  logic [ILEN-1:0]    lsu_inst,
    output logic                lsu_take,
    input  logic                lsu_remote,
    input  logic [NUM_THREADS-1:0] lsu_answered,

    // -- Header template table --
    output logic [7:0]         tmpl_rd_idx,
    input  logic [XLEN-1:0]    tmpl_rd_data,
    output logic                tmpl_wr_en,
    output logic [7:0]         tmpl_wr_idx,
    output logic [XLEN-1:0]    tmpl_wr_data,

    // -- IC table --
    output logic [XLEN-1:0]    ic_lu_pc,
    output logic [31:0]        ic_lu_shape,
    output logic                ic_lu_valid,
    input  logic [XLEN-1:0]    ic_hit_target,
    input  logic                ic_hit,
    output logic                ic_inst_valid,
    output logic [XLEN-1:0]    ic_inst_pc,
    output logic [31:0]        ic_inst_shape,
    output logic [XLEN-1:0]    ic_inst_target,

    // -- Message queue interface (the tile's 4 hardware queues) --
    output logic                mq_wr_en,
    output logic [1:0]         mq_wr_id,         // which queue
    output logic [XLEN-1:0]    mq_wr_data,
    input  logic                mq_wr_ready,      // a word written now is taken
    input  logic                mq_wr_full,       // the queue is full
    output logic                mq_rd_en,
    output logic [1:0]         mq_rd_id,         // which queue
    input  logic [XLEN-1:0]    mq_rd_data,
    input  logic                mq_rd_valid,      // a word read now is taken
    input  logic                mq_rd_empty,      // the queue is empty

    // -- Remote queue port: a queue of another tile --
    // Driven from registers alone while SEND or RECV waits for it.  The
    // answer comes with rmq_ack, in the same cycle or later: rmq_ok means
    // the word was taken (SEND) or popped into rmq_rdata (RECV), and
    // rmq_noroute that no route reaches the tile; with neither, the queue
    // was full or empty.
    output logic                rmq_req,
    output logic                rmq_write,        // 1 = SEND, 0 = RECV / TRY.RECV
    output logic [XLEN-1:0]    rmq_tile,
    output logic [1:0]         rmq_queue,
    output logic [XLEN-1:0]    rmq_wdata,
    input  logic                rmq_ack,
    input  logic                rmq_ok,
    input  logic                rmq_noroute,
    input  logic [XLEN-1:0]    rmq_rdata,

    // -- GC engine command interface --
    output logic                gc_cmd_valid,
    output logic [3:0]         gc_cmd_op,
    output logic [XLEN-1:0]    gc_cmd_arg0,      // region base / pointer list base
    output logic [XLEN-1:0]    gc_cmd_arg1,      // region size / dest base
    output logic [XLEN-1:0]    gc_cmd_arg2,      // copy: region size (from rd)
    input  logic                gc_cmd_ready,     // engine accepts command
    input  logic                gc_engine_busy,   // any engine currently active

    // -- Scanner result FIFO (cluster → CPU) --
    input  logic [7:0]          scan_fifo_count,
    input  logic [XLEN-1:0]    scan_fifo_head_obj,
    input  logic [15:0]         scan_fifo_head_field,
    input  logic [XLEN-1:0]    scan_fifo_head_ref,
    output logic                scan_fifo_pop,     // pulse to pop head entry

    // -- Performance counter read port --
    output logic [4:0]         ctr_id,
    input  logic [XLEN-1:0]    ctr_value,

    // -- Config --
    input  logic [XLEN-1:0]    cfg_tile_id,

    // -- Status --
    output logic                halted,
    output logic [XLEN-1:0]    pc_out,
    output logic [XLEN-1:0]    cycle_count,     // the core's clocks since reset

    // -- Performance counter increment strobes --
    output logic                ctr_alloc_inc,
    output logic [XLEN-1:0]    ctr_alloc_bytes_inc,
    output logic                ctr_barrier_fire_inc,
    output logic                ctr_barrier_filt_inc,
    output logic                ctr_ic_hit_inc,
    output logic                ctr_ic_miss_inc,
    output logic                ctr_nursery_ovf_inc,
    output logic                ctr_mem_stall_inc,

    // -- I-Cache fetch interface --
    output logic                icache_fetch_req,
    output logic [XLEN-1:0]    icache_fetch_addr,
    output logic                icache_inval,
    input  logic                icache_fetch_valid,
    input  logic [ILEN-1:0]    icache_fetch_inst,

    // -- Instruction latch control (for CPU inst_latched) --
    output logic                inst_latch_en,
    output logic [ILEN-1:0]    inst_latch_data
);

    // ---------------------------------------------------------------
    // LSU operation codes (must match lm1_lsu)
    // ---------------------------------------------------------------
    localparam logic [3:0] LSU_NONE    = 4'd0,
                           LSU_IFETCH  = 4'd1,
                           LSU_LOAD64  = 4'd2,
                           LSU_STORE64 = 4'd3,
                           LSU_LOAD32  = 4'd4,
                           LSU_LOAD_BYTE  = 4'd5,
                           LSU_STORE_BYTE = 4'd6,
                           LSU_LOAD_HALF  = 4'd7,
                           LSU_STORE_HALF = 4'd8,
                           LSU_LOAD_WORD  = 4'd9,
                           LSU_STORE_WORD = 4'd10,
                           LSU_CAS        = 4'd11,
                           LSU_FAA        = 4'd12;

    // ---------------------------------------------------------------
    // FSM states
    // ---------------------------------------------------------------
    typedef enum logic [6:0] {
        S_RESET,
        S_FETCH,
        S_FETCH_WAIT,
        S_DECODE,
        S_EXECUTE,
        S_ALU_WAIT,
        S_MEM,
        S_MEM_WAIT,
        S_FIELD_MEM,
        S_FIELD_WAIT,
        S_PUSH_FRAME_0,
        S_PUSH_FRAME_W0,
        S_PUSH_FRAME_1,
        S_PUSH_FRAME_W1,
        S_PUSH_FRAME_2,
        S_POP_FRAME_0,
        S_POP_FRAME_W0,
        S_POP_FRAME_LD_LR,
        S_POP_FRAME_1,
        S_POP_FRAME_W1,
        S_POP_FRAME_2,
        S_MULTI_ITER,
        S_MULTI_PUSH,
        S_MULTI_POP_WAIT,
        S_MULTI_SP_WR,
        S_ALLOC_HDR,
        S_ALLOC_HDR_W,
        S_ALLOC_HDR2,
        S_ALLOC_HDR2_W,
        S_ALLOC_ZERO,
        S_ALLOC_ZERO_W,
        S_ALLOC_INIT,
        S_ALLOC_INIT_W,
        S_ALLOC_INIT2,
        S_ALLOC_INIT2_W,
        S_ALLOC_RD_CDR,
        S_ALLOC_DONE,
        S_HDR_READ,
        S_HDR_WAIT,
        S_CLOS_CODE_RD,
        S_CLOS_CODE_WAIT,
        S_IC_DISPATCH,
        S_CAP_DESC_RD,
        S_CAP_DESC_WAIT,
        S_CAP_UNWRAP_RD,
        S_CAP_UNWRAP_WAIT,
        S_CAP_TYPE_RD,
        S_CAP_TYPE_WAIT,
        S_CAP_OBJLEN_RD,
        S_CAP_OBJLEN_WAIT,
        S_CAP_ALLOC_CHK,
        S_CAP_ALLOC_WR,
        S_CAP_ALLOC_WAIT,
        S_BARRIER_CHECK,
        S_BARRIER_MARK,
        S_BARRIER_MARK_W,
        S_SEND_WAIT,        // SEND waits for a busy or remote queue
        S_RECV_WAIT,        // RECV / TRY.RECV wait for a busy or remote queue
        S_TRY_RECV_WB,
        S_ENQ_WAIT,
        S_FENCE_GC,
        S_TRAP_LOOKUP,
        S_TRAP_WAIT,
        S_HALTED,
        S_IDLE              // every active thread waits on the cluster
    } state_t;

    // ---------------------------------------------------------------
    // State registers
    // ---------------------------------------------------------------
    state_t          state;
    logic [XLEN-1:0] pc;
    logic [XLEN-1:0] cyc;               // CYCLE: every clock since reset

    // --- FGMT: 4 hardware threads ---
    logic [THREAD_IDX_W-1:0] cur_thread;     // currently active thread (0..3)
    logic [XLEN-1:0] thread_pc    [0:NUM_THREADS-1];  // per-thread PC
    logic [NUM_THREADS-1:0] thread_active;   // which threads are active (not halted)
    // INSTRET: the instructions each thread has retired.  An instruction
    // retires in the state that sets retire, once it has done its work: a
    // fault, and a RECV that ends its turn waiting, retire nothing.
    logic [XLEN-1:0] instret      [0:NUM_THREADS-1];

    // Helper: build banked register address from thread + reg index
    function automatic logic [FULL_REG_W-1:0] banked_addr(
        logic [THREAD_IDX_W-1:0] tid,
        logic [REG_IDX_W-1:0]    ridx
    );
        return {tid, ridx};
    endfunction

    decoded_t        dr;                 // latched instruction
    logic [XLEN-1:0] imm_r;             // latched sign-extended immediate

    logic [XLEN-1:0] opa, opb, opc;     // latched regs[rd], regs[rs1], regs[rs2]

    logic [XLEN-1:0] ta;                // temp address
    logic [XLEN-1:0] td;                // temp data / return addr
    logic [XLEN-1:0] tt;                // temp target
    logic [7:0]      tc;                // temp trap code
    logic [XLEN-1:0] th;                // temp header

    logic [15:0]     mm;                // multi mask
    logic [4:0]      mi;                // multi index
    logic [4:0]      mb;                // multi base
    logic            mdir;              // 0=push, 1=pop

    logic [XLEN-1:0] aa;                // alloc base address
    logic [47:0]     anw;               // alloc n_words (up to 48-bit extended)
    logic [47:0]     acnt;              // alloc zero-fill counter: payload words left
    logic            acon;              // alloc is_cons
    logic            aext;              // alloc uses 2-word extended header

    // Capability descriptor / read-only propagation scratchpad
    logic [XLEN-1:0] cap_target;
    logic [XLEN-1:0] cap_base;
    logic [XLEN-1:0] cap_len;
    logic [XLEN-1:0] cap_w4;
    logic            cap_ro;            // 1: apply read-only propagation on load
    logic [2:0]      cap_step;          // multi-word descriptor read/write step

    // Each thread's trap state (spec/03-core.md section 6.1): its trap
    // table, the PC and cause its last trap saved, and whether it runs a
    // handler.  trap_tbl, trap_pc, trap_cause and in_trap are the running
    // thread's.
    logic [XLEN-1:0] thr_trap_tbl   [0:NUM_THREADS-1];
    logic [XLEN-1:0] thr_trap_pc    [0:NUM_THREADS-1];
    logic [7:0]      thr_trap_cause [0:NUM_THREADS-1];
    logic [NUM_THREADS-1:0] thr_in_trap;
    logic [XLEN-1:0] trap_tbl, trap_pc;
    logic [7:0]      trap_cause;
    logic            in_trap;
    assign trap_tbl   = thr_trap_tbl[cur_thread];
    assign trap_pc    = thr_trap_pc[cur_thread];
    assign trap_cause = thr_trap_cause[cur_thread];
    assign in_trap    = thr_in_trap[cur_thread];

    // Rev 0.2 per-thread privilege, RAW_MASK, and untraced raw stack state
    logic [NUM_THREADS-1:0] thr_priv_mode;
    logic [NUM_THREADS-1:0] thr_saved_priv_mode;
    logic [31:0]            thr_raw_mask        [0:NUM_THREADS-1];
    logic [XLEN-1:0]        thr_rsp             [0:NUM_THREADS-1];
    logic [XLEN-1:0]        thr_rsp_base        [0:NUM_THREADS-1];
    logic [XLEN-1:0]        thr_rsp_limit       [0:NUM_THREADS-1];
    logic [XLEN-1:0]        thr_thread_arg      [0:NUM_THREADS-1];

    logic            priv_mode, saved_priv_mode;
    logic [31:0]     raw_mask;
    logic [XLEN-1:0] rsp, rsp_base, rsp_limit;
    assign priv_mode       = thr_priv_mode[cur_thread];
    assign saved_priv_mode = thr_saved_priv_mode[cur_thread];
    assign raw_mask        = thr_raw_mask[cur_thread];
    assign rsp             = thr_rsp[cur_thread];
    assign rsp_base        = thr_rsp_base[cur_thread];
    assign rsp_limit       = thr_rsp_limit[cur_thread];

    // ---------------------------------------------------------------
    // Threads waiting on the cluster (spec/03-core.md section 4.2)
    //
    // A thread whose access waits on the cluster's answer parks when
    // another thread can take the core: its instruction's state goes into
    // parked_ctx, and the core runs the next ready thread.  A parked thread
    // is ready again once the LSU holds its answer, and the core resumes it
    // in the waiting state it parked in.
    // ---------------------------------------------------------------
    typedef struct packed {
        state_t          state;
        logic [XLEN-1:0] pc;
        decoded_t        dr;
        logic [XLEN-1:0] imm, opa, opb, opc, ta, td, tt, th, aa;
        logic [XLEN-1:0] cap_target, cap_base, cap_len, cap_w4;
        logic [7:0]      tc;
        logic [15:0]     mm;
        logic [47:0]     anw, acnt;
        logic [4:0]      mi, mb;
        logic [2:0]      cap_step;
        logic            mdir, acon, aext, cap_ro;
    } inflight_t;

    inflight_t              parked_ctx [0:NUM_THREADS-1];
    logic [NUM_THREADS-1:0] parked;

    // Barrier configuration registers (set via system traps)
    logic [XLEN-1:0] card_table_base;
    logic [5:0]      card_shift;       // log2(card_size), default=6 → 64B cards
    logic [XLEN-1:0] gen_boundary;     // addrs < gen_boundary are nursery (Gen 0)
    logic [XLEN-1:0] queue_base;       // message-queue base address

    // ---------------------------------------------------------------
    // Next-state signals (all computed in always_comb)
    // ---------------------------------------------------------------
    state_t          ns;
    logic [XLEN-1:0] pc_n;
    logic            retire;            // the current thread's instruction retires

    decoded_t        dr_n;
    logic [XLEN-1:0] imm_n;
    logic [XLEN-1:0] opa_n, opb_n, opc_n;
    logic [XLEN-1:0] ta_n, td_n, tt_n, th_n;
    logic [7:0]      tc_n;
    logic [15:0]     mm_n;
    logic [4:0]      mi_n, mb_n;
    logic            mdir_n;
    logic [XLEN-1:0] aa_n;
    logic [47:0]     anw_n;
    logic [47:0]     acnt_n;
    logic            acon_n;
    logic            aext_n;
    logic [XLEN-1:0] cap_target_n, cap_base_n, cap_len_n, cap_w4_n;
    logic            cap_ro_n;
    logic [2:0]      cap_step_n;
    logic [XLEN-1:0] trap_tbl_n, trap_pc_n;
    logic [7:0]      trap_cause_n;
    logic            in_trap_n;
    logic            priv_mode_n, saved_priv_mode_n;
    logic [31:0]     raw_mask_n;
    logic [XLEN-1:0] rsp_n, rsp_base_n, rsp_limit_n;
    logic                    thread_arg_we;
    logic [THREAD_IDX_W-1:0] thread_arg_idx;
    logic [XLEN-1:0]         thread_arg_wdata;

    logic [XLEN-1:0] card_table_base_n;
    logic [5:0]      card_shift_n;
    logic [XLEN-1:0] gen_boundary_n;
    logic [XLEN-1:0] queue_base_n;

    // ---------------------------------------------------------------
    // Outputs
    // ---------------------------------------------------------------
    assign halted      = (state == S_HALTED) && (thread_active == '0);
    assign pc_out      = pc;
    assign cycle_count = cyc;

    // ---------------------------------------------------------------
    // Scheduling
    //
    // A thread is ready when it is active and not parked, or parked with its
    // answer in hand.  The core moves to another thread at four points: when
    // an instruction ends (round-robin among the ready threads), when the
    // running thread parks, when it halts, and when the core idles and a
    // thread becomes ready.  START_THREAD starts a halted thread.
    // ---------------------------------------------------------------
    logic [NUM_THREADS-1:0]  ready;
    assign ready = thread_active & (~parked | lsu_answered);

    // The first ready thread after the running one, in round-robin order
    logic [THREAD_IDX_W-1:0] other_t;
    logic                    other_found;
    always_comb begin
        other_found = 1'b0;
        other_t     = cur_thread;
        for (int i = 1; i < NUM_THREADS; i++) begin
            automatic logic [THREAD_IDX_W-1:0] c = THREAD_IDX_W'(int'(cur_thread) + i);
            if (!other_found && ready[c]) begin
                other_found = 1'b1;
                other_t     = c;
            end
        end
    end

    logic park, boundary, halting, others_active;
    logic switch_en;
    logic [THREAD_IDX_W-1:0] switch_to;
    // START_THREAD's request, from S_EXECUTE
    logic                    start_en;
    logic [THREAD_IDX_W-1:0] start_t;
    logic [XLEN-1:0]         start_pc;

    assign park          = lsu_wait(state) && lsu_remote && !lsu_valid && other_found;
    assign boundary      = (ns == S_FETCH) && (state != S_FETCH) &&
                           (state != S_FETCH_WAIT) && (state != S_RESET);
    assign halting       = (ns == S_HALTED) && (state != S_HALTED);
    assign others_active = |(thread_active & ~(NUM_THREADS'(1) << cur_thread));
    assign switch_en     = other_found && (park || boundary || halting || state == S_IDLE);
    assign switch_to     = other_t;

    // ---------------------------------------------------------------
    // Queue descriptors (spec/02-isa.md § 8)
    //
    // A descriptor is a fixnum, and a word that is not one traps
    // TRAP_NOT_FIXNUM.  Its value's low two bits pick the queue and the
    // rest, value / 4, the tile; a negative value names no tile and traps
    // TRAP_NO_ROUTE.  qd_value returns a fixnum descriptor's value.
    // ---------------------------------------------------------------
    function automatic logic [XLEN-1:0] qd_value(logic [XLEN-1:0] d);
        return $signed(d) >>> 1;
    endfunction

    // ---------------------------------------------------------------
    // Reserved encodings (spec/07-encoding.md § 2)
    //
    // A value of a selecting field that names no instruction: a func,
    // cond, bank, sub-code, or car/cdr or halt/nop selector the spec does
    // not assign.  S_EXECUTE traps TRAP_UNIMPLEMENTED on one before the
    // instruction does anything, as it does on an opcode no instruction
    // has and on a system trap code no system trap has.
    // ---------------------------------------------------------------
    function automatic logic reserved_encoding(decoded_t d);
        case (d.opcode)
            OP_ARITH_FIX:   return d.func > FUNC_DIV_FIX;
            OP_CMP_TAGGED:  return d.func > FUNC_EQ;
            OP_FIX_CONV:    return d.func > FUNC_MOV;
            OP_CTL_RD,
            OP_CTL_WR:      return d.imm16 > CTL_MAX_IMPL;
            OP_LD_CAR_CDR:  return d.imm16 > 16'd1;
            OP_ST_CAR_CDR:  return d.rs2 > 5'd1;
            OP_CAP:         return d.func > FUNC_UNSEAL;
            OP_FAA_FENCE:   return d.func != 5'd0 && d.func != FUNC_FENCE_GC;
            OP_ENQ_COMPACT: return d.imm16 > FUNC_AWAIT_ENGINE;
            OP_ARITH_RAW:   return d.func > FUNC_MOD;
            OP_BITWISE:     return d.func > FUNC_NOT;
            OP_BR_COND:     return d.rs1 > BR_EQ_Z;
            OP_PUSH_POP:    return d.func > FUNC_POP_RAW;
            OP_PUSH_MULTI,
            OP_POP_MULTI:   return d.rd > 5'd1;       // two banks of 16
            OP_ERET:        return d.func > FUNC_ERET_NEXT;
            OP_SYS_INFO:    return d.rs1 > SYS_INSTRET;
            OP_HALT_NOP:    return d.rd > SEL_NOP;
            default:        return 1'b0;
        endcase
    endfunction

    // The states that wait for the LSU's answer to a request issued in the
    // state before them.
    function automatic logic lsu_wait(state_t s);
        case (s)
            S_FETCH_WAIT, S_MEM_WAIT, S_FIELD_WAIT, S_BARRIER_MARK_W,
            S_PUSH_FRAME_W0, S_PUSH_FRAME_W1, S_POP_FRAME_W0, S_POP_FRAME_1,
            S_MULTI_PUSH, S_MULTI_POP_WAIT, S_ALLOC_HDR_W, S_ALLOC_HDR2_W,
            S_ALLOC_ZERO_W, S_ALLOC_INIT_W, S_ALLOC_INIT2_W, S_HDR_WAIT,
            S_CLOS_CODE_WAIT, S_CAP_DESC_WAIT, S_CAP_UNWRAP_WAIT,
            S_CAP_TYPE_WAIT, S_CAP_OBJLEN_WAIT, S_CAP_ALLOC_WAIT,
            S_TRAP_WAIT:                    return 1'b1;
            default:                        return 1'b0;
        endcase
    endfunction

    // While SEND or RECV waits on another tile's queue, ta holds the tile,
    // tt[1:0] the queue and td SEND's value.
    assign rmq_req   = ((state == S_SEND_WAIT) || (state == S_RECV_WAIT)) &&
                       (ta != cfg_tile_id);
    assign rmq_write = (state == S_SEND_WAIT);
    assign rmq_tile  = ta;
    assign rmq_queue = tt[1:0];
    assign rmq_wdata = td;

    // ---------------------------------------------------------------
    // Sequential: latch next-state values
    // ---------------------------------------------------------------
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state      <= S_RESET;
            pc         <= '0;
            cyc        <= '0;
            cur_thread <= '0;
            for (int t = 0; t < NUM_THREADS; t++) begin
                thread_pc[t]      <= '0;
                instret[t]        <= '0;
                thr_trap_tbl[t]   <= '0;
                thr_trap_pc[t]    <= '0;
                thr_trap_cause[t] <= '0;
                thr_raw_mask[t]   <= '0;
                thr_rsp[t]        <= '0;
                thr_rsp_base[t]   <= '0;
                thr_rsp_limit[t]  <= '0;
                thr_thread_arg[t] <= '0;
                parked_ctx[t]     <= '0;
            end
            thread_active       <= {{(NUM_THREADS-1){1'b0}}, 1'b1};  // only thread 0 active at reset
            thr_in_trap         <= '0;
            thr_priv_mode       <= '0;
            thr_saved_priv_mode <= '0;
            parked     <= '0;
            dr         <= '0;
            imm_r      <= '0;
            opa        <= '0;
            opb        <= '0;
            opc        <= '0;
            ta         <= '0;
            td         <= '0;
            tt         <= '0;
            tc         <= '0;
            th         <= '0;
            mm         <= '0;
            mi         <= '0;
            mb         <= '0;
            mdir       <= 1'b0;
            aa         <= '0;
            anw        <= '0;
            acnt       <= '0;
            acon       <= 1'b0;
            aext       <= 1'b0;
            cap_target <= '0;
            cap_base   <= '0;
            cap_len    <= '0;
            cap_w4     <= '0;
            cap_ro     <= 1'b0;
            cap_step   <= '0;
            card_table_base <= '0;
            card_shift <= 6'd6;  // default 64-byte cards
            gen_boundary <= '0;
            queue_base <= '0;
        end else begin
            // The running thread's instruction goes on
            state      <= ns;
            pc         <= pc_n;
            cyc        <= cyc + 64'd1;
            dr         <= dr_n;
            imm_r      <= imm_n;
            opa        <= opa_n;
            opb        <= opb_n;
            opc        <= opc_n;
            ta         <= ta_n;
            td         <= td_n;
            tt         <= tt_n;
            tc         <= tc_n;
            th         <= th_n;
            mm         <= mm_n;
            mi         <= mi_n;
            mb         <= mb_n;
            mdir       <= mdir_n;
            aa         <= aa_n;
            anw        <= anw_n;
            acnt       <= acnt_n;
            acon       <= acon_n;
            aext       <= aext_n;
            cap_target <= cap_target_n;
            cap_base   <= cap_base_n;
            cap_len    <= cap_len_n;
            cap_w4     <= cap_w4_n;
            cap_ro     <= cap_ro_n;
            cap_step   <= cap_step_n;
            card_table_base <= card_table_base_n;
            card_shift <= card_shift_n;
            gen_boundary <= gen_boundary_n;
            queue_base <= queue_base_n;

            // cur_thread names the running thread until this edge, the one
            // that may switch threads
            if (retire)
                instret[cur_thread] <= instret[cur_thread] + 64'd1;
            thr_trap_tbl[cur_thread]        <= trap_tbl_n;
            thr_trap_pc[cur_thread]         <= trap_pc_n;
            thr_trap_cause[cur_thread]      <= trap_cause_n;
            thr_in_trap[cur_thread]         <= in_trap_n;
            thr_priv_mode[cur_thread]       <= priv_mode_n;
            thr_saved_priv_mode[cur_thread] <= saved_priv_mode_n;
            thr_raw_mask[cur_thread]        <= raw_mask_n;
            thr_rsp[cur_thread]             <= rsp_n;
            thr_rsp_base[cur_thread]        <= rsp_base_n;
            thr_rsp_limit[cur_thread]       <= rsp_limit_n;
            if (thread_arg_we)
                thr_thread_arg[thread_arg_idx] <= thread_arg_wdata;

            if (state == S_RESET)
                pc <= thread_pc[0];                     // thread 0 starts
            if (boundary)
                thread_pc[cur_thread] <= pc_n;          // where it goes on
            if (start_en) begin
                thread_active[start_t] <= 1'b1;
                thread_pc[start_t]     <= start_pc;
            end
            if (halting) begin
                thread_active[cur_thread] <= 1'b0;
                if (!other_found && others_active)
                    state <= S_IDLE;                    // the rest are parked
            end
            if (park) begin
                parked[cur_thread]     <= 1'b1;
                parked_ctx[cur_thread] <= '{state: state, pc: pc, dr: dr,
                    imm: imm_r, opa: opa, opb: opb, opc: opc, ta: ta, td: td,
                    tt: tt, th: th, aa: aa, cap_target: cap_target,
                    cap_base: cap_base, cap_len: cap_len, cap_w4: cap_w4,
                    tc: tc, mm: mm, anw: anw, acnt: acnt, mi: mi, mb: mb,
                    cap_step: cap_step, mdir: mdir, acon: acon, aext: aext,
                    cap_ro: cap_ro};
            end

            // The core takes up another thread: a parked one where it
            // waited, or one between instructions at its next fetch
            if (switch_en) begin
                cur_thread <= switch_to;
                if (parked[switch_to]) begin
                    parked[switch_to] <= 1'b0;
                    state      <= parked_ctx[switch_to].state;
                    pc         <= parked_ctx[switch_to].pc;
                    dr         <= parked_ctx[switch_to].dr;
                    imm_r      <= parked_ctx[switch_to].imm;
                    opa        <= parked_ctx[switch_to].opa;
                    opb        <= parked_ctx[switch_to].opb;
                    opc        <= parked_ctx[switch_to].opc;
                    ta         <= parked_ctx[switch_to].ta;
                    td         <= parked_ctx[switch_to].td;
                    tt         <= parked_ctx[switch_to].tt;
                    th         <= parked_ctx[switch_to].th;
                    aa         <= parked_ctx[switch_to].aa;
                    cap_target <= parked_ctx[switch_to].cap_target;
                    cap_base   <= parked_ctx[switch_to].cap_base;
                    cap_len    <= parked_ctx[switch_to].cap_len;
                    cap_w4     <= parked_ctx[switch_to].cap_w4;
                    tc         <= parked_ctx[switch_to].tc;
                    mm         <= parked_ctx[switch_to].mm;
                    anw        <= parked_ctx[switch_to].anw;
                    acnt       <= parked_ctx[switch_to].acnt;
                    mi         <= parked_ctx[switch_to].mi;
                    mb         <= parked_ctx[switch_to].mb;
                    cap_step   <= parked_ctx[switch_to].cap_step;
                    mdir       <= parked_ctx[switch_to].mdir;
                    acon       <= parked_ctx[switch_to].acon;
                    aext       <= parked_ctx[switch_to].aext;
                    cap_ro     <= parked_ctx[switch_to].cap_ro;
                end else begin
                    state <= S_FETCH;
                    pc    <= thread_pc[switch_to];
                end
            end
        end
    end

    // ---------------------------------------------------------------
    // Combinational: compute all next values and outputs
    //
    // Every signal must be assigned on every path (no latches).
    // Defaults at top → overridden in specific states.
    // ---------------------------------------------------------------
    always_comb begin
        // === Defaults: hold all state ===
        ns          = state;
        pc_n        = pc;
        retire      = 1'b0;
        dr_n        = dr;
        imm_n       = imm_r;
        opa_n       = opa;
        opb_n       = opb;
        opc_n       = opc;
        ta_n        = ta;
        td_n        = td;
        tt_n        = tt;
        tc_n        = tc;
        th_n        = th;
        mm_n        = mm;
        mi_n        = mi;
        mb_n        = mb;
        mdir_n      = mdir;
        aa_n        = aa;
        anw_n       = anw;
        acnt_n      = acnt;
        acon_n      = acon;
        aext_n      = aext;
        cap_target_n = cap_target;
        cap_base_n   = cap_base;
        cap_len_n    = cap_len;
        cap_w4_n     = cap_w4;
        cap_ro_n     = cap_ro;
        cap_step_n   = cap_step;
        trap_tbl_n        = trap_tbl;
        trap_pc_n         = trap_pc;
        trap_cause_n      = trap_cause;
        in_trap_n         = in_trap;
        priv_mode_n       = priv_mode;
        saved_priv_mode_n = saved_priv_mode;
        raw_mask_n        = raw_mask;
        rsp_n             = rsp;
        rsp_base_n        = rsp_base;
        rsp_limit_n       = rsp_limit;
        thread_arg_we     = 1'b0;
        thread_arg_idx    = '0;
        thread_arg_wdata  = '0;

        card_table_base_n = card_table_base;
        card_shift_n = card_shift;
        gen_boundary_n = gen_boundary;
        queue_base_n = queue_base;
        start_en    = 1'b0;
        start_t     = '0;
        start_pc    = '0;

        // === Default outputs ===
        icache_inval = 1'b0;
        rf_we        = 1'b0;
        rf_w_addr   = banked_addr(cur_thread, dr.rd);
        rf_w_data   = '0;
        rf_rd1_addr = banked_addr(cur_thread, dec_in.rd);
        rf_rd2_addr = banked_addr(cur_thread, dec_in.rs1);

        alu_op      = dr.opcode;
        alu_func    = dr.func;
        alu_a       = opb;
        alu_b       = opc;
        alu_start   = 1'b0;

        br_pc       = pc;
        br_val      = opa;
        br_cond     = dr.rs1;
        br_offset   = dr.imm16;
        br_is_br    = 1'b0;
        br_is_cond  = 1'b0;

        lsu_req     = 1'b0;
        lsu_op      = LSU_NONE;
        lsu_addr    = '0;
        lsu_wdata   = '0;
        lsu_cmp     = '0;
        lsu_thread  = cur_thread;
        lsu_take    = lsu_wait(state);

        tmpl_rd_idx = '0;
        tmpl_wr_en  = 1'b0;
        tmpl_wr_idx = '0;
        tmpl_wr_data = '0;

        ic_lu_valid   = 1'b0;
        ic_lu_pc      = '0;
        ic_lu_shape   = '0;
        ic_inst_valid = 1'b0;
        ic_inst_pc    = '0;
        ic_inst_shape = '0;
        ic_inst_target = '0;

        // Message queue defaults
        mq_wr_en    = 1'b0;
        mq_wr_id    = '0;
        mq_wr_data  = '0;
        mq_rd_en    = 1'b0;
        mq_rd_id    = '0;

        // GC engine defaults
        gc_cmd_valid = 1'b0;
        gc_cmd_op    = '0;
        gc_cmd_arg0  = '0;
        gc_cmd_arg1  = '0;
        gc_cmd_arg2  = '0;
        scan_fifo_pop = 1'b0;

        // Perf counter defaults
        ctr_id               = '0;
        ctr_alloc_inc        = 1'b0;
        ctr_alloc_bytes_inc  = '0;
        ctr_barrier_fire_inc = 1'b0;
        ctr_barrier_filt_inc = 1'b0;
        ctr_ic_hit_inc       = 1'b0;
        ctr_ic_miss_inc      = 1'b0;
        ctr_nursery_ovf_inc  = 1'b0;
        ctr_mem_stall_inc    = 1'b0;

        // I-Cache fetch defaults
        icache_fetch_req  = 1'b0;
        icache_fetch_addr = '0;
        inst_latch_en     = 1'b0;
        inst_latch_data   = '0;

        // =========================================================
        case (state)

        S_RESET: ns = S_FETCH;

        // ---------------------------------------------------------
        // FETCH — check I-Cache first; LSU fallback only if needed.
        // ---------------------------------------------------------
        S_FETCH: begin
            icache_fetch_req  = 1'b1;
            icache_fetch_addr = pc;
            if (icache_fetch_valid) begin
                // I-Cache hit (or fill just completed)
                inst_latch_en   = 1'b1;
                inst_latch_data = icache_fetch_inst;
                ns = S_DECODE;
            end
            // On miss the I-Cache fill sequencer (in lm1_cpu) handles the
            // burst read from SRAM.  We simply stay in S_FETCH until the
            // fill finishes and icache_fetch_valid asserts.
        end

        S_FETCH_WAIT: begin
            // Legacy LSU-based fetch path (kept for fallback / future use)
            if (lsu_valid) begin
                inst_latch_en   = 1'b1;
                inst_latch_data = lsu_inst;
                ns = S_DECODE;
            end
        end

        // ---------------------------------------------------------
        // DECODE: latch decoded fields + operand values
        //
        // The decoder drives dec_in from the fetched instruction.
        // Port 1 reads regs[rd], port 2 reads regs[rs1].
        // We can capture regs[rs2] next cycle from port 1.
        // For simplicity, capture rs2 immediately via port 1 reuse:
        //   We set rf_rd1_addr = dec_in.rs2, and read rf_rd1_data.
        //   But port 1 is also reading rd this same cycle.
        //   → use two cycles or accept the collission.
        //
        // We do DECODE in one cycle: read rd(port1) + rs1(port2),
        // then EXECUTE reads rs2 on port1. This costs an extra cycle
        // for R-format instructions but simplifies the design.
        // ---------------------------------------------------------
        S_DECODE: begin
            dr_n     = dec_in;
            imm_n    = imm_sext_in;
            // Read rd on port1, rs1 on port2 (banked by thread)
            rf_rd1_addr = banked_addr(cur_thread, dec_in.rd);
            rf_rd2_addr = banked_addr(cur_thread, dec_in.rs1);
            opa_n    = rf_rd1_data;  // regs[rd]
            opb_n    = rf_rd2_data;  // regs[rs1]
            ns       = S_EXECUTE;
        end

        // ---------------------------------------------------------
        // EXECUTE: big dispatch
        //
        // At entry: dr/imm_r latched.
        // opa=regs[rd], opb=regs[rs1].
        // We need regs[rs2] on port 1 this cycle.
        // ---------------------------------------------------------
        S_EXECUTE: begin
            // Read rs2 on port 1 (banked by thread)
            rf_rd1_addr = banked_addr(cur_thread, dr.rs2);
            opc_n       = rf_rd1_data;   // regs[rs2] available
            // Use rf_rd1_data as rs2 value immediate this cycle
            // (wire directly — no latency issue since regfile reads are combinational)

            // Default: advance PC; the instruction retires
            pc_n    = pc + 64'd4;
            retire  = 1'b1;

            if (reserved_encoding(dr)) begin
                // A fault: the PC stays, and nothing else changes
                tc_n    = TRAP_UNIMPLEMENTED;
                retire  = 1'b0;
                pc_n    = pc;
                ns      = S_TRAP_LOOKUP;
            end else begin
            case (dr.opcode)

            // ===== ALU R-type =====
            OP_ARITH_RAW: begin
                alu_op   = OP_ARITH_RAW;
                alu_func = dr.func;
                alu_a    = opb;            // rs1
                alu_b    = rf_rd1_data;    // rs2 (live)
                alu_start = (dr.func inside {FUNC_DIV, FUNC_MOD});
                retire   = 1'b0;
                pc_n     = pc;
                ns       = S_ALU_WAIT;
            end

            OP_BITWISE: begin
                alu_op   = OP_BITWISE;
                alu_func = dr.func;
                alu_a    = opb;
                alu_b    = rf_rd1_data;
                retire   = 1'b0;
                pc_n     = pc;
                ns       = S_ALU_WAIT;
            end

            OP_ARITH_FIX: begin
                if (priv_mode && (raw_mask[dr.rs1] || raw_mask[dr.rs2])) begin
                    tc_n   = TRAP_NOT_FIXNUM;
                    retire = 1'b0;
                    pc_n   = pc;
                    ns     = S_TRAP_LOOKUP;
                end else begin
                    alu_op   = OP_ARITH_FIX;
                    alu_func = dr.func;
                    alu_a    = opb;
                    alu_b    = rf_rd1_data;
                    alu_start = (dr.func == FUNC_DIV_FIX);
                    retire   = 1'b0;
                    pc_n     = pc;
                    ns       = S_ALU_WAIT;
                end
            end

            OP_ADD_FIX_IMM: begin
                if (priv_mode && raw_mask[dr.rs1]) begin
                    tc_n   = TRAP_NOT_FIXNUM;
                    retire = 1'b0;
                    pc_n   = pc;
                    ns     = S_TRAP_LOOKUP;
                end else begin
                    alu_op  = OP_ADD_FIX_IMM;
                    alu_a   = opb;
                    alu_b   = imm_r;
                    retire  = 1'b0;
                    pc_n    = pc;
                    ns      = S_ALU_WAIT;
                end
            end

            OP_CMP_TAGGED: begin
                if (priv_mode && (raw_mask[dr.rs1] || raw_mask[dr.rs2])) begin
                    tc_n   = TRAP_NOT_REF;
                    retire = 1'b0;
                    pc_n   = pc;
                    ns     = S_TRAP_LOOKUP;
                end else begin
                    alu_op   = OP_CMP_TAGGED;
                    alu_func = dr.func;
                    alu_a    = opb;
                    alu_b    = rf_rd1_data;
                    retire   = 1'b0;
                    pc_n     = pc;
                    ns       = S_ALU_WAIT;
                end
            end

            OP_FIX_CONV: begin
                case (dr.func)
                    FUNC_FIX_TAG: begin
                        if (opb[XLEN-1] != opb[XLEN-2]) begin
                            tc_n   = TRAP_FIXNUM_OVERFLOW;
                            retire = 1'b0;
                            pc_n   = pc;
                            ns     = S_TRAP_LOOKUP;
                        end else begin
                            rf_we             = 1'b1;
                            rf_w_addr         = banked_addr(cur_thread, dr.rd);
                            rf_w_data         = {opb[XLEN-2:0], 1'b0};
                            raw_mask_n[dr.rd] = 1'b0;
                            ns                = S_FETCH;
                        end
                    end
                    FUNC_FIX_UNTAG: begin
                        if ((priv_mode && raw_mask[dr.rs1]) || opb[0]) begin
                            tc_n   = TRAP_NOT_FIXNUM;
                            retire = 1'b0;
                            pc_n   = pc;
                            ns     = S_TRAP_LOOKUP;
                        end else begin
                            rf_we             = 1'b1;
                            rf_w_addr         = banked_addr(cur_thread, dr.rd);
                            rf_w_data         = {opb[XLEN-1], opb[XLEN-1:1]};
                            raw_mask_n[dr.rd] = 1'b1;
                            ns                = S_FETCH;
                        end
                    end
                    FUNC_MOV: begin
                        rf_we             = 1'b1;
                        rf_w_addr         = banked_addr(cur_thread, dr.rd);
                        rf_w_data         = opb;
                        raw_mask_n[dr.rd] = raw_mask[dr.rs1];
                        ns                = S_FETCH;
                    end
                    default: begin
                        tc_n   = TRAP_UNIMPLEMENTED;
                        retire = 1'b0;
                        pc_n   = pc;
                        ns     = S_TRAP_LOOKUP;
                    end
                endcase
            end

            // ===== Hardware Control Registers (CTL.RD / CTL.WR) =====
            OP_CTL_RD: begin
                if (priv_mode && (dr.imm16 < CTL_PRIV_MODE || dr.imm16 > CTL_RSP_LIMIT)) begin
                    tc_n   = TRAP_PRIVILEGE;
                    retire = 1'b0;
                    pc_n   = pc;
                    ns     = S_TRAP_LOOKUP;
                end else begin
                    rf_we             = 1'b1;
                    rf_w_addr         = banked_addr(cur_thread, dr.rd);
                    raw_mask_n[dr.rd] = 1'b1;
                    case (dr.imm16)
                        CTL_TRAP_TABLE:   rf_w_data = trap_tbl;
                        CTL_TEMPLATE: begin
                            tmpl_rd_idx = opb[7:0];
                            rf_w_data   = tmpl_rd_data;
                        end
                        CTL_CARD_BASE:    rf_w_data = card_table_base;
                        CTL_CARD_SHIFT:   rf_w_data = {58'b0, card_shift};
                        CTL_GEN_BOUNDARY: rf_w_data = gen_boundary;
                        CTL_QUEUE_BASE:   rf_w_data = queue_base;
                        CTL_THREAD_START: rf_w_data = '0;
                        CTL_THREAD_ARG:   rf_w_data = thr_thread_arg[opb[THREAD_IDX_W-1:0]];
                        CTL_THREAD_CTRL:  rf_w_data = {{(XLEN-NUM_THREADS){1'b0}}, thread_active};
                        CTL_PRIV_MODE:    rf_w_data = {63'b0, priv_mode};
                        CTL_RAW_MASK:     rf_w_data = {32'b0, raw_mask};
                        CTL_RSP:          rf_w_data = rsp;
                        CTL_RSP_BASE:     rf_w_data = rsp_base;
                        CTL_RSP_LIMIT:    rf_w_data = rsp_limit;
                        CTL_ICACHE_FLUSH: rf_w_data = '0;
                        default:          rf_w_data = '0;
                    endcase
                    ns = S_FETCH;
                end
            end

            OP_CTL_WR: begin
                if (priv_mode) begin
                    tc_n   = TRAP_PRIVILEGE;
                    retire = 1'b0;
                    pc_n   = pc;
                    ns     = S_TRAP_LOOKUP;
                end else begin
                    case (dr.imm16)
                        CTL_TRAP_TABLE:   trap_tbl_n        = opa;
                        CTL_TEMPLATE: begin
                            tmpl_wr_en   = 1'b1;
                            tmpl_wr_idx  = opb[7:0];
                            tmpl_wr_data = opa;
                        end
                        CTL_CARD_BASE:    card_table_base_n = opa;
                        CTL_CARD_SHIFT:   card_shift_n      = opa[5:0];
                        CTL_GEN_BOUNDARY: gen_boundary_n    = opa;
                        CTL_QUEUE_BASE:   queue_base_n      = opa;
                        CTL_THREAD_START: begin
                            start_t  = opb[THREAD_IDX_W-1:0];
                            start_pc = opa;
                            start_en = !thread_active[opb[THREAD_IDX_W-1:0]];
                        end
                        CTL_THREAD_ARG: begin
                            thread_arg_we    = 1'b1;
                            thread_arg_idx   = opb[THREAD_IDX_W-1:0];
                            thread_arg_wdata = opa;
                        end
                        CTL_THREAD_CTRL:  ; // no-op in Slice 1
                        CTL_PRIV_MODE: begin
                            priv_mode_n = opa[0];
                            in_trap_n   = 1'b0;
                        end
                        CTL_RAW_MASK:     raw_mask_n        = opa[31:0];
                        CTL_RSP:          rsp_n             = opa;
                        CTL_RSP_BASE:     rsp_base_n        = opa;
                        CTL_RSP_LIMIT:    rsp_limit_n       = opa;
                        CTL_ICACHE_FLUSH: icache_inval      = 1'b1;
                        default:          ;
                    endcase
                    ns = S_FETCH;
                end
            end

            // ===== Untraced raw stack indexed access & pointer adjust =====
            OP_LDR_RAW, OP_STR_RAW: begin
                logic [XLEN-1:0] raw_off, raw_addr;
                logic raw_under, raw_over;
                raw_off   = {imm_r[XLEN-4:0], 3'b000};
                raw_addr  = rsp + raw_off;
                raw_under = dr.imm16[15] && (raw_addr > rsp);
                raw_over  = !dr.imm16[15] && (dr.imm16 != 16'd0) && (raw_addr < rsp);
                retire    = 1'b0;
                pc_n      = pc;
                if (raw_under || (!raw_over && (raw_addr < rsp_base))) begin
                    tc_n = TRAP_STACK_OVERFLOW;
                    ns   = S_TRAP_LOOKUP;
                end else if (raw_over || (raw_addr > 64'hFFFF_FFFF_FFFF_FFF7) ||
                             ((raw_addr + 64'd8) > rsp_limit)) begin
                    tc_n = TRAP_STACK_UNDERFLOW;
                    ns   = S_TRAP_LOOKUP;
                end else begin
                    ta_n = raw_addr;
                    td_n = opa;
                    ns   = S_MEM;
                end
            end

            OP_ADJ_RSP: begin
                logic [XLEN-1:0] raw_off, new_rsp;
                logic raw_under, raw_over;
                raw_off   = {imm_r[XLEN-4:0], 3'b000};
                new_rsp   = rsp + raw_off;
                raw_under = dr.imm16[15] && (new_rsp > rsp);
                raw_over  = !dr.imm16[15] && (dr.imm16 != 16'd0) && (new_rsp < rsp);
                if (raw_under || (!raw_over && (new_rsp < rsp_base))) begin
                    tc_n   = TRAP_STACK_OVERFLOW;
                    retire = 1'b0;
                    pc_n   = pc;
                    ns     = S_TRAP_LOOKUP;
                end else if (raw_over || (new_rsp > rsp_limit)) begin
                    tc_n   = TRAP_STACK_UNDERFLOW;
                    retire = 1'b0;
                    pc_n   = pc;
                    ns     = S_TRAP_LOOKUP;
                end else begin
                    rsp_n = new_rsp;
                    ns    = S_FETCH;
                end
            end

            OP_TST: begin
                if (priv_mode && raw_mask[dr.rs1]) begin
                    tc_n   = TRAP_NOT_REF;
                    retire = 1'b0;
                    pc_n   = pc;
                    ns     = S_TRAP_LOOKUP;
                end else begin
                    alu_op  = OP_TST;
                    alu_a   = opb;
                    alu_b   = {48'b0, dr.imm16};
                    retire  = 1'b0;
                    pc_n    = pc;
                    ns      = S_ALU_WAIT;
                end
            end

            OP_TST_SHAPE: begin
                if (priv_mode && raw_mask[dr.rs1]) begin
                    tc_n   = TRAP_NOT_REF;
                    retire = 1'b0;
                    pc_n   = pc;
                    ns     = S_TRAP_LOOKUP;
                end else if (is_any_ref(opb)) begin
                    retire = 1'b0;
                    pc_n   = pc;
                    if (opb[63]) begin
                        ta_n       = ref_address(opb);
                        cap_step_n = 3'd0;
                        ns         = S_CAP_DESC_RD;
                    end else if (!(cap_fast_perms(opb[62:61]) & PERM_R)) begin
                        tc_n = TRAP_CAPABILITY_VIOL;
                        ns   = S_TRAP_LOOKUP;
                    end else begin
                        ta_n = ref_address(opb);
                        ns   = S_HDR_READ;
                    end
                end else begin
                    rf_we             = 1'b1;
                    rf_w_addr         = banked_addr(cur_thread, dr.rd);
                    rf_w_data         = VAL_NIL;
                    raw_mask_n[dr.rd] = 1'b0;
                    ns                = S_FETCH;
                end
            end

            // ===== Load immediate =====
            OP_LI: begin
                rf_we             = 1'b1;
                rf_w_addr         = banked_addr(cur_thread, dr.rd);
                rf_w_data         = imm_r;
                raw_mask_n[dr.rd] = priv_mode && imm_is_forged(imm_r);
                ns                = S_FETCH;
            end

            OP_LUI: begin
                rf_we             = 1'b1;
                rf_w_addr         = banked_addr(cur_thread, dr.rd);
                rf_w_data         = {32'b0, dr.imm16, 16'b0};
                raw_mask_n[dr.rd] = priv_mode && imm_is_forged({32'b0, dr.imm16, 16'b0});
                ns                = S_FETCH;
            end

            OP_LI32: begin
                // Fetch 32-bit immediate from PC+4
                lsu_req  = 1'b1;
                lsu_op   = LSU_LOAD32;
                lsu_addr = pc + 64'd4;
                retire   = 1'b0;
                pc_n     = pc;
                if (lsu_ready) ns = S_FIELD_WAIT;
            end

            // ===== Raw memory (Supervisor direct; User bounded-capability checked) =====
            OP_LDR, OP_LDB, OP_LDH, OP_LDW: begin
                retire = 1'b0;
                pc_n   = pc;
                if (priv_mode) begin
                    if (raw_mask[dr.rs1] || !is_any_ref(opb) || !opb[63]) begin
                        tc_n = TRAP_CAPABILITY_VIOL;
                        ns   = S_TRAP_LOOKUP;
                    end else begin
                        ta_n       = ref_address(opb);
                        cap_step_n = 3'd0;
                        ns         = S_CAP_DESC_RD;
                    end
                end else begin
                    case (dr.opcode)
                        OP_LDB:  ta_n = opb + imm_r;
                        OP_LDH:  ta_n = (opb + imm_r) & ~64'h1;
                        OP_LDW:  ta_n = (opb + imm_r) & ~64'h3;
                        default: ta_n = (opb + imm_r) & ~64'h7;
                    endcase
                    ns = S_MEM;
                end
            end

            OP_STR, OP_STB, OP_STH, OP_STW: begin
                retire = 1'b0;
                pc_n   = pc;
                td_n   = opb;   // rs1 value to store
                if (priv_mode) begin
                    if (raw_mask[dr.rd] || !is_any_ref(opa) || !opa[63]) begin
                        tc_n = TRAP_CAPABILITY_VIOL;
                        ns   = S_TRAP_LOOKUP;
                    end else begin
                        ta_n       = ref_address(opa);
                        cap_step_n = 3'd0;
                        ns         = S_CAP_DESC_RD;
                    end
                end else begin
                    case (dr.opcode)
                        OP_STB:  ta_n = opa + imm_r;
                        OP_STH:  ta_n = (opa + imm_r) & ~64'h1;
                        OP_STW:  ta_n = (opa + imm_r) & ~64'h3;
                        default: ta_n = (opa + imm_r) & ~64'h7;
                    endcase
                    ns = S_MEM;
                end
            end

            // ===== Tagged field access =====
            OP_LD: begin
                retire = 1'b0;
                pc_n   = pc;
                if ((priv_mode && raw_mask[dr.rs1]) || !is_any_ref(opb)) begin
                    tc_n = TRAP_NOT_REF;
                    ns   = S_TRAP_LOOKUP;
                end else if (opb[63]) begin
                    ta_n       = ref_address(opb);
                    cap_step_n = 3'd0;
                    ns         = S_CAP_DESC_RD;
                end else begin
                    logic [4:0] fp;
                    fp = cap_fast_perms(opb[62:61]);
                    if (!(fp & PERM_R)) begin
                        tc_n = TRAP_CAPABILITY_VIOL;
                        ns   = S_TRAP_LOOKUP;
                    end else begin
                        cap_target_n = opb;
                        cap_base_n   = 64'd0;
                        cap_ro_n     = !(fp & PERM_W);
                        ta_n         = ref_address(opb);
                        ns           = S_HDR_READ;
                    end
                end
            end

            OP_LD_CAR_CDR: begin
                retire = 1'b0;
                pc_n   = pc;
                if ((priv_mode && raw_mask[dr.rs1]) || !is_any_ref(opb)) begin
                    tc_n = TRAP_NOT_REF;
                    ns   = S_TRAP_LOOKUP;
                end else if (opb[63]) begin
                    ta_n       = ref_address(opb);
                    cap_step_n = 3'd0;
                    ns         = S_CAP_DESC_RD;
                end else begin
                    logic [4:0] fp;
                    fp = cap_fast_perms(opb[62:61]);
                    if (!(fp & PERM_R)) begin
                        tc_n = TRAP_CAPABILITY_VIOL;
                        ns   = S_TRAP_LOOKUP;
                    end else begin
                        cap_ro_n = !(fp & PERM_W);
                        ta_n     = ref_address(opb) + (dr.imm16[0] ? 64'd16 : 64'd8);
                        ns       = S_FIELD_MEM;
                    end
                end
            end

            // ===== Tagged field stores (ST, ST.WB, ST.CAR, ST.CDR) =====
            // Enforce capability permissions, bounds, HDR_CAP_DESC immutability,
            // and 2-word extended header payload shift via S_HDR_READ.
            OP_ST, OP_ST_WB, OP_ST_CAR_CDR: begin
                retire = 1'b0;
                pc_n   = pc;
                td_n   = opb;
                if ((priv_mode && (raw_mask[dr.rd] || raw_mask[dr.rs1])) || !is_any_ref(opa)) begin
                    tc_n = TRAP_NOT_REF;
                    ns   = S_TRAP_LOOKUP;
                end else if (opa[63]) begin
                    ta_n       = ref_address(opa);
                    cap_step_n = 3'd0;
                    ns         = S_CAP_DESC_RD;
                end else begin
                    logic [4:0] fp;
                    fp = cap_fast_perms(opa[62:61]);
                    if (!(fp & PERM_W) || (is_any_ref(opb) && !(fp & PERM_STORE_REF))) begin
                        tc_n = TRAP_CAPABILITY_VIOL;
                        ns   = S_TRAP_LOOKUP;
                    end else begin
                        cap_target_n = opa;
                        cap_base_n   = 64'd0;
                        ta_n         = ref_address(opa);
                        ns           = S_HDR_READ;
                    end
                end
            end

            // ===== Family 8: Capability Mode (REQUIRED) =====
            OP_CAP: begin
                case (dr.func)
                    FUNC_MKCAP: begin
                        // MKCAP Rd, Rs_ref, Rs_bounds, Rs_perms (aux5 in dr.imm11[5:1])
                        rf_rd2_addr = banked_addr(cur_thread, dr.imm11[5:1]);
                        retire      = 1'b0;
                        pc_n        = pc;
                        if (priv_mode) begin
                            tc_n = TRAP_PRIVILEGE;
                            ns   = S_TRAP_LOOKUP;
                        end else if (!is_any_ref(opb)) begin
                            tc_n = TRAP_NOT_REF;
                            ns   = S_TRAP_LOOKUP;
                        end else begin
                            cap_base_n = {32'b0, rf_rd1_data[31:0]};
                            cap_len_n  = {32'b0, rf_rd1_data[63:32]};
                            cap_w4_n   = {59'b0, rf_rd2_data[4:0]};
                            if (opb[63]) begin
                                ta_n = ref_address(opb) + 64'd8;
                                ns   = S_CAP_UNWRAP_RD;
                            end else begin
                                cap_target_n = opb & ~REF_CAP_MASK;
                                ns           = S_CAP_ALLOC_CHK;
                            end
                        end
                    end

                    FUNC_CHKCAP: begin
                        // CHKCAP Rs_cap, #perm (in dr.rs2)
                        if ((priv_mode && raw_mask[dr.rs1]) || !is_any_ref(opb)) begin
                            tc_n   = TRAP_NOT_REF;
                            retire = 1'b0;
                            pc_n   = pc;
                            ns     = S_TRAP_LOOKUP;
                        end else if (opb[63]) begin
                            ta_n       = ref_address(opb);
                            cap_step_n = 3'd3;   // read Word 4 directly
                            retire     = 1'b0;
                            pc_n       = pc;
                            ns         = S_CAP_DESC_RD;
                        end else begin
                            logic [4:0] fp;
                            fp = cap_fast_perms(opb[62:61]);
                            if ((fp & dr.rs2) != dr.rs2) begin
                                tc_n   = TRAP_CAPABILITY_VIOL;
                                retire = 1'b0;
                                pc_n   = pc;
                                ns     = S_TRAP_LOOKUP;
                            end else begin
                                ns = S_FETCH;
                            end
                        end
                    end

                    FUNC_NARROW: begin
                        // NARROW Rd, Rs_cap, Rs_new_bounds [, #perm_clear in dr.imm11[5:1]]
                        retire = 1'b0;
                        pc_n   = pc;
                        if ((priv_mode && raw_mask[dr.rs1]) || !is_any_ref(opb)) begin
                            tc_n = TRAP_NOT_REF;
                            ns   = S_TRAP_LOOKUP;
                        end else if (opb[63]) begin
                            ta_n       = ref_address(opb);
                            cap_step_n = 3'd0;
                            ns         = S_CAP_DESC_RD;
                        end else begin
                            cap_target_n = opb & ~REF_CAP_MASK;
                            cap_base_n   = 64'd0;
                            cap_w4_n     = {59'b0, cap_fast_perms(opb[62:61])};
                            ta_n         = ref_address(opb);
                            cap_step_n   = 3'd0;
                            ns           = S_CAP_OBJLEN_RD;
                        end
                    end

                    FUNC_SEAL: begin
                        // SEAL Rd, Rs_cap, Rs_type (in dr.rs2 / rf_rd1_data)
                        retire = 1'b0;
                        pc_n   = pc;
                        if ((priv_mode && raw_mask[dr.rs1]) || !is_any_ref(opb)) begin
                            tc_n = TRAP_NOT_REF;
                            ns   = S_TRAP_LOOKUP;
                        end else if (is_any_ref(rf_rd1_data) &&
                                     !(priv_mode && raw_mask[dr.rs2]) &&
                                     rf_rd1_data[63]) begin
                            ta_n       = ref_address(rf_rd1_data);
                            cap_step_n = 3'd0;
                            ns         = S_CAP_TYPE_RD;
                        end else if (!priv_mode) begin
                            td_n = {32'b0, rf_rd1_data[31:0]};
                            if (opb[63]) begin
                                ta_n       = ref_address(opb);
                                cap_step_n = 3'd0;
                                ns         = S_CAP_DESC_RD;
                            end else begin
                                cap_target_n = opb & ~REF_CAP_MASK;
                                cap_base_n   = 64'd0;
                                cap_w4_n     = {59'b0, cap_fast_perms(opb[62:61])};
                                ta_n         = ref_address(opb);
                                cap_step_n   = 3'd0;
                                ns           = S_CAP_OBJLEN_RD;
                            end
                        end else begin
                            tc_n = TRAP_CAPABILITY_VIOL;
                            ns   = S_TRAP_LOOKUP;
                        end
                    end

                    FUNC_UNSEAL: begin
                        // UNSEAL Rd, Rs_cap, Rs_type
                        retire = 1'b0;
                        pc_n   = pc;
                        if ((priv_mode && raw_mask[dr.rs1]) || !is_any_ref(opb)) begin
                            tc_n = TRAP_NOT_REF;
                            ns   = S_TRAP_LOOKUP;
                        end else if (!opb[63]) begin
                            tc_n = TRAP_CAPABILITY_VIOL;
                            ns   = S_TRAP_LOOKUP;
                        end else if (is_any_ref(rf_rd1_data) &&
                                     !(priv_mode && raw_mask[dr.rs2]) &&
                                     rf_rd1_data[63]) begin
                            ta_n       = ref_address(rf_rd1_data);
                            cap_step_n = 3'd0;
                            ns         = S_CAP_TYPE_RD;
                        end else if (!priv_mode) begin
                            td_n       = {32'b0, rf_rd1_data[31:0]};
                            ta_n       = ref_address(opb);
                            cap_step_n = 3'd0;
                            ns         = S_CAP_DESC_RD;
                        end else begin
                            tc_n = TRAP_CAPABILITY_VIOL;
                            ns   = S_TRAP_LOOKUP;
                        end
                    end

                    default: begin
                        tc_n   = TRAP_UNIMPLEMENTED;
                        retire = 1'b0;
                        pc_n   = pc;
                        ns     = S_TRAP_LOOKUP;
                    end
                endcase
            end

            // ===== Branches =====
            OP_BR: begin
                br_is_br = 1'b1;
                if (br_taken) pc_n = br_target;
                ns = S_FETCH;
            end

            OP_BR_COND: begin
                logic br_raw_block;
                br_is_cond   = 1'b1;
                br_val       = opa;
                br_cond      = dr.rs1;
                br_raw_block = priv_mode && raw_mask[dr.rd] &&
                               (dr.rs1 inside {BR_FIX_LT, BR_FIX_EQ, BR_FIX_GT});
                if (br_taken && !br_raw_block) pc_n = br_target;
                ns = S_FETCH;
            end

            // ===== Stack PUSH/POP and untraced raw stack PUSH.RAW/POP.RAW =====
            OP_PUSH_POP: begin
                case (dr.func)
                    FUNC_PUSH: begin
                        if (priv_mode && raw_mask[dr.rd]) begin
                            tc_n   = TRAP_NOT_REF;
                            retire = 1'b0;
                            pc_n   = pc;
                            ns     = S_TRAP_LOOKUP;
                        end else begin
                            rf_rd1_addr = banked_addr(cur_thread, REG_SP);
                            begin
                                logic [XLEN-1:0] sp_v;
                                sp_v      = rf_rd1_data;
                                ta_n      = sp_v - 64'd8;
                                td_n      = opa;
                                rf_we     = 1'b1;
                                rf_w_addr = banked_addr(cur_thread, REG_SP);
                                rf_w_data = sp_v - 64'd8;
                                retire    = 1'b0;
                                pc_n      = pc;
                                ns        = S_MEM;
                            end
                        end
                    end
                    FUNC_POP: begin
                        rf_rd1_addr = banked_addr(cur_thread, REG_SP);
                        ta_n        = rf_rd1_data;
                        retire      = 1'b0;
                        pc_n        = pc;
                        ns          = S_MEM;
                    end
                    FUNC_PUSH_RAW: begin
                        retire = 1'b0;
                        pc_n   = pc;
                        if (rsp < 64'd8 || ((rsp - 64'd8) < rsp_base)) begin
                            tc_n = TRAP_STACK_OVERFLOW;
                            ns   = S_TRAP_LOOKUP;
                        end else if (rsp > rsp_limit) begin
                            tc_n = TRAP_STACK_UNDERFLOW;
                            ns   = S_TRAP_LOOKUP;
                        end else begin
                            ta_n = rsp - 64'd8;
                            td_n = opa;
                            ns   = S_MEM;
                        end
                    end
                    FUNC_POP_RAW: begin
                        retire = 1'b0;
                        pc_n   = pc;
                        if (rsp < rsp_base) begin
                            tc_n = TRAP_STACK_OVERFLOW;
                            ns   = S_TRAP_LOOKUP;
                        end else if (rsp > 64'hFFFF_FFFF_FFFF_FFF7 ||
                                     ((rsp + 64'd8) > rsp_limit)) begin
                            tc_n = TRAP_STACK_UNDERFLOW;
                            ns   = S_TRAP_LOOKUP;
                        end else begin
                            ta_n = rsp;
                            ns   = S_MEM;
                        end
                    end
                    default: begin
                        tc_n   = TRAP_UNIMPLEMENTED;
                        retire = 1'b0;
                        pc_n   = pc;
                        ns     = S_TRAP_LOOKUP;
                    end
                endcase
            end

            OP_PUSH_MULTI: begin
                logic [15:0] bank_raw;
                bank_raw = dr.rd[0] ? raw_mask[31:16] : raw_mask[15:0];
                retire   = 1'b0;
                pc_n     = pc;
                if (priv_mode && ((bank_raw & dr.imm16) != 16'd0)) begin
                    tc_n = TRAP_NOT_REF;
                    ns   = S_TRAP_LOOKUP;
                end else begin
                    mm_n   = dr.imm16;
                    mb_n   = {dr.rd[0], 4'b0};
                    mdir_n = 1'b0;
                    mi_n   = 5'd0;
                    ns     = S_MULTI_ITER;
                end
            end

            OP_POP_MULTI: begin
                mm_n     = dr.imm16;
                mb_n     = {dr.rd[0], 4'b0};
                mdir_n   = 1'b1;
                mi_n     = 5'd15;
                retire   = 1'b0;
                pc_n     = pc;
                ns       = S_MULTI_ITER;
            end

            // ===== Calls =====
            OP_CALL_DIRECT: begin
                tt_n     = pc + {{(XLEN-18){dr.imm16[15]}}, dr.imm16, 2'b00};
                td_n     = pc + 64'd4;
                retire   = 1'b0;
                pc_n     = pc;
                ns       = S_PUSH_FRAME_0;
            end

            // CALL.REG Rs: a call to the address in Rs, read and capability-
            // checked before the frame changes LR, FP and SP (spec/02-isa.md § 6.8)
            OP_CALL_REG: begin
                td_n   = pc + 64'd4;
                retire = 1'b0;
                pc_n   = pc;
                if (priv_mode) begin
                    if (raw_mask[dr.rd]) begin
                        tc_n = TRAP_NOT_REF;
                        ns   = S_TRAP_LOOKUP;
                    end else if (!is_any_ref(opa)) begin
                        tc_n = TRAP_CAPABILITY_VIOL;
                        ns   = S_TRAP_LOOKUP;
                    end else if (opa[63]) begin
                        ta_n       = ref_address(opa);
                        cap_step_n = 3'd0;
                        ns         = S_CAP_DESC_RD;
                    end else if (!(cap_fast_perms(opa[62:61]) & PERM_X)) begin
                        tc_n = TRAP_CAPABILITY_VIOL;
                        ns   = S_TRAP_LOOKUP;
                    end else begin
                        tt_n = ref_address(opa);
                        ns   = S_PUSH_FRAME_0;
                    end
                end else begin
                    tt_n = opa;
                    ns   = S_PUSH_FRAME_0;
                end
            end

            OP_CALL_CLOSURE: begin
                retire = 1'b0;
                pc_n   = pc;
                if (priv_mode && raw_mask[dr.rd]) begin
                    tc_n = TRAP_NOT_REF;
                    ns   = S_TRAP_LOOKUP;
                end else if (!is_any_ref(opa)) begin
                    tc_n = TRAP_NOT_CLOSURE;
                    ns   = S_TRAP_LOOKUP;
                end else begin
                    td_n = pc + 64'd4;
                    if (opa[63]) begin
                        ta_n       = ref_address(opa);
                        cap_step_n = 3'd0;
                        ns         = S_CAP_DESC_RD;
                    end else if (!(cap_fast_perms(opa[62:61]) & PERM_X)) begin
                        tc_n = TRAP_CAPABILITY_VIOL;
                        ns   = S_TRAP_LOOKUP;
                    end else begin
                        ta_n = ref_address(opa);
                        ns   = S_HDR_READ;
                    end
                end
            end

            OP_CALL_IC: begin
                retire = 1'b0;
                pc_n   = pc;
                if ((priv_mode && raw_mask[dr.rd]) || !is_any_ref(opa)) begin
                    tc_n = TRAP_NOT_REF;
                    ns   = S_TRAP_LOOKUP;
                end else begin
                    td_n = pc + 64'd4;
                    if (opa[63]) begin
                        ta_n       = ref_address(opa);
                        cap_step_n = 3'd0;
                        ns         = S_CAP_DESC_RD;
                    end else if (!(cap_fast_perms(opa[62:61]) & PERM_X)) begin
                        tc_n = TRAP_CAPABILITY_VIOL;
                        ns   = S_TRAP_LOOKUP;
                    end else begin
                        ta_n = ref_address(opa);
                        ns   = S_HDR_READ;
                    end
                end
            end

            OP_TAILCALL_DIR: begin
                pc_n = pc + {{(XLEN-18){dr.imm16[15]}}, dr.imm16, 2'b00};
                ns   = S_FETCH;
            end

            OP_TAILCALL_IC: begin
                retire = 1'b0;
                pc_n   = pc;
                if ((priv_mode && raw_mask[dr.rd]) || !is_any_ref(opa)) begin
                    tc_n = TRAP_NOT_REF;
                    ns   = S_TRAP_LOOKUP;
                end else if (opa[63]) begin
                    ta_n       = ref_address(opa);
                    cap_step_n = 3'd0;
                    ns         = S_CAP_DESC_RD;
                end else if (!(cap_fast_perms(opa[62:61]) & PERM_X)) begin
                    tc_n = TRAP_CAPABILITY_VIOL;
                    ns   = S_TRAP_LOOKUP;
                end else begin
                    ta_n = ref_address(opa);
                    ns   = S_HDR_READ;
                end
            end

            OP_RET: begin
                retire  = 1'b0;
                pc_n    = pc;
                ns      = S_POP_FRAME_0;
            end

            OP_JR: begin
                if (priv_mode) begin
                    if (raw_mask[dr.rd]) begin
                        tc_n   = TRAP_NOT_REF;
                        retire = 1'b0;
                        pc_n   = pc;
                        ns     = S_TRAP_LOOKUP;
                    end else if (!is_any_ref(opa)) begin
                        tc_n   = TRAP_CAPABILITY_VIOL;
                        retire = 1'b0;
                        pc_n   = pc;
                        ns     = S_TRAP_LOOKUP;
                    end else if (opa[63]) begin
                        ta_n       = ref_address(opa);
                        cap_step_n = 3'd0;
                        retire     = 1'b0;
                        pc_n       = pc;
                        ns         = S_CAP_DESC_RD;
                    end else if (!(cap_fast_perms(opa[62:61]) & PERM_X)) begin
                        tc_n   = TRAP_CAPABILITY_VIOL;
                        retire = 1'b0;
                        pc_n   = pc;
                        ns     = S_TRAP_LOOKUP;
                    end else begin
                        pc_n = ref_address(opa);
                        ns   = S_FETCH;
                    end
                end else begin
                    pc_n = opa;
                    ns   = S_FETCH;
                end
            end

            // ===== IC Install =====
            OP_IC_INSTALL: begin
                if (priv_mode) begin
                    tc_n   = TRAP_PRIVILEGE;
                    retire = 1'b0;
                    pc_n   = pc;
                    ns     = S_TRAP_LOOKUP;
                end else if (is_any_ref(opb)) begin
                    ta_n    = ref_address(opb);
                    td_n    = rf_rd1_data;   // rs2 = code entry
                    tt_n    = opa;           // rd = callsite PC
                    retire  = 1'b0;
                    pc_n    = pc;
                    ns      = S_HDR_READ;
                end else begin
                    ic_inst_valid  = 1'b1;
                    ic_inst_pc     = opa;
                    ic_inst_shape  = '0;
                    ic_inst_target = rf_rd1_data;
                    ns = S_FETCH;
                end
            end

            // ===== Allocation =====
            OP_ALLOC: begin
                rf_rd1_addr = banked_addr(cur_thread, REG_NP);
                rf_rd2_addr = banked_addr(cur_thread, REG_NL);
                begin
                    logic [XLEN-1:0] np_v, nl_v, new_np;
                    logic [47:0] nw;
                    np_v   = rf_rd1_data;
                    nl_v   = rf_rd2_data;
                    nw     = {43'b0, dr.rs1};
                    new_np = np_v + {13'b0, nw + 48'd1, 3'b0};
                    anw_n  = nw;
                    acon_n = 1'b0;
                    aext_n = 1'b0;
                    tmpl_rd_idx = dr.imm16[7:0];
                    if (new_np < np_v || new_np > nl_v) begin
                        tc_n    = TRAP_NURSERY_OVERFLOW;
                        retire  = 1'b0;
                        pc_n    = pc;
                        ns      = S_TRAP_LOOKUP;
                    end else begin
                        aa_n      = np_v;
                        acnt_n    = nw;
                        rf_we     = 1'b1;
                        rf_w_addr = banked_addr(cur_thread, REG_NP);
                        rf_w_data = new_np;
                        retire    = 1'b0;
                        pc_n      = pc;
                        ns        = S_ALLOC_HDR;
                    end
                end
            end

            OP_ALLOC_CONS: begin
                if (priv_mode &&
                    ((dr.rs1 != 5'd0 && raw_mask[dr.rs1]) ||
                     (dr.rs2 != 5'd0 && raw_mask[dr.rs2]))) begin
                    tc_n   = TRAP_NOT_REF;
                    retire = 1'b0;
                    pc_n   = pc;
                    ns     = S_TRAP_LOOKUP;
                end else begin
                rf_rd1_addr = banked_addr(cur_thread, REG_NP);
                rf_rd2_addr = banked_addr(cur_thread, REG_NL);
                begin
                    logic [XLEN-1:0] np_v, nl_v, new_np;
                    np_v   = rf_rd1_data;
                    nl_v   = rf_rd2_data;
                    new_np = np_v + 64'd24;
                    anw_n  = 48'd2;
                    acon_n = 1'b1;
                    aext_n = 1'b0;
                    tmpl_rd_idx = 8'd0;
                    if (new_np < np_v || new_np > nl_v) begin
                        tc_n    = TRAP_NURSERY_OVERFLOW;
                        retire  = 1'b0;
                        pc_n    = pc;
                        ns      = S_TRAP_LOOKUP;
                    end else begin
                        aa_n      = np_v;
                        acnt_n    = 48'd2;
                        rf_we     = 1'b1;
                        rf_w_addr = banked_addr(cur_thread, REG_NP);
                        rf_w_data = new_np;
                        retire    = 1'b0;
                        pc_n      = pc;
                        // Need an extra cycle to capture rs2 (cdr) since
                        // rf_rd1_addr was overridden to read NP above.
                        ns        = S_ALLOC_RD_CDR;
                    end
                end
                end
            end

            OP_ALLOCV: begin
                rf_rd1_addr = banked_addr(cur_thread, REG_NP);
                rf_rd2_addr = banked_addr(cur_thread, REG_NL);
                begin
                    logic signed [XLEN-1:0] len_s;
                    len_s = $signed(opb) >>> 1;
                    if ((priv_mode && raw_mask[dr.rs1]) || !is_fixnum(opb) ||
                        len_s < 0 || $unsigned(len_s) > 64'h0000_FFFF_FFFF_FFFE) begin
                        // Rev 0.2: valid length runs 0 .. (2^48 - 2)
                        tc_n    = ((priv_mode && raw_mask[dr.rs1]) || !is_fixnum(opb)) ?
                                  TRAP_NOT_FIXNUM : TRAP_BAD_LENGTH;
                        retire  = 1'b0;
                        pc_n    = pc;
                        ns      = S_TRAP_LOOKUP;
                    end else begin
                        logic [XLEN-1:0] np_v, nl_v, total_words, total_bytes, new_np;
                        logic [47:0] nw;
                        logic        ext_hdr;
                        np_v        = rf_rd1_data;
                        nl_v        = rf_rd2_data;
                        nw          = len_s[47:0] + 48'd1;
                        ext_hdr     = (nw > 48'd65535);
                        total_words = {16'b0, nw} + (ext_hdr ? 64'd2 : 64'd1);
                        total_bytes = {total_words[60:0], 3'b0};
                        new_np      = np_v + total_bytes;
                        anw_n       = nw;
                        acon_n      = 1'b0;
                        aext_n      = ext_hdr;
                        tmpl_rd_idx = dr.imm16[7:0];
                        if (new_np < np_v || new_np > nl_v) begin
                            tc_n    = TRAP_NURSERY_OVERFLOW;
                            retire  = 1'b0;
                            pc_n    = pc;
                            ns      = S_TRAP_LOOKUP;
                        end else begin
                            aa_n      = np_v;
                            acnt_n    = nw;
                            rf_we     = 1'b1;
                            rf_w_addr = banked_addr(cur_thread, REG_NP);
                            rf_w_data = new_np;
                            retire    = 1'b0;
                            pc_n      = pc;
                            ns        = S_ALLOC_HDR;
                        end
                    end
                end
            end

            OP_ALLOC_CLOSURE: begin
                rf_rd1_addr = banked_addr(cur_thread, REG_NP);
                rf_rd2_addr = banked_addr(cur_thread, REG_NL);
                begin
                    logic [XLEN-1:0] np_v, nl_v, new_np;
                    logic [47:0] nw;
                    nw     = {43'b0, dr.rs2} + 48'd1;
                    np_v   = rf_rd1_data;
                    nl_v   = rf_rd2_data;
                    new_np = np_v + {13'b0, nw + 48'd1, 3'b0};
                    anw_n  = nw;
                    acon_n = 1'b0;
                    aext_n = 1'b0;
                    tmpl_rd_idx = 8'd1;
                    if (new_np < np_v || new_np > nl_v) begin
                        tc_n    = TRAP_NURSERY_OVERFLOW;
                        retire  = 1'b0;
                        pc_n    = pc;
                        ns      = S_TRAP_LOOKUP;
                    end else begin
                        aa_n      = np_v;
                        acnt_n    = nw;
                        rf_we     = 1'b1;
                        rf_w_addr = banked_addr(cur_thread, REG_NP);
                        rf_w_data = new_np;
                        retire    = 1'b0;
                        pc_n      = pc;
                        ns        = S_ALLOC_HDR;
                    end
                end
            end

            // ===== TRAP =====
            OP_TRAP: begin
                tc_n = dr.raw26[7:0];
                if (dr.raw26[7]) begin
                    if (dr.raw26[7:0] inside {[8'h90:8'h96]}) begin
                        if (priv_mode) begin
                            tc_n   = TRAP_PRIVILEGE;
                            retire = 1'b0;
                            pc_n   = pc;
                            ns     = S_TRAP_LOOKUP;
                        end else begin
                            // Deprecated supervisor compatibility aliases
                            case (dr.raw26[7:0])
                                8'h90: begin  // SET_TRAP_TABLE
                                    rf_rd1_addr = banked_addr(cur_thread, 5'd1);
                                    trap_tbl_n  = rf_rd1_data;
                                end
                                8'h91: begin  // SET_TEMPLATE
                                    rf_rd1_addr  = banked_addr(cur_thread, 5'd1);
                                    rf_rd2_addr  = banked_addr(cur_thread, 5'd2);
                                    tmpl_wr_en   = 1'b1;
                                    tmpl_wr_idx  = rf_rd1_data[7:0];
                                    tmpl_wr_data = rf_rd2_data;
                                end
                                8'h92: begin  // SET_CARD_BASE
                                    rf_rd1_addr       = banked_addr(cur_thread, 5'd1);
                                    card_table_base_n = rf_rd1_data;
                                end
                                8'h93: begin  // SET_CARD_SHIFT
                                    rf_rd1_addr  = banked_addr(cur_thread, 5'd1);
                                    card_shift_n = rf_rd1_data[5:0];
                                end
                                8'h94: begin  // SET_GEN_BOUNDARY
                                    rf_rd1_addr    = banked_addr(cur_thread, 5'd1);
                                    gen_boundary_n = rf_rd1_data;
                                end
                                8'h95: begin  // SET_QUEUE_BASE
                                    rf_rd1_addr  = banked_addr(cur_thread, 5'd1);
                                    queue_base_n = rf_rd1_data;
                                end
                                8'h96: begin  // START_THREAD: r1 = thread, r2 = PC
                                    rf_rd1_addr = banked_addr(cur_thread, 5'd1);
                                    rf_rd2_addr = banked_addr(cur_thread, 5'd2);
                                    start_t     = rf_rd1_data[THREAD_IDX_W-1:0];
                                    start_pc    = rf_rd2_data;
                                    start_en    = !thread_active[rf_rd1_data[THREAD_IDX_W-1:0]];
                                end
                                default: ;
                            endcase
                            ns = S_FETCH;
                        end
                    end else begin
                        // A reserved system code: a fault, so the PC
                        // stays at the TRAP
                        tc_n   = TRAP_UNIMPLEMENTED;
                        retire = 1'b0;
                        pc_n   = pc;
                        ns     = S_TRAP_LOOKUP;
                    end
                end else begin
                    // User trap: advance PC past the TRAP instruction
                    // so that ERET returns to the instruction after TRAP.
                    // (pc_n and retire keep their S_EXECUTE defaults:
                    //  pc_n = pc + 4, retire = 1)
                    ns      = S_TRAP_LOOKUP;
                end
            end

            // ERET (func 0) resumes at the saved PC, so a fault runs again;
            // ERET.NEXT (func 1) resumes at the saved PC + 4, after a
            // faulting instruction the handler carried out itself
            // (spec/03-core.md § 6.3).
            OP_ERET: begin
                if (!in_trap) begin
                    tc_n    = TRAP_UNIMPLEMENTED;
                    retire  = 1'b0;
                    pc_n    = pc;
                    ns      = S_TRAP_LOOKUP;
                end else begin
                    in_trap_n   = 1'b0;
                    priv_mode_n = saved_priv_mode;
                    pc_n        = (dr.func == FUNC_ERET_NEXT) ? trap_pc + 64'd4 : trap_pc;
                    ns          = S_FETCH;
                end
            end

            // ===== SYS_INFO =====
            OP_SYS_INFO: begin
                rf_we             = 1'b1;
                rf_w_addr         = banked_addr(cur_thread, dr.rd);
                raw_mask_n[dr.rd] = 1'b1;
                case (dr.rs1)
                    SYS_TILE_ID:      rf_w_data = cfg_tile_id;
                    SYS_THREAD_ID:    rf_w_data = XLEN'(cur_thread);
                    SYS_CYCLE:        rf_w_data = cyc;
                    SYS_INSTRET:      rf_w_data = instret[cur_thread];
                    SYS_TRAP_CAUSE:   rf_w_data = {56'b0, trap_cause};
                    SYS_TRAP_PC:      rf_w_data = trap_pc;
                    SYS_CARD_BASE:    rf_w_data = card_table_base;
                    SYS_CARD_SHIFT:   rf_w_data = {58'b0, card_shift};
                    SYS_GEN_BOUNDARY: rf_w_data = gen_boundary;
                    SYS_QUEUE_BASE:   rf_w_data = queue_base;
                    SYS_GC_STATUS:    rf_w_data = {63'b0, gc_engine_busy};
                    SYS_SCAN_COUNT:     rf_w_data = {56'b0, scan_fifo_count};
                    SYS_SCAN_HEAD_OBJ:  rf_w_data = scan_fifo_head_obj;
                    SYS_SCAN_HEAD_FIELD: rf_w_data = {48'b0, scan_fifo_head_field};
                    SYS_SCAN_POP_REF: begin
                        rf_w_data     = scan_fifo_head_ref;
                        scan_fifo_pop = (scan_fifo_count != 8'd0);
                    end
                    SYS_PERF_CTR: begin
                        // Counter ID in imm16[4:0]
                        ctr_id    = dr.imm16[4:0];
                        rf_w_data = ctr_value;
                    end
                    default:          rf_w_data = '0;
                endcase
                ns = S_FETCH;
            end

            // ===== HALT / NOP =====
            OP_HALT_NOP: begin
                if (dr.rd == 5'd0)
                    ns = S_HALTED;
                else
                    ns = S_FETCH;
            end

            // ===== No-ops: Prefetch family =====
            OP_PREFETCH_REF, OP_PREFETCH_FLD,
            OP_PREFETCH_CDR, OP_GATHER_PRE: begin
                ns = S_FETCH;
            end

            // ===== GC engine commands =====
            // ENQ.SCAN/COPY/FIXUP/COMPACT: issue a command to the
            // cluster's movement engines (Supervisor only).
            //   rs1 = region base address (opb)
            //   rs2 = region size / dest addr (read from port 1)
            OP_ENQ_SCAN: begin
                if (priv_mode) begin
                    tc_n   = TRAP_PRIVILEGE;
                    retire = 1'b0;
                    pc_n   = pc;
                    ns     = S_TRAP_LOOKUP;
                end else begin
                    gc_cmd_valid = 1'b1;
                    gc_cmd_op    = GC_CMD_SCAN;
                    gc_cmd_arg0  = opb;             // region base
                    gc_cmd_arg1  = rf_rd1_data;     // region size (rs2 on port1)
                    rf_rd1_addr  = banked_addr(cur_thread, dr.rs2);
                    if (gc_cmd_ready) begin
                        ns = S_FETCH;
                    end else begin
                        retire  = 1'b0;
                        pc_n    = pc;
                        ns      = S_ENQ_WAIT;
                    end
                end
            end

            OP_ENQ_COPY: begin
                if (priv_mode) begin
                    tc_n   = TRAP_PRIVILEGE;
                    retire = 1'b0;
                    pc_n   = pc;
                    ns     = S_TRAP_LOOKUP;
                end else begin
                    gc_cmd_valid = 1'b1;
                    gc_cmd_op    = GC_CMD_COPY;
                    gc_cmd_arg0  = opb;
                    gc_cmd_arg1  = rf_rd1_data;
                    gc_cmd_arg2  = opa;             // rd = region size
                    rf_rd1_addr  = banked_addr(cur_thread, dr.rs2);
                    if (gc_cmd_ready) begin
                        ns = S_FETCH;
                    end else begin
                        retire  = 1'b0;
                        pc_n    = pc;
                        ns      = S_ENQ_WAIT;
                    end
                end
            end

            OP_ENQ_FIXUP: begin
                if (priv_mode) begin
                    tc_n   = TRAP_PRIVILEGE;
                    retire = 1'b0;
                    pc_n   = pc;
                    ns     = S_TRAP_LOOKUP;
                end else begin
                    gc_cmd_valid = 1'b1;
                    gc_cmd_op    = GC_CMD_FIXUP;
                    gc_cmd_arg0  = opb;
                    gc_cmd_arg1  = rf_rd1_data;
                    rf_rd1_addr  = banked_addr(cur_thread, dr.rs2);
                    if (gc_cmd_ready) begin
                        ns = S_FETCH;
                    end else begin
                        retire  = 1'b0;
                        pc_n    = pc;
                        ns      = S_ENQ_WAIT;
                    end
                end
            end

            OP_ENQ_COMPACT: begin
                if (dr.imm16 == FUNC_POLL_ENGINE) begin
                    // POLL.ENGINE Rd, Rs_descriptor: returns T when idle,
                    // NIL while busy (home-acknowledged completion), clears RAW_MASK[Rd]
                    rf_we             = 1'b1;
                    rf_w_addr         = banked_addr(cur_thread, dr.rd);
                    rf_w_data         = gc_engine_busy ? VAL_NIL : VAL_T;
                    raw_mask_n[dr.rd] = 1'b0;
                    ns                = S_FETCH;
                end else if (dr.imm16 == FUNC_AWAIT_ENGINE) begin
                    // AWAIT.ENGINE Rs_descriptor: yield to ready peer threads
                    // or stall until !gc_engine_busy
                    if (gc_engine_busy) begin
                        retire = 1'b0;
                        pc_n   = pc;
                        ns     = other_found ? S_FETCH : S_FENCE_GC;
                    end else begin
                        ns     = S_FETCH;
                    end
                end else if (priv_mode) begin
                    // ENQ.COMPACT (imm16 == 0): Supervisor only
                    tc_n   = TRAP_PRIVILEGE;
                    retire = 1'b0;
                    pc_n   = pc;
                    ns     = S_TRAP_LOOKUP;
                end else begin
                    gc_cmd_valid = 1'b1;
                    gc_cmd_op    = GC_CMD_COMPACT;
                    gc_cmd_arg0  = opb;
                    gc_cmd_arg1  = opb;
                    gc_cmd_arg2  = opa;
                    if (gc_cmd_ready) begin
                        ns = S_FETCH;
                    end else begin
                        retire  = 1'b0;
                        pc_n    = pc;
                        ns      = S_ENQ_WAIT;
                    end
                end
            end

            // ===== FAA / FENCE.GC =====
            OP_FAA_FENCE: begin
                if (dr.func == FUNC_FENCE_GC) begin
                    // FENCE.GC: wait until all GC engines are idle
                    // and all pending barrier stores are drained
                    if (gc_engine_busy) begin
                        retire  = 1'b0;
                        pc_n    = pc;
                        ns      = S_FENCE_GC;
                    end else begin
                        ns = S_FETCH;
                    end
                end else begin
                    retire = 1'b0;
                    pc_n   = pc;
                    if (priv_mode && raw_mask[dr.rs1]) begin
                        tc_n = TRAP_NOT_REF;
                        ns   = S_TRAP_LOOKUP;
                    end else if (priv_mode && raw_mask[dr.rs2]) begin
                        tc_n = TRAP_NOT_FIXNUM;
                        ns   = S_TRAP_LOOKUP;
                    end else if (priv_mode && !is_any_ref(opb)) begin
                        tc_n = TRAP_CAPABILITY_VIOL;
                        ns   = S_TRAP_LOOKUP;
                    end else if (is_any_ref(opb)) begin
                        if (opb[63]) begin
                            ta_n       = ref_address(opb);
                            cap_step_n = 3'd0;
                            ns         = S_CAP_DESC_RD;
                        end else begin
                            logic [4:0] fp;
                            fp = cap_fast_perms(opb[62:61]);
                            if (!(fp & PERM_R) || !(fp & PERM_W)) begin
                                tc_n = TRAP_CAPABILITY_VIOL;
                                ns   = S_TRAP_LOOKUP;
                            end else begin
                                ta_n = ref_address(opb) & ~64'h7;
                                ns   = S_MEM;
                            end
                        end
                    end else begin
                        ta_n = opb & ~64'h7;
                        ns   = S_MEM;
                    end
                end
            end

            // ===== CAS.TAGGED =====
            // One atomic request: opc (rs2) is the expected value, and the
            // new value, Rt_new in bits 10:6, is read here on port 2
            OP_CAS_TAGGED: begin
                rf_rd2_addr = banked_addr(cur_thread, dr.func);
                td_n        = rf_rd2_data;
                retire      = 1'b0;
                pc_n        = pc;
                if (priv_mode && (raw_mask[dr.rs1] || raw_mask[dr.rs2] || raw_mask[dr.func])) begin
                    tc_n = TRAP_NOT_REF;
                    ns   = S_TRAP_LOOKUP;
                end else if (priv_mode && !is_any_ref(opb)) begin
                    tc_n = TRAP_CAPABILITY_VIOL;
                    ns   = S_TRAP_LOOKUP;
                end else if (is_any_ref(opb)) begin
                    if (opb[63]) begin
                        ta_n       = ref_address(opb);
                        cap_step_n = 3'd0;
                        ns         = S_CAP_DESC_RD;
                    end else begin
                        logic [4:0] fp;
                        fp = cap_fast_perms(opb[62:61]);
                        if (!(fp & PERM_R) || !(fp & PERM_W) ||
                            (is_any_ref(rf_rd2_data) && !(fp & PERM_STORE_REF))) begin
                            tc_n = TRAP_CAPABILITY_VIOL;
                            ns   = S_TRAP_LOOKUP;
                        end else begin
                            ta_n = ref_address(opb) & ~64'h7;
                            ns   = S_MEM;
                        end
                    end
                end else begin
                    ta_n = opb & ~64'h7;
                    ns   = S_MEM;
                end
            end

            // ===== SEND/RECV =====
            //
            // SEND Rs_queue, Rt_value — opa (bits 25:21) is the descriptor,
            //   opb (bits 20:16) the value.  A full queue traps
            //   TRAP_QUEUE_FULL.
            // RECV Rd, Rs_queue / TRY.RECV Rd, Rd2, Rs_queue — opb (bits
            //   20:16) is the descriptor; func != 0 makes it TRY.RECV,
            //   whose func names Rd2.  On an empty queue RECV waits: it
            //   ends its turn without retiring, so the scheduler moves on
            //   and the thread runs the RECV again at its next turn; and
            //   TRY.RECV gives nil, nil.
            //
            // A descriptor that is not a fixnum traps TRAP_NOT_FIXNUM, and
            // one naming a tile no route reaches TRAP_NO_ROUTE.  The tile's
            // own queues answer here; a busy one, or another tile's, makes
            // the instruction wait in S_SEND_WAIT or S_RECV_WAIT.
            OP_SEND: begin
                logic [XLEN-1:0] qv;
                qv         = qd_value(opa);
                ta_n       = {2'b00, qv[XLEN-1:2]};   // the tile
                tt_n       = {62'b0, qv[1:0]};        // the queue
                td_n       = opb;                     // the value
                mq_wr_id   = qv[1:0];
                mq_wr_data = opb;
                if ((priv_mode && raw_mask[dr.rd]) || !is_fixnum(opa)) begin
                    tc_n    = TRAP_NOT_FIXNUM;
                    retire  = 1'b0;
                    pc_n    = pc;
                    ns      = S_TRAP_LOOKUP;
                end else if (priv_mode && raw_mask[dr.rs1]) begin
                    tc_n    = TRAP_NOT_REF;
                    retire  = 1'b0;
                    pc_n    = pc;
                    ns      = S_TRAP_LOOKUP;
                end else if (qv[XLEN-1]) begin
                    tc_n    = TRAP_NO_ROUTE;
                    retire  = 1'b0;
                    pc_n    = pc;
                    ns      = S_TRAP_LOOKUP;
                end else if ({2'b00, qv[XLEN-1:2]} == cfg_tile_id && mq_wr_ready) begin
                    mq_wr_en = 1'b1;
                    ns       = S_FETCH;
                end else if ({2'b00, qv[XLEN-1:2]} == cfg_tile_id && mq_wr_full) begin
                    tc_n    = TRAP_QUEUE_FULL;
                    retire  = 1'b0;
                    pc_n    = pc;
                    ns      = S_TRAP_LOOKUP;
                end else begin
                    retire  = 1'b0;
                    pc_n    = pc;
                    ns      = S_SEND_WAIT;
                end
            end

            OP_RECV: begin
                logic [XLEN-1:0] qv;
                qv       = qd_value(opb);
                ta_n     = {2'b00, qv[XLEN-1:2]};
                tt_n     = {62'b0, qv[1:0]};
                mq_rd_id = qv[1:0];
                retire   = 1'b0;
                pc_n     = pc;
                if ((priv_mode && raw_mask[dr.rs1]) || !is_fixnum(opb)) begin
                    tc_n = TRAP_NOT_FIXNUM;
                    ns   = S_TRAP_LOOKUP;
                end else if (qv[XLEN-1]) begin
                    tc_n = TRAP_NO_ROUTE;
                    ns   = S_TRAP_LOOKUP;
                end else if ({2'b00, qv[XLEN-1:2]} == cfg_tile_id && mq_rd_empty) begin
                    // An empty queue of the tile's own
                    if (dr.func != '0) begin
                        rf_we             = 1'b1;
                        rf_w_addr         = banked_addr(cur_thread, dr.rd);
                        rf_w_data         = VAL_NIL;
                        raw_mask_n[dr.rd] = 1'b0;
                        opa_n             = VAL_NIL;     // TRY.RECV's status
                        ns                = S_TRY_RECV_WB;
                    end else begin
                        ns = S_FETCH;            // RECV waits for a word
                    end
                end else if ({2'b00, qv[XLEN-1:2]} == cfg_tile_id && mq_rd_valid) begin
                    mq_rd_en          = 1'b1;
                    rf_we             = 1'b1;
                    rf_w_addr         = banked_addr(cur_thread, dr.rd);
                    rf_w_data         = mq_rd_data;
                    raw_mask_n[dr.rd] = 1'b0;
                    if (dr.func != '0) begin
                        opa_n = VAL_T;           // TRY.RECV's status
                        ns    = S_TRY_RECV_WB;
                    end else begin
                        retire  = 1'b1;
                        pc_n    = pc + 64'd4;
                        ns      = S_FETCH;
                    end
                end else begin
                    ns = S_RECV_WAIT;
                end
            end

            default: begin
                tc_n    = TRAP_UNIMPLEMENTED;
                retire  = 1'b0;
                pc_n    = pc;
                ns      = S_TRAP_LOOKUP;
            end

            endcase  // dr.opcode in S_EXECUTE
            end  // not a reserved encoding
        end  // S_EXECUTE

        // ---------------------------------------------------------
        // ALU_WAIT: wait for ALU result (single or multi-cycle)
        // ---------------------------------------------------------
        S_ALU_WAIT: begin
            alu_op   = dr.opcode;
            alu_func = dr.func;
            alu_a    = opb;
            alu_b    = (dr.opcode == OP_ADD_FIX_IMM) ? imm_r :
                       (dr.opcode == OP_TST)         ? {48'b0, dr.imm16} : opc;

            if (alu_valid) begin
                if (alu_trap) begin
                    // A fault: the PC stays at the faulting instruction,
                    // which S_TRAP_LOOKUP saves, so ERET runs it again
                    // (spec/03-core.md § 6.3).
                    tc_n = alu_trap_code;
                    ns   = S_TRAP_LOOKUP;
                end else begin
                    retire            = 1'b1;
                    pc_n              = pc + 64'd4;
                    rf_we             = 1'b1;
                    rf_w_addr         = banked_addr(cur_thread, dr.rd);
                    rf_w_data         = alu_result;
                    raw_mask_n[dr.rd] = (dr.opcode == OP_ARITH_RAW || dr.opcode == OP_BITWISE);
                    ns                = S_FETCH;
                end
            end
        end

        // ---------------------------------------------------------
        // MEM: issue load/store
        // ---------------------------------------------------------
        S_MEM: begin
            lsu_req = 1'b1;
            case (dr.opcode)
                OP_STR, OP_STR_RAW: begin
                    lsu_op    = LSU_STORE64;
                    lsu_addr  = ta;
                    lsu_wdata = td;
                end
                OP_PUSH_POP: begin
                    if (dr.func == FUNC_PUSH || dr.func == FUNC_PUSH_RAW) begin
                        lsu_op    = LSU_STORE64;
                        lsu_addr  = ta;
                        lsu_wdata = td;
                    end else begin
                        lsu_op   = LSU_LOAD64;
                        lsu_addr = ta;
                    end
                end
                // The atomics are single requests: the memory that holds
                // the word reads it, decides and writes it back, and
                // answers with the word as it stood (lm1_pkg's atomic rule)
                OP_FAA_FENCE: begin
                    lsu_op    = LSU_FAA;
                    lsu_addr  = ta;
                    lsu_wdata = opc;          // the delta
                end
                OP_CAS_TAGGED: begin
                    lsu_op    = LSU_CAS;
                    lsu_addr  = ta;
                    lsu_wdata = td;           // the new value
                    lsu_cmp   = opc;          // the expected value
                end
                // Sub-word loads
                OP_LDB: begin
                    lsu_op   = LSU_LOAD_BYTE;
                    lsu_addr = ta;
                end
                OP_LDH: begin
                    lsu_op   = LSU_LOAD_HALF;
                    lsu_addr = ta;
                end
                OP_LDW: begin
                    lsu_op   = LSU_LOAD_WORD;
                    lsu_addr = ta;
                end
                // Sub-word stores
                OP_STB: begin
                    lsu_op    = LSU_STORE_BYTE;
                    lsu_addr  = ta;
                    lsu_wdata = td;
                end
                OP_STH: begin
                    lsu_op    = LSU_STORE_HALF;
                    lsu_addr  = ta;
                    lsu_wdata = td;
                end
                OP_STW: begin
                    lsu_op    = LSU_STORE_WORD;
                    lsu_addr  = ta;
                    lsu_wdata = td;
                end
                default: begin
                    lsu_op   = LSU_LOAD64;
                    lsu_addr = ta;
                end
            endcase
            if (lsu_ready) ns = S_MEM_WAIT;
        end

        // ---------------------------------------------------------
        // MEM_WAIT
        // ---------------------------------------------------------
        S_MEM_WAIT: begin
            if (lsu_valid) begin
                retire  = 1'b1;
                pc_n    = pc + 64'd4;

                case (dr.opcode)
                OP_LDR, OP_LDR_RAW: begin
                    rf_we             = 1'b1;
                    rf_w_addr         = banked_addr(cur_thread, dr.rd);
                    rf_w_data         = lsu_rdata;
                    raw_mask_n[dr.rd] = 1'b1;
                    ns                = S_FETCH;
                end

                OP_STR, OP_STR_RAW: begin
                    ns = S_FETCH;
                end

                // Sub-word loads: LSU already extracted and zero-extended
                OP_LDB, OP_LDH, OP_LDW: begin
                    rf_we             = 1'b1;
                    rf_w_addr         = banked_addr(cur_thread, dr.rd);
                    rf_w_data         = lsu_rdata;
                    raw_mask_n[dr.rd] = 1'b1;
                    ns                = S_FETCH;
                end

                // Sub-word stores: done
                OP_STB, OP_STH, OP_STW: begin
                    ns = S_FETCH;
                end

                OP_PUSH_POP: begin
                    case (dr.func)
                        FUNC_PUSH: begin
                            ns = S_FETCH;
                        end
                        FUNC_POP: begin
                            // POP: write loaded value to rd
                            rf_we             = 1'b1;
                            rf_w_addr         = banked_addr(cur_thread, dr.rd);
                            rf_w_data         = lsu_rdata;
                            raw_mask_n[dr.rd] = 1'b0;
                            // SP += 8
                            ta_n              = ta + 64'd8;
                            // Defer PC advance and retirement to S_MULTI_SP_WR
                            retire            = 1'b0;
                            pc_n              = pc;
                            ns                = S_MULTI_SP_WR;  // write SP
                        end
                        FUNC_PUSH_RAW: begin
                            rsp_n = ta;
                            ns    = S_FETCH;
                        end
                        FUNC_POP_RAW: begin
                            rf_we             = 1'b1;
                            rf_w_addr         = banked_addr(cur_thread, dr.rd);
                            rf_w_data         = lsu_rdata;
                            raw_mask_n[dr.rd] = 1'b1;
                            rsp_n             = ta + 64'd8;
                            ns                = S_FETCH;
                        end
                        default: ns = S_FETCH;
                    endcase
                end

                // lsu_rdata is the word as it stood before the atomic
                OP_FAA_FENCE: begin
                    if (is_header(lsu_rdata) &&
                        header_subtype(lsu_rdata) == HDR_CAP_DESC) begin
                        tc_n    = TRAP_CAPABILITY_VIOL;
                        retire  = 1'b0;
                        pc_n    = pc;
                        ns      = S_TRAP_LOOKUP;
                    end else if (!is_fixnum(lsu_rdata) || !is_fixnum(opc)) begin
                        // The word in memory and the delta must both be
                        // fixnums (spec/02-isa.md § 8.5), and the memory
                        // stored nothing.  A fault: no register is
                        // written, and the PC stays.
                        tc_n    = TRAP_NOT_FIXNUM;
                        retire  = 1'b0;
                        pc_n    = pc;
                        ns      = S_TRAP_LOOKUP;
                    end else begin
                        // The memory stored old + delta; Rd = old
                        rf_we             = 1'b1;
                        rf_w_addr         = banked_addr(cur_thread, dr.rd);
                        rf_w_data         = lsu_rdata;
                        raw_mask_n[dr.rd] = 1'b0;
                        ns                = S_FETCH;
                    end
                end

                OP_CAS_TAGGED: begin
                    if (is_header(lsu_rdata) &&
                        header_subtype(lsu_rdata) == HDR_CAP_DESC) begin
                        tc_n    = TRAP_CAPABILITY_VIOL;
                        retire  = 1'b0;
                        pc_n    = pc;
                        ns      = S_TRAP_LOOKUP;
                    end else begin
                        rf_we             = 1'b1;
                        rf_w_addr         = banked_addr(cur_thread, dr.rd);
                        raw_mask_n[dr.rd] = 1'b0;
                        if (lsu_rdata == opc) begin
                            // The memory stored the new value (td) at ta.  A
                            // reference goes through the write barrier
                            // (spec/02-isa.md § 8.4), as ST.WB's store does.
                            rf_w_data = VAL_T;
                            ns        = is_any_ref(td) ? S_BARRIER_CHECK : S_FETCH;
                        end else begin
                            rf_w_data = VAL_NIL;
                            ns        = S_FETCH;
                        end
                    end
                end

                default: ns = S_FETCH;
                endcase
            end
        end

        // ---------------------------------------------------------
        // FIELD_MEM: tagged field load/store
        // ---------------------------------------------------------
        S_FIELD_MEM: begin
            lsu_req = 1'b1;
            case (dr.opcode)
                OP_LD, OP_LD_CAR_CDR: begin
                    lsu_op   = LSU_LOAD64;
                    lsu_addr = ta;
                end
                default: begin
                    lsu_op    = LSU_STORE64;
                    lsu_addr  = ta;
                    lsu_wdata = td;
                end
            endcase
            if (lsu_ready) ns = S_FIELD_WAIT;
        end

        // ---------------------------------------------------------
        // FIELD_WAIT
        // ---------------------------------------------------------
        S_FIELD_WAIT: begin
            if (lsu_valid) begin
                retire  = 1'b1;
                pc_n    = pc + 64'd4;

                case (dr.opcode)
                OP_LD, OP_LD_CAR_CDR: begin
                    rf_we             = 1'b1;
                    rf_w_addr         = banked_addr(cur_thread, dr.rd);
                    rf_w_data         = propagate_ro_word(cap_ro, lsu_rdata);
                    raw_mask_n[dr.rd] = 1'b0;
                    ns                = S_FETCH;
                end
                OP_LI32: begin
                    rf_we             = 1'b1;
                    rf_w_addr         = banked_addr(cur_thread, dr.rd);
                    rf_w_data         = lsu_rdata;
                    raw_mask_n[dr.rd] = priv_mode && imm_is_forged(lsu_rdata);
                    pc_n              = pc + 64'd8;
                    ns                = S_FETCH;
                end
                OP_ST_WB, OP_ST_CAR_CDR: begin
                    // Store completed — now check barrier
                    ns = S_BARRIER_CHECK;
                end
                default: begin
                    ns = S_FETCH;
                end
                endcase
            end
        end

        // ---------------------------------------------------------
        // BARRIER_CHECK: decide if card-table mark is needed
        //
        // ST.WB, ST.CAR and ST.CDR come here after their store.
        // td = stored value (set in S_EXECUTE)
        // ta = address of the stored word (set in S_EXECUTE; the store
        //      states only read it)
        //
        // Filter 1: skip if stored value is not a ref
        // Filter 2: skip if same generation (both nursery or both old)
        //
        // A cross-gen store is: container in old-gen AND stored ref
        // points to nursery.  With gen_boundary configured:
        //   word_addr >= gen_boundary  AND  ref_addr < gen_boundary
        // The word lies inside its container, so it is old exactly when
        // the container is.
        // ---------------------------------------------------------
        S_BARRIER_CHECK: begin
            if (!is_any_ref(td)) begin
                // Filter 1: not a ref — no barrier needed
                ctr_barrier_filt_inc = 1'b1;
                ns = S_FETCH;
            end else begin
                // td is a ref — check generations
                begin
                    logic [XLEN-1:0] stored_addr;
                    stored_addr = ref_address(td);
                    if (gen_boundary != '0 &&
                        ta >= gen_boundary &&
                        stored_addr < gen_boundary) begin
                        // Cross-gen old→young: FIRE barrier
                        // Mark the card holding the stored word
                        // (spec/02-isa.md § 5.4, spec/05-memory-gc.md
                        // § 4.2), so a field past its header's card is
                        // found by the collector's scan of that card:
                        //   card_index = (word_addr - 0) >> card_shift
                        //   card_addr  = card_table_base + card_index
                        ta_n = card_table_base + (ta >> card_shift);
                        td_n = {56'hFF_FFFF_FFFF_FFFF, 8'hFF};  // dirty marker
                        ctr_barrier_fire_inc = 1'b1;
                        ns   = S_BARRIER_MARK;
                    end else begin
                        // Same-gen or gen_boundary not configured — filtered
                        ctr_barrier_filt_inc = 1'b1;
                        ns = S_FETCH;
                    end
                end
            end
        end

        // ---------------------------------------------------------
        // BARRIER_MARK: issue byte store to card table
        // ---------------------------------------------------------
        S_BARRIER_MARK: begin
            lsu_req   = 1'b1;
            lsu_op    = LSU_STORE_BYTE;  // single-byte store to card table
            lsu_addr  = ta;
            lsu_wdata = td;              // low byte = 0xFF (marks card dirty)
            if (lsu_ready) ns = S_BARRIER_MARK_W;
        end

        S_BARRIER_MARK_W: begin
            if (lsu_valid) begin
                ns = S_FETCH;
            end
        end

        // ---------------------------------------------------------
        // PUSH_FRAME: save LR, save FP, set LR=ret, FP=SP
        //   State 0: store LR at SP-8, SP-=8
        //   State W0: wait for store
        //   State 1: store FP at SP-8, SP-=8
        //   State W1: wait for store
        //   State 2: LR=ret_addr(td), FP=SP
        // ---------------------------------------------------------
        S_PUSH_FRAME_0: begin
            rf_rd1_addr = banked_addr(cur_thread, REG_SP);
            rf_rd2_addr = banked_addr(cur_thread, REG_LR);
            begin
                logic [XLEN-1:0] sp_v;
                sp_v = rf_rd1_data;
                ta_n  = sp_v - 64'd8;
                // SP moves when the LSU takes the store, which may wait
                rf_we     = lsu_ready;
                rf_w_addr = banked_addr(cur_thread, REG_SP);
                rf_w_data = sp_v - 64'd8;
                lsu_req   = 1'b1;
                lsu_op    = LSU_STORE64;
                lsu_addr  = sp_v - 64'd8;
                lsu_wdata = rf_rd2_data;  // LR value
                if (lsu_ready) ns = S_PUSH_FRAME_W0;
            end
        end

        S_PUSH_FRAME_W0: begin
            if (lsu_valid) ns = S_PUSH_FRAME_1;
        end

        S_PUSH_FRAME_1: begin
            rf_rd1_addr = banked_addr(cur_thread, REG_SP);
            rf_rd2_addr = banked_addr(cur_thread, REG_FP);
            begin
                logic [XLEN-1:0] sp_v;
                sp_v = rf_rd1_data;
                ta_n  = sp_v - 64'd8;
                rf_we     = lsu_ready;
                rf_w_addr = banked_addr(cur_thread, REG_SP);
                rf_w_data = sp_v - 64'd8;
                lsu_req   = 1'b1;
                lsu_op    = LSU_STORE64;
                lsu_addr  = sp_v - 64'd8;
                lsu_wdata = rf_rd2_data;  // FP value
                if (lsu_ready) ns = S_PUSH_FRAME_W1;
            end
        end

        S_PUSH_FRAME_W1: begin
            if (lsu_valid) ns = S_PUSH_FRAME_2;
        end

        S_PUSH_FRAME_2: begin
            // LR = return address (td), FP = current SP
            rf_rd1_addr = banked_addr(cur_thread, REG_SP);
            rf_we       = 1'b1;
            rf_w_addr   = banked_addr(cur_thread, REG_LR);
            rf_w_data   = td;
            ta_n        = rf_rd1_data;  // save SP for FP write next cycle
            // Need one more cycle to write FP
            ns = S_POP_FRAME_2;  // reuse: writes FP=ta, then jumps to tt
        end

        // ---------------------------------------------------------
        // POP_FRAME: restore FP, LR, SP, return
        //   State 0: save LR→tt, load FP from mem[FP]
        //   State W0: wait; restore FP from rdata, load LR from mem[FP+8]
        //   State 1: wait; restore LR from rdata, SP = FP+16
        //   State W1: wait for any pending
        //   State 2: write FP=ta (reused from push_frame too), jump to tt
        // ---------------------------------------------------------
        S_POP_FRAME_0: begin
            rf_rd1_addr = banked_addr(cur_thread, REG_LR);
            rf_rd2_addr = banked_addr(cur_thread, REG_FP);
            tt_n        = rf_rd1_data;    // save LR as return address
            ta_n        = rf_rd2_data;    // FP value = restore point
            // SP = FP
            rf_we       = 1'b1;
            rf_w_addr   = banked_addr(cur_thread, REG_SP);
            rf_w_data   = rf_rd2_data;
            // Load saved FP from mem[FP]
            lsu_req     = 1'b1;
            lsu_op      = LSU_LOAD64;
            lsu_addr    = rf_rd2_data;
            if (lsu_ready) ns = S_POP_FRAME_W0;
        end

        S_POP_FRAME_W0: begin
            if (lsu_valid) begin
                // Restore FP from loaded data
                rf_we     = 1'b1;
                rf_w_addr = banked_addr(cur_thread, REG_FP);
                rf_w_data = lsu_rdata;
                // Next cycle: issue load for saved LR
                ns = S_POP_FRAME_LD_LR;
            end
        end

        S_POP_FRAME_LD_LR: begin
            // Issue load of saved LR from mem[FP+8]
            // (LSU is back in IDLE now after the previous load completed)
            lsu_req   = 1'b1;
            lsu_op    = LSU_LOAD64;
            lsu_addr  = ta + 64'd8;
            if (lsu_ready) ns = S_POP_FRAME_1;
        end

        S_POP_FRAME_1: begin
            if (lsu_valid) begin
                // Restore LR
                rf_we     = 1'b1;
                rf_w_addr = banked_addr(cur_thread, REG_LR);
                rf_w_data = lsu_rdata;
                // SP = FP + 16  (two saved words)
                ta_n = ta + 64'd16;
                ns   = S_POP_FRAME_W1;
            end
        end

        S_POP_FRAME_W1: begin
            // Write SP = restored FP+16
            rf_we     = 1'b1;
            rf_w_addr = banked_addr(cur_thread, REG_SP);
            rf_w_data = ta;
            ns        = S_POP_FRAME_2;
        end

        S_POP_FRAME_2: begin
            // For PUSH_FRAME completion: write FP = SP (ta holds SP)
            // For POP_FRAME / RET: jump to tt
            case (dr.opcode)
            OP_RET: begin
                retire  = 1'b1;
                pc_n    = tt;
                ns      = S_FETCH;
            end
            OP_PUSH_POP: begin
                // POP single — not used here (handled by MEM_WAIT)
                retire  = 1'b1;
                pc_n    = pc + 64'd4;
                ns      = S_FETCH;
            end
            default: begin
                // CALL variants: write FP = ta (SP), jump to tt
                rf_we     = 1'b1;
                rf_w_addr = banked_addr(cur_thread, REG_FP);
                rf_w_data = ta;
                retire    = 1'b1;
                pc_n      = tt;
                ns        = S_FETCH;
            end
            endcase
        end

        // ---------------------------------------------------------
        // MULTI: push/pop multiple registers
        // ---------------------------------------------------------
        S_MULTI_ITER: begin
            if (mm == 16'd0) begin
                retire  = 1'b1;
                pc_n    = pc + 64'd4;
                ns      = S_FETCH;
            end else if (mm[mi[3:0]]) begin
                rf_rd1_addr = banked_addr(cur_thread, REG_SP);
                rf_rd2_addr = banked_addr(cur_thread, mb + mi);  // register to push/pop

                if (mdir) begin
                    // POP: load from [SP]
                    lsu_req  = 1'b1;
                    lsu_op   = LSU_LOAD64;
                    lsu_addr = rf_rd1_data;  // SP
                    if (lsu_ready) ns = S_MULTI_POP_WAIT;
                end else begin
                    // PUSH: SP -= 8, store reg at new SP
                    begin
                        logic [XLEN-1:0] new_sp;
                        new_sp = rf_rd1_data - 64'd8;
                        rf_we      = lsu_ready;   // SP moves with the store
                        rf_w_addr  = banked_addr(cur_thread, REG_SP);
                        rf_w_data  = new_sp;
                        lsu_req    = 1'b1;
                        lsu_op     = LSU_STORE64;
                        lsu_addr   = new_sp;
                        lsu_wdata  = rf_rd2_data;
                        if (lsu_ready) ns = S_MULTI_PUSH;
                    end
                end
            end else begin
                // Skip: advance index
                if (mdir) begin
                    if (mi == 5'd0) mm_n = 16'd0;
                    else            mi_n = mi - 5'd1;
                end else begin
                    if (mi == 5'd15) mm_n = 16'd0;
                    else             mi_n = mi + 5'd1;
                end
            end
        end

        S_MULTI_PUSH: begin
            // Wait for store to complete, advance index
            if (lsu_valid) begin
                if (mi == 5'd15) mm_n = 16'd0;
                else             mi_n = mi + 5'd1;
                ns = S_MULTI_ITER;
            end
        end

        S_MULTI_POP_WAIT: begin
            if (lsu_valid) begin
                // Write loaded value into register
                rf_we               = 1'b1;
                rf_w_addr           = banked_addr(cur_thread, mb + mi);
                rf_w_data           = lsu_rdata;
                raw_mask_n[mb + mi] = 1'b0;
                // SP += 8 — need to do in next state
                ns = S_MULTI_SP_WR;
            end
        end

        S_MULTI_SP_WR: begin
            // Update SP after POP
            rf_rd1_addr = banked_addr(cur_thread, REG_SP);
            rf_we       = 1'b1;
            rf_w_addr   = banked_addr(cur_thread, REG_SP);
            rf_w_data   = rf_rd1_data + 64'd8;

            case (dr.opcode)
            OP_POP_MULTI: begin
                if (mi == 5'd0) mm_n = 16'd0;
                else            mi_n = mi - 5'd1;
                ns = S_MULTI_ITER;
            end
            OP_PUSH_POP: begin
                // Single POP done
                retire  = 1'b1;
                pc_n    = pc + 64'd4;
                ns      = S_FETCH;
            end
            default: begin
                retire  = 1'b1;
                pc_n    = pc + 64'd4;
                ns      = S_FETCH;
            end
            endcase
        end

        // ---------------------------------------------------------
        // ALLOCATION
        // ---------------------------------------------------------
        S_ALLOC_HDR: begin
            tmpl_rd_idx = (dr.opcode == OP_ALLOC_CONS)    ? 8'd0 :
                          (dr.opcode == OP_ALLOC_CLOSURE)  ? 8'd1 :
                          dr.imm16[7:0];
            lsu_req     = 1'b1;
            lsu_op      = LSU_STORE64;
            lsu_addr    = aa;
            lsu_wdata   = aext ?
                          {tmpl_rd_data[63:24], 16'hFFFF, HDR_EXTENDED, TAG_HEADER} :
                          header_patch_size(tmpl_rd_data, anw[15:0]);
            if (lsu_ready) ns = S_ALLOC_HDR_W;
        end

        S_ALLOC_HDR_W: begin
            if (lsu_valid) begin
                if (aext) begin
                    ns = S_ALLOC_HDR2;
                end else begin
                    ta_n = aa + 64'd8;
                    if (acnt == 48'd0)
                        ns = S_ALLOC_INIT;
                    else
                        ns = S_ALLOC_ZERO;
                end
            end
        end

        S_ALLOC_HDR2: begin
            tmpl_rd_idx = dr.imm16[7:0];
            lsu_req     = 1'b1;
            lsu_op      = LSU_STORE64;
            lsu_addr    = aa + 64'd8;
            lsu_wdata   = {anw, 8'h00, header_subtype(tmpl_rd_data), TAG_HEADER};
            if (lsu_ready) ns = S_ALLOC_HDR2_W;
        end

        S_ALLOC_HDR2_W: begin
            if (lsu_valid) begin
                ta_n = aa + 64'd16;
                ns   = S_ALLOC_ZERO;
            end
        end

        S_ALLOC_ZERO: begin
            lsu_req   = 1'b1;
            lsu_op    = LSU_STORE64;
            lsu_addr  = ta;
            lsu_wdata = '0;
            if (lsu_ready) ns = S_ALLOC_ZERO_W;
        end

        S_ALLOC_ZERO_W: begin
            if (lsu_valid) begin
                ta_n   = ta + 64'd8;
                acnt_n = acnt - 48'd1;
                if (acnt == 48'd1)
                    ns = S_ALLOC_INIT;
                else
                    ns = S_ALLOC_ZERO;
            end
        end

        S_ALLOC_INIT: begin
            case (dr.opcode)
            OP_ALLOC_CONS: begin
                lsu_req   = 1'b1;
                lsu_op    = LSU_STORE64;
                lsu_addr  = aa + 64'd8;
                lsu_wdata = (dr.rs1 == 5'd0) ? VAL_NIL : opb;
                if (lsu_ready) ns = S_ALLOC_INIT_W;
            end
            OP_ALLOC_CLOSURE: begin
                lsu_req   = 1'b1;
                lsu_op    = LSU_STORE64;
                lsu_addr  = aa + 64'd8;
                lsu_wdata = opb;
                if (lsu_ready) ns = S_ALLOC_INIT_W;
            end
            OP_ALLOCV: begin
                lsu_req   = 1'b1;
                lsu_op    = LSU_STORE64;
                lsu_addr  = aext ? (aa + 64'd16) : (aa + 64'd8);
                lsu_wdata = opb;  // tagged length
                if (lsu_ready) ns = S_ALLOC_INIT_W;
            end
            default: ns = S_ALLOC_DONE;
            endcase
        end

        S_ALLOC_INIT_W: begin
            // Wait for the store's answer, as every store waits (one access
            // in flight per thread): a cons then writes its cdr
            if (lsu_valid)
                ns = (dr.opcode == OP_ALLOC_CONS) ? S_ALLOC_INIT2 : S_ALLOC_DONE;
        end

        // ---------------------------------------------------------
        // ALLOC_RD_CDR: capture rs2 (cdr value) for ALLOC.CONS
        //
        // In S_EXECUTE, rf_rd1_addr was overridden to read NP/NL,
        // which prevents the default opc_n = rf_rd1_data from
        // capturing regs[rs2]. This state reads rs2 on port 1.  The
        // operands are read before the allocation (spec/02-isa.md
        // § 4.2), and S_EXECUTE has already bumped NP, so a cdr named
        // np takes NP's value from before the bump, which aa holds.
        // ---------------------------------------------------------
        S_ALLOC_RD_CDR: begin
            rf_rd1_addr = banked_addr(cur_thread, dr.rs2);
            opc_n       = (dr.rs2 == REG_NP) ? aa : rf_rd1_data;
            ns          = S_ALLOC_HDR;
        end

        S_ALLOC_INIT2: begin
            // CONS: write cdr at aa+16
            lsu_req   = 1'b1;
            lsu_op    = LSU_STORE64;
            lsu_addr  = aa + 64'd16;
            lsu_wdata = (dr.rs2 == 5'd0) ? VAL_NIL : opc;
            if (lsu_ready) ns = S_ALLOC_INIT2_W;
        end

        S_ALLOC_INIT2_W: begin
            if (lsu_valid) ns = S_ALLOC_DONE;
        end

        S_ALLOC_DONE: begin
            logic [XLEN-1:0] total_w;
            total_w             = {16'b0, anw} + (aext ? 64'd2 : 64'd1);
            rf_we               = 1'b1;
            rf_w_addr           = banked_addr(cur_thread, dr.rd);
            rf_w_data           = make_ref(aa, acon);
            raw_mask_n[dr.rd]   = 1'b0;
            retire              = 1'b1;
            pc_n                = pc + 64'd4;
            ctr_alloc_inc       = 1'b1;
            ctr_alloc_bytes_inc = {total_w[60:0], 3'b0};
            ns                  = S_FETCH;
        end

        // ---------------------------------------------------------
        // HDR_READ / HDR_WAIT: read object header
        // ---------------------------------------------------------
        S_HDR_READ: begin
            lsu_req  = 1'b1;
            lsu_op   = LSU_LOAD64;
            lsu_addr = ta;
            if (lsu_ready) ns = S_HDR_WAIT;
        end

        S_HDR_WAIT: begin
            if (lsu_valid) begin
                th_n = lsu_rdata;

                case (dr.opcode)
                OP_LD: begin
                    logic [XLEN-1:0] pbase, eff_idx;
                    pbase   = (is_header(lsu_rdata) &&
                               header_subtype(lsu_rdata) == HDR_EXTENDED) ?
                              64'd16 : 64'd8;
                    eff_idx = cap_base + {59'b0, dr.imm16[4:0]};
                    ta_n    = ref_address(cap_target) + pbase + {eff_idx[60:0], 3'b0};
                    ns      = S_FIELD_MEM;
                end

                OP_ST, OP_ST_WB, OP_ST_CAR_CDR: begin
                    if (is_header(lsu_rdata) &&
                        header_subtype(lsu_rdata) == HDR_CAP_DESC) begin
                        tc_n = TRAP_CAPABILITY_VIOL;
                        ns   = S_TRAP_LOOKUP;
                    end else begin
                        logic [XLEN-1:0] pbase, fld64, eff_idx;
                        pbase   = (dr.opcode != OP_ST_CAR_CDR &&
                                   is_header(lsu_rdata) &&
                                   header_subtype(lsu_rdata) == HDR_EXTENDED) ?
                                  64'd16 : 64'd8;
                        fld64   = (dr.opcode == OP_ST_CAR_CDR) ?
                                  {63'b0, dr.rs2[0]} : {59'b0, dr.rs2};
                        eff_idx = cap_base + fld64;
                        ta_n    = ref_address(cap_target) + pbase + {eff_idx[60:0], 3'b0};
                        ns      = S_FIELD_MEM;
                    end
                end

                OP_LDR, OP_STR, OP_LDB, OP_STB, OP_LDH, OP_STH, OP_LDW, OP_STW: begin
                    logic is_st;
                    is_st = (dr.opcode inside {OP_STR, OP_STB, OP_STH, OP_STW});
                    if (is_st && is_header(lsu_rdata) &&
                        header_subtype(lsu_rdata) == HDR_CAP_DESC) begin
                        tc_n = TRAP_CAPABILITY_VIOL;
                        ns   = S_TRAP_LOOKUP;
                    end else begin
                        logic [XLEN-1:0] pbase, eff_raw;
                        pbase   = (is_header(lsu_rdata) &&
                                   header_subtype(lsu_rdata) == HDR_EXTENDED) ?
                                  64'd16 : 64'd8;
                        eff_raw = ref_address(cap_target) + pbase + cap_base +
                                  {48'b0, dr.imm16};
                        case (dr.opcode)
                            OP_LDB, OP_STB: ta_n = eff_raw;
                            OP_LDH, OP_STH: ta_n = eff_raw & ~64'h1;
                            OP_LDW, OP_STW: ta_n = eff_raw & ~64'h3;
                            default:        ta_n = eff_raw & ~64'h7;
                        endcase
                        ns = S_MEM;
                    end
                end

                OP_CAS_TAGGED, OP_FAA_FENCE: begin
                    if (is_header(lsu_rdata) &&
                        header_subtype(lsu_rdata) == HDR_CAP_DESC) begin
                        tc_n = TRAP_CAPABILITY_VIOL;
                        ns   = S_TRAP_LOOKUP;
                    end else begin
                        logic [XLEN-1:0] pbase;
                        pbase = (is_header(lsu_rdata) &&
                                 header_subtype(lsu_rdata) == HDR_EXTENDED) ?
                                64'd16 : 64'd8;
                        ta_n  = ref_address(cap_target) + pbase +
                                {cap_base[60:0], 3'b0};
                        ns    = S_MEM;
                    end
                end

                OP_TST_SHAPE: begin
                    rf_we             = 1'b1;
                    rf_w_addr         = banked_addr(cur_thread, dr.rd);
                    raw_mask_n[dr.rd] = 1'b0;
                    if (is_header(lsu_rdata) &&
                        (header_shape_id(lsu_rdata) & 32'hFFFF) ==
                        {16'b0, dr.imm16})
                        rf_w_data = VAL_T;
                    else
                        rf_w_data = VAL_NIL;
                    retire  = 1'b1;
                    pc_n    = pc + 64'd4;
                    ns      = S_FETCH;
                end

                OP_CALL_CLOSURE: begin
                    if (!is_header(lsu_rdata) ||
                        header_subtype(lsu_rdata) != HDR_CLOSURE) begin
                        tc_n = TRAP_NOT_CLOSURE;
                        ns   = S_TRAP_LOOKUP;
                    end else begin
                        // Read code entry at addr+8
                        ns = S_CLOS_CODE_RD;
                    end
                end

                OP_CALL_IC, OP_TAILCALL_IC: begin
                    begin
                        logic [31:0] shp;
                        shp = is_header(lsu_rdata) ?
                              header_shape_id(lsu_rdata) : 32'd0;
                        ic_lu_valid = 1'b1;
                        ic_lu_pc    = pc;
                        ic_lu_shape = shp;
                        ns          = S_IC_DISPATCH;
                    end
                end

                OP_IC_INSTALL: begin
                    begin
                        logic [31:0] shp;
                        shp = is_header(lsu_rdata) ?
                              header_shape_id(lsu_rdata) : 32'd0;
                        ic_inst_valid  = 1'b1;
                        ic_inst_pc     = tt;
                        ic_inst_shape  = shp;
                        ic_inst_target = td;
                        retire  = 1'b1;
                        pc_n    = pc + 64'd4;
                        ns      = S_FETCH;
                    end
                end

                default: ns = S_FETCH;
                endcase
            end
        end

        // ---------------------------------------------------------
        // CAPABILITY DESCRIPTOR SEQUENCERS
        // ---------------------------------------------------------

        // Read descriptor words [ta+8 .. ta+32] (cap_step = 0..3)
        S_CAP_DESC_RD: begin
            lsu_req  = 1'b1;
            lsu_op   = LSU_LOAD64;
            lsu_addr = ta + {58'b0, cap_step + 3'd1, 3'b0};
            if (lsu_ready) ns = S_CAP_DESC_WAIT;
        end

        S_CAP_DESC_WAIT: begin
            if (lsu_valid) begin
                case (cap_step)
                    3'd0: begin
                        cap_target_n = lsu_rdata;
                        if (dr.opcode inside {OP_TST_SHAPE, OP_CALL_CLOSURE,
                                              OP_CALL_IC, OP_TAILCALL_IC})
                            cap_step_n = 3'd3;
                        else
                            cap_step_n = 3'd1;
                        ns = S_CAP_DESC_RD;
                    end
                    3'd1: begin
                        cap_base_n = lsu_rdata;
                        cap_step_n = 3'd2;
                        ns         = S_CAP_DESC_RD;
                    end
                    3'd2: begin
                        cap_len_n  = lsu_rdata;
                        cap_step_n = 3'd3;
                        ns         = S_CAP_DESC_RD;
                    end
                    default: begin
                        // cap_step == 3: lsu_rdata is Word 4 (perms_and_seal_type)
                        cap_w4_n = lsu_rdata;
                        case (dr.opcode)
                        OP_CAP: begin
                            case (dr.func)
                            FUNC_CHKCAP: begin
                                logic [4:0] eff;
                                eff = cap_bounded_eff_perms(opb, lsu_rdata[4:0]);
                                if (lsu_rdata[5] || ((eff & dr.rs2) != dr.rs2)) begin
                                    tc_n = TRAP_CAPABILITY_VIOL;
                                    ns   = S_TRAP_LOOKUP;
                                end else begin
                                    retire = 1'b1;
                                    pc_n   = pc + 64'd4;
                                    ns     = S_FETCH;
                                end
                            end
                            FUNC_NARROW: begin
                                logic [4:0]      eff;
                                logic [XLEN-1:0] rel_base, new_len, final_base;
                                eff        = cap_bounded_eff_perms(opb, lsu_rdata[4:0]);
                                rel_base   = {32'b0, opc[31:0]};
                                new_len    = {32'b0, opc[63:32]};
                                final_base = cap_base + rel_base;
                                if (lsu_rdata[5] || ((rel_base + new_len) > cap_len) ||
                                    (final_base < cap_base)) begin
                                    tc_n = TRAP_CAPABILITY_VIOL;
                                    ns   = S_TRAP_LOOKUP;
                                end else begin
                                    cap_target_n = cap_target & ~REF_CAP_MASK;
                                    cap_base_n   = final_base;
                                    cap_len_n    = new_len;
                                    cap_w4_n     = {59'b0, eff & ~dr.imm11[5:1]};
                                    ns           = S_CAP_ALLOC_CHK;
                                end
                            end
                            FUNC_SEAL: begin
                                logic [4:0] eff;
                                eff = cap_bounded_eff_perms(opb, lsu_rdata[4:0]);
                                if (lsu_rdata[5]) begin
                                    tc_n = TRAP_CAPABILITY_VIOL;
                                    ns   = S_TRAP_LOOKUP;
                                end else begin
                                    cap_target_n = cap_target & ~REF_CAP_MASK;
                                    cap_w4_n     = {td[31:0], 26'b0, 1'b1, eff};
                                    ns           = S_CAP_ALLOC_CHK;
                                end
                            end
                            FUNC_UNSEAL: begin
                                if (!lsu_rdata[5] || (lsu_rdata[63:32] != td[31:0])) begin
                                    tc_n = TRAP_CAPABILITY_VIOL;
                                    ns   = S_TRAP_LOOKUP;
                                end else begin
                                    cap_target_n = cap_target & ~REF_CAP_MASK;
                                    cap_w4_n     = {59'b0, lsu_rdata[4:0]};
                                    ns           = S_CAP_ALLOC_CHK;
                                end
                            end
                            default: ns = S_FETCH;
                            endcase
                        end

                        OP_LD, OP_LD_CAR_CDR: begin
                            logic [4:0]      eff;
                            logic [XLEN-1:0] fld64, eff_idx;
                            eff     = cap_bounded_eff_perms(opb, lsu_rdata[4:0]);
                            fld64   = (dr.opcode == OP_LD) ?
                                      {59'b0, dr.imm16[4:0]} : {63'b0, dr.imm16[0]};
                            eff_idx = cap_base + fld64;
                            if (lsu_rdata[5] || !(eff & PERM_R)) begin
                                tc_n = TRAP_CAPABILITY_VIOL;
                                ns   = S_TRAP_LOOKUP;
                            end else if (dr.opcode == OP_LD_CAR_CDR) begin
                                if (!is_cons_ref(cap_target)) begin
                                    tc_n = TRAP_NOT_CONS;
                                    ns   = S_TRAP_LOOKUP;
                                end else if (fld64 >= cap_len || eff_idx < cap_base) begin
                                    tc_n = TRAP_CAPABILITY_VIOL;
                                    ns   = S_TRAP_LOOKUP;
                                end else begin
                                    cap_ro_n = !(eff & PERM_W);
                                    ta_n     = ref_address(cap_target) + 64'd8 +
                                               {eff_idx[60:0], 3'b0};
                                    ns       = S_FIELD_MEM;
                                end
                            end else begin
                                if (fld64 >= cap_len || eff_idx < cap_base) begin
                                    tc_n = TRAP_CAPABILITY_VIOL;
                                    ns   = S_TRAP_LOOKUP;
                                end else if (!is_any_ref(cap_target)) begin
                                    tc_n = TRAP_NOT_REF;
                                    ns   = S_TRAP_LOOKUP;
                                end else begin
                                    cap_ro_n = !(eff & PERM_W);
                                    ta_n     = ref_address(cap_target);
                                    ns       = S_HDR_READ;
                                end
                            end
                        end

                        OP_ST, OP_ST_WB, OP_ST_CAR_CDR: begin
                            logic [4:0]      eff;
                            logic [XLEN-1:0] fld64, eff_idx;
                            eff     = cap_bounded_eff_perms(opa, lsu_rdata[4:0]);
                            fld64   = (dr.opcode == OP_ST_CAR_CDR) ?
                                      {63'b0, dr.rs2[0]} : {59'b0, dr.rs2};
                            eff_idx = cap_base + fld64;
                            if (lsu_rdata[5] || !(eff & PERM_W) ||
                                (is_any_ref(td) && !(eff & PERM_STORE_REF))) begin
                                tc_n = TRAP_CAPABILITY_VIOL;
                                ns   = S_TRAP_LOOKUP;
                            end else if (dr.opcode == OP_ST_CAR_CDR) begin
                                if (!is_cons_ref(cap_target)) begin
                                    tc_n = TRAP_NOT_CONS;
                                    ns   = S_TRAP_LOOKUP;
                                end else if (fld64 >= cap_len || eff_idx < cap_base) begin
                                    tc_n = TRAP_CAPABILITY_VIOL;
                                    ns   = S_TRAP_LOOKUP;
                                end else begin
                                    ta_n = ref_address(cap_target);
                                    ns   = S_HDR_READ;
                                end
                            end else begin
                                if (fld64 >= cap_len || eff_idx < cap_base) begin
                                    tc_n = TRAP_CAPABILITY_VIOL;
                                    ns   = S_TRAP_LOOKUP;
                                end else if (!is_any_ref(cap_target)) begin
                                    tc_n = TRAP_NOT_REF;
                                    ns   = S_TRAP_LOOKUP;
                                end else begin
                                    ta_n = ref_address(cap_target);
                                    ns   = S_HDR_READ;
                                end
                            end
                        end

                        OP_TST_SHAPE: begin
                            logic [4:0] eff;
                            eff = cap_bounded_eff_perms(opb, lsu_rdata[4:0]);
                            if (lsu_rdata[5] || !(eff & PERM_R)) begin
                                tc_n = TRAP_CAPABILITY_VIOL;
                                ns   = S_TRAP_LOOKUP;
                            end else if (!is_any_ref(cap_target)) begin
                                rf_we             = 1'b1;
                                rf_w_addr         = banked_addr(cur_thread, dr.rd);
                                rf_w_data         = VAL_NIL;
                                raw_mask_n[dr.rd] = 1'b0;
                                retire            = 1'b1;
                                pc_n              = pc + 64'd4;
                                ns                = S_FETCH;
                            end else begin
                                ta_n = ref_address(cap_target);
                                ns   = S_HDR_READ;
                            end
                        end

                        OP_CALL_CLOSURE: begin
                            if (!(lsu_rdata[4:0] & PERM_X)) begin
                                tc_n = TRAP_CAPABILITY_VIOL;
                                ns   = S_TRAP_LOOKUP;
                            end else if (!is_any_ref(cap_target)) begin
                                tc_n = TRAP_NOT_CLOSURE;
                                ns   = S_TRAP_LOOKUP;
                            end else begin
                                ta_n = ref_address(cap_target);
                                ns   = S_HDR_READ;
                            end
                        end

                        OP_CALL_IC, OP_TAILCALL_IC: begin
                            if (!(lsu_rdata[4:0] & PERM_X)) begin
                                tc_n = TRAP_CAPABILITY_VIOL;
                                ns   = S_TRAP_LOOKUP;
                            end else if (!is_any_ref(cap_target)) begin
                                tc_n = TRAP_NOT_REF;
                                ns   = S_TRAP_LOOKUP;
                            end else begin
                                ta_n = ref_address(cap_target);
                                ns   = S_HDR_READ;
                            end
                        end

                        OP_LDR, OP_STR, OP_LDB, OP_STB,
                        OP_LDH, OP_STH, OP_LDW, OP_STW: begin
                            logic            is_st;
                            logic [XLEN-1:0] base_val, w_bytes, off64;
                            logic [4:0]      eff;
                            is_st    = (dr.opcode inside {OP_STR, OP_STB, OP_STH, OP_STW});
                            base_val = is_st ? opa : opb;
                            eff      = cap_bounded_eff_perms(base_val, lsu_rdata[4:0]);
                            w_bytes  = (dr.opcode inside {OP_LDB, OP_STB}) ? 64'd1 :
                                       (dr.opcode inside {OP_LDH, OP_STH}) ? 64'd2 :
                                       (dr.opcode inside {OP_LDW, OP_STW}) ? 64'd4 : 64'd8;
                            off64    = {48'b0, dr.imm16};
                            if (lsu_rdata[5] ||
                                (is_st ? !(eff & PERM_W) : !(eff & PERM_R)) ||
                                dr.imm16[15] ||
                                ((off64 + w_bytes) > cap_len) ||
                                ((cap_base + off64) < cap_base) ||
                                !is_any_ref(cap_target)) begin
                                tc_n = TRAP_CAPABILITY_VIOL;
                                ns   = S_TRAP_LOOKUP;
                            end else begin
                                ta_n = ref_address(cap_target);
                                ns   = S_HDR_READ;
                            end
                        end

                        OP_CALL_REG, OP_JR: begin
                            logic [XLEN-1:0] tgt_addr, eff_pc;
                            tgt_addr = ref_address(cap_target);
                            eff_pc   = tgt_addr + cap_base;
                            if (lsu_rdata[5] || !(lsu_rdata[4:0] & PERM_X) ||
                                !is_any_ref(cap_target) || (cap_len < 64'd4) ||
                                (eff_pc < tgt_addr)) begin
                                tc_n = TRAP_CAPABILITY_VIOL;
                                ns   = S_TRAP_LOOKUP;
                            end else if (dr.opcode == OP_CALL_REG) begin
                                tt_n = eff_pc;
                                ns   = S_PUSH_FRAME_0;
                            end else begin
                                retire = 1'b1;
                                pc_n   = eff_pc;
                                ns     = S_FETCH;
                            end
                        end

                        OP_CAS_TAGGED, OP_FAA_FENCE: begin
                            logic [4:0] eff;
                            eff = cap_bounded_eff_perms(opb, lsu_rdata[4:0]);
                            if (lsu_rdata[5] || !(eff & PERM_R) || !(eff & PERM_W) ||
                                (dr.opcode == OP_CAS_TAGGED && is_any_ref(td) &&
                                 !(eff & PERM_STORE_REF)) ||
                                !is_any_ref(cap_target) || (cap_len < 64'd1)) begin
                                tc_n = TRAP_CAPABILITY_VIOL;
                                ns   = S_TRAP_LOOKUP;
                            end else begin
                                ta_n = ref_address(cap_target);
                                ns   = S_HDR_READ;
                            end
                        end

                        default: ns = S_FETCH;
                        endcase
                    end
                endcase
            end
        end

        // MKCAP unwrap: read [ref_address(Rs_ref) + 8] for nested bounded ref
        S_CAP_UNWRAP_RD: begin
            lsu_req  = 1'b1;
            lsu_op   = LSU_LOAD64;
            lsu_addr = ta;
            if (lsu_ready) ns = S_CAP_UNWRAP_WAIT;
        end

        S_CAP_UNWRAP_WAIT: begin
            if (lsu_valid) begin
                if (!is_any_ref(lsu_rdata)) begin
                    tc_n = TRAP_NOT_REF;
                    ns   = S_TRAP_LOOKUP;
                end else begin
                    cap_target_n = lsu_rdata & ~REF_CAP_MASK;
                    ns           = S_CAP_ALLOC_CHK;
                end
            end
        end

        // SEAL / UNSEAL: validate bounded Rs_type descriptor ([+16] seal_type, [+32] w4)
        S_CAP_TYPE_RD: begin
            lsu_req  = 1'b1;
            lsu_op   = LSU_LOAD64;
            lsu_addr = (cap_step == 3'd0) ? (ta + 64'd16) : (ta + 64'd32);
            if (lsu_ready) ns = S_CAP_TYPE_WAIT;
        end

        S_CAP_TYPE_WAIT: begin
            if (lsu_valid) begin
                if (cap_step == 3'd0) begin
                    td_n       = {32'b0, lsu_rdata[31:0]};
                    cap_step_n = 3'd1;
                    ns         = S_CAP_TYPE_RD;
                end else begin
                    if (lsu_rdata[5] || !(lsu_rdata[4:0] & PERM_SEAL)) begin
                        tc_n = TRAP_CAPABILITY_VIOL;
                        ns   = S_TRAP_LOOKUP;
                    end else if (dr.func == FUNC_SEAL) begin
                        if (opb[63]) begin
                            ta_n       = ref_address(opb);
                            cap_step_n = 3'd0;
                            ns         = S_CAP_DESC_RD;
                        end else begin
                            cap_target_n = opb & ~REF_CAP_MASK;
                            cap_base_n   = 64'd0;
                            cap_w4_n     = {59'b0, cap_fast_perms(opb[62:61])};
                            ta_n         = ref_address(opb);
                            cap_step_n   = 3'd0;
                            ns           = S_CAP_OBJLEN_RD;
                        end
                    end else begin
                        // FUNC_UNSEAL
                        ta_n       = ref_address(opb);
                        cap_step_n = 3'd0;
                        ns         = S_CAP_DESC_RD;
                    end
                end
            end
        end

        // NARROW / SEAL on unbounded ref: read Word 0 (and Word 1 if HDR_EXTENDED) for old_len
        S_CAP_OBJLEN_RD: begin
            lsu_req  = 1'b1;
            lsu_op   = LSU_LOAD64;
            lsu_addr = ta;
            if (lsu_ready) ns = S_CAP_OBJLEN_WAIT;
        end

        S_CAP_OBJLEN_WAIT: begin
            if (lsu_valid) begin
                if (cap_step == 3'd0 && is_header(lsu_rdata) &&
                    header_subtype(lsu_rdata) == HDR_EXTENDED) begin
                    ta_n       = ta + 64'd8;
                    cap_step_n = 3'd1;
                    ns         = S_CAP_OBJLEN_RD;
                end else begin
                    logic [XLEN-1:0] old_len;
                    old_len = (cap_step == 3'd1) ?
                              {16'b0, lsu_rdata[63:16]} :
                              (is_header(lsu_rdata) ? {48'b0, header_size(lsu_rdata)} : 64'd0);
                    if (dr.func == FUNC_NARROW) begin
                        logic [XLEN-1:0] rel_base, new_len;
                        rel_base = {32'b0, opc[31:0]};
                        new_len  = {32'b0, opc[63:32]};
                        if ((rel_base + new_len) > old_len) begin
                            tc_n = TRAP_CAPABILITY_VIOL;
                            ns   = S_TRAP_LOOKUP;
                        end else begin
                            cap_base_n = rel_base;
                            cap_len_n  = new_len;
                            cap_w4_n   = {59'b0, cap_w4[4:0] & ~dr.imm11[5:1]};
                            ns         = S_CAP_ALLOC_CHK;
                        end
                    end else begin
                        // FUNC_SEAL on unbounded ref
                        cap_len_n = old_len;
                        cap_w4_n  = {td[31:0], 26'b0, 1'b1, cap_w4[4:0]};
                        ns        = S_CAP_ALLOC_CHK;
                    end
                end
            end
        end

        // Shared 5-word HDR_CAP_DESC allocator for MKCAP / NARROW / SEAL / UNSEAL
        S_CAP_ALLOC_CHK: begin
            rf_rd1_addr = banked_addr(cur_thread, REG_NP);
            rf_rd2_addr = banked_addr(cur_thread, REG_NL);
            begin
                logic [XLEN-1:0] np_v, nl_v, new_np;
                np_v   = rf_rd1_data;
                nl_v   = rf_rd2_data;
                new_np = np_v + 64'd40;
                if (np_v > 64'hFFFF_FFFF_FFFF_FFD7 || new_np > nl_v) begin
                    tc_n = TRAP_NURSERY_OVERFLOW;
                    ns   = S_TRAP_LOOKUP;
                end else begin
                    aa_n       = np_v;
                    rf_we      = 1'b1;
                    rf_w_addr  = banked_addr(cur_thread, REG_NP);
                    rf_w_data  = new_np;
                    cap_step_n = 3'd0;
                    ns         = S_CAP_ALLOC_WR;
                end
            end
        end

        S_CAP_ALLOC_WR: begin
            logic [XLEN-1:0] desc_hdr;
            tmpl_rd_idx = 8'd4;
            desc_hdr    = (is_header(tmpl_rd_data) &&
                           header_subtype(tmpl_rd_data) == HDR_CAP_DESC) ?
                          header_patch_size(tmpl_rd_data, 16'd4) :
                          make_header(HDR_CAP_DESC, 16'd4, 32'd0);
            lsu_req     = 1'b1;
            lsu_op      = LSU_STORE64;
            lsu_addr    = aa + {58'b0, cap_step, 3'b0};
            case (cap_step)
                3'd0:    lsu_wdata = desc_hdr;
                3'd1:    lsu_wdata = cap_target;
                3'd2:    lsu_wdata = cap_base;
                3'd3:    lsu_wdata = cap_len;
                default: lsu_wdata = cap_w4;
            endcase
            if (lsu_ready) ns = S_CAP_ALLOC_WAIT;
        end

        S_CAP_ALLOC_WAIT: begin
            if (lsu_valid) begin
                if (cap_step < 3'd4) begin
                    cap_step_n = cap_step + 3'd1;
                    ns         = S_CAP_ALLOC_WR;
                end else begin
                    rf_we               = 1'b1;
                    rf_w_addr           = banked_addr(cur_thread, dr.rd);
                    rf_w_data           = make_cap_ref(aa, cap_w4[4:0], cap_w4[5]);
                    raw_mask_n[dr.rd]   = 1'b0;
                    retire              = 1'b1;
                    pc_n                = pc + 64'd4;
                    ctr_alloc_inc       = 1'b1;
                    ctr_alloc_bytes_inc = 64'd40;
                    ns                  = S_FETCH;
                end
            end
        end

        // ---------------------------------------------------------
        // CLOS_CODE_RD / WAIT: read closure code entry
        // ---------------------------------------------------------
        S_CLOS_CODE_RD: begin
            lsu_req  = 1'b1;
            lsu_op   = LSU_LOAD64;
            lsu_addr = ta + 64'd8;
            if (lsu_ready) ns = S_CLOS_CODE_WAIT;
        end

        S_CLOS_CODE_WAIT: begin
            if (lsu_valid) begin
                tt_n = lsu_rdata;
                ns   = S_PUSH_FRAME_0;
            end
        end

        // ---------------------------------------------------------
        // IC_DISPATCH
        // ---------------------------------------------------------
        S_IC_DISPATCH: begin
            case (dr.opcode)
            OP_CALL_IC: begin
                if (ic_hit) begin
                    tt_n = ic_hit_target;
                    ctr_ic_hit_inc = 1'b1;
                    ns   = S_PUSH_FRAME_0;
                end else begin
                    tc_n = TRAP_IC_MISS;
                    ctr_ic_miss_inc = 1'b1;
                    ns   = S_TRAP_LOOKUP;
                end
            end
            OP_TAILCALL_IC: begin
                if (ic_hit) begin
                    pc_n    = ic_hit_target;
                    retire  = 1'b1;
                    ctr_ic_hit_inc = 1'b1;
                    ns      = S_FETCH;
                end else begin
                    tc_n = TRAP_IC_MISS;
                    ctr_ic_miss_inc = 1'b1;
                    ns   = S_TRAP_LOOKUP;
                end
            end
            default: ns = S_FETCH;
            endcase
        end

        // ---------------------------------------------------------
        // SEND_WAIT: SEND waits for a busy queue of the tile's own, or
        // for another tile's queue through the remote port
        //   ta = tile, tt[1:0] = queue, td = value
        // ---------------------------------------------------------
        S_SEND_WAIT: begin
            if (ta == cfg_tile_id) begin
                mq_wr_id   = tt[1:0];
                mq_wr_data = td;
                if (mq_wr_ready) begin
                    mq_wr_en = 1'b1;
                    retire   = 1'b1;
                    pc_n     = pc + 64'd4;
                    ns       = S_FETCH;
                end else if (mq_wr_full) begin
                    tc_n = TRAP_QUEUE_FULL;
                    ns   = S_TRAP_LOOKUP;
                end
            end else if (rmq_ack) begin
                if (rmq_ok) begin
                    retire  = 1'b1;
                    pc_n    = pc + 64'd4;
                    ns      = S_FETCH;
                end else begin
                    tc_n = rmq_noroute ? TRAP_NO_ROUTE : TRAP_QUEUE_FULL;
                    ns   = S_TRAP_LOOKUP;
                end
            end
        end

        // ---------------------------------------------------------
        // RECV_WAIT: RECV and TRY.RECV wait for a busy queue of the
        // tile's own, or for another tile's queue through the remote port
        //   ta = tile, tt[1:0] = queue
        // ---------------------------------------------------------
        S_RECV_WAIT: begin
            logic          got, none;
            logic [XLEN-1:0] word;
            got  = 1'b0;
            none = 1'b0;
            word = '0;
            if (ta == cfg_tile_id) begin
                mq_rd_id = tt[1:0];
                if (mq_rd_valid) begin
                    mq_rd_en = 1'b1;
                    got      = 1'b1;
                    word     = mq_rd_data;
                end else if (mq_rd_empty) begin
                    none = 1'b1;
                end
            end else if (rmq_ack && rmq_noroute) begin
                tc_n = TRAP_NO_ROUTE;
                ns   = S_TRAP_LOOKUP;
            end else if (rmq_ack) begin
                got  = rmq_ok;
                none = !rmq_ok;
                word = rmq_rdata;
            end
            if (got || none) begin
                if (dr.func != '0 || got) begin
                    rf_we             = 1'b1;
                    rf_w_addr         = banked_addr(cur_thread, dr.rd);
                    rf_w_data         = got ? word : VAL_NIL;
                    raw_mask_n[dr.rd] = 1'b0;
                end
                if (dr.func != '0) begin
                    opa_n = got ? VAL_T : VAL_NIL;   // TRY.RECV's status
                    ns    = S_TRY_RECV_WB;
                end else if (got) begin
                    retire  = 1'b1;
                    pc_n    = pc + 64'd4;
                    ns      = S_FETCH;
                end else begin
                    ns = S_FETCH;                     // RECV waits for a word
                end
            end
        end

        // ---------------------------------------------------------
        // TRY_RECV_WB: write Rd2 = T (success) or NIL (empty)
        //   opa holds VAL_T or VAL_NIL from previous cycle
        //   dr.func[4:0] holds the Rd2 register index
        // ---------------------------------------------------------
        S_TRY_RECV_WB: begin
            rf_we               = 1'b1;
            rf_w_addr           = banked_addr(cur_thread, dr.func);
            rf_w_data           = opa;  // VAL_T or VAL_NIL
            raw_mask_n[dr.func] = 1'b0;
            retire              = 1'b1;
            pc_n                = pc + 64'd4;
            ns                  = S_FETCH;
        end

        // ---------------------------------------------------------
        // ENQ_WAIT: wait for GC engine to accept command
        // ---------------------------------------------------------
        S_ENQ_WAIT: begin
            gc_cmd_valid = 1'b1;
            gc_cmd_op    = (dr.opcode == OP_ENQ_SCAN)    ? GC_CMD_SCAN :
                           (dr.opcode == OP_ENQ_COPY)    ? GC_CMD_COPY :
                           (dr.opcode == OP_ENQ_FIXUP)   ? GC_CMD_FIXUP :
                                                           GC_CMD_COMPACT;
            gc_cmd_arg0  = opb;
            gc_cmd_arg1  = (dr.opcode == OP_ENQ_COMPACT) ? opb : opc;
            gc_cmd_arg2  = opa;    // region size for COPY / COMPACT
            if (gc_cmd_ready) begin
                retire  = 1'b1;
                pc_n    = pc + 64'd4;
                ns      = S_FETCH;
            end
        end

        // ---------------------------------------------------------
        // FENCE_GC: stall (or yield to ready peer threads) until
        // all GC engines are idle and home-acknowledged
        // ---------------------------------------------------------
        S_FENCE_GC: begin
            if (!gc_engine_busy) begin
                retire  = 1'b1;
                pc_n    = pc + 64'd4;
                ns      = S_FETCH;
            end else if (other_found) begin
                ns      = S_FETCH;
            end
        end

        // ---------------------------------------------------------
        // TRAP LOOKUP
        // ---------------------------------------------------------
        S_TRAP_LOOKUP: begin
            if (in_trap) begin
                // Fail-closed double-trap halt (spec/03-core.md § 6.1):
                // halt the faulting thread immediately without overwriting
                // the original trap_pc, trap_cause, or saved_priv_mode.
                ns = S_HALTED;
            end else begin
                trap_pc_n    = pc;
                trap_cause_n = tc;
                in_trap_n    = 1'b1;

                // The table's entry is read when the LSU takes the request,
                // which may wait; the overflow counter counts once, as the
                // state is left
                if (trap_tbl != '0 && tc < 8'h80) begin
                    lsu_req  = 1'b1;
                    lsu_op   = LSU_LOAD64;
                    lsu_addr = trap_tbl + {52'b0, tc, 3'b0};
                    if (lsu_ready) ns = S_TRAP_WAIT;
                end else begin
                    ns = S_HALTED;
                end
                if (tc == TRAP_NURSERY_OVERFLOW && ns != S_TRAP_LOOKUP)
                    ctr_nursery_ovf_inc = 1'b1;
                if (ns != S_TRAP_LOOKUP) begin
                    saved_priv_mode_n = priv_mode;
                    priv_mode_n       = 1'b0;
                end
            end
        end

        S_TRAP_WAIT: begin
            if (lsu_valid) begin
                if (lsu_rdata == '0) begin
                    ns = S_HALTED;
                end else begin
                    pc_n = lsu_rdata;
                    ns   = S_FETCH;
                end
            end
        end

        // ---------------------------------------------------------
        S_HALTED: begin
            ns = S_HALTED;
        end

        // IDLE: every active thread is parked; the core takes up the first
        // whose answer arrives (the switch in the always_ff)
        S_IDLE: begin
            ns = S_IDLE;
        end

        default: ns = S_HALTED;

        endcase  // state

        // A clock the core waits on memory: on an I-cache fill, on an LSU
        // that cannot take its request yet, or on the answer to a read or
        // write it issued (spec/02-isa.md section 11.6, counter 8).
        ctr_mem_stall_inc = (state == S_FETCH && !icache_fetch_valid) ||
                            (lsu_req && !lsu_ready) ||
                            (lsu_wait(state) && !lsu_valid) ||
                            (state == S_IDLE);
    end

endmodule
